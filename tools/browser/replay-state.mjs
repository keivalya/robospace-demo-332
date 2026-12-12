// tools/browser/replay-state.mjs   (npm run test:browser:replay)
//
// The real page, in headless Chrome: who owns the simulation state while a recorded motion
// replays (examples/utils/motionRunner.js). Since 2026-12-12 the render loop borrows the
// simulation only while it draws a recorded frame, so everything between frames sees the
// true state. A script leaves a 3 s move replaying; then:
//   - the screen draws earlier poses (control), while the page's simulation, a save, and
//     Python after a plain await (asyncio.sleep, not only yield_control) read the true one;
//   - paused mid-replay, the screen holds its frame, and camera_image() shows the true
//     state: the same bytes as after the replay is skipped, while the screen changes;
//   - a write made mid-replay is what is live when the replay is skipped;
//   - a script started with the Run button mid-replay reads the true state first.
// What is drawn is read through a hook on _drawOverlays, which only the draw calls, inside
// the borrow. test:physics-options covers the rule in Node against a real model; this
// checks the page wires it. Ports 8798/9338; the Chrome profile is under .cache/.

import path from 'node:path';
import { createHash } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { openPage, sleep } from './cdpPage.mjs';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const out = [];
const log = (ok, m) => { out.push(`${ok ? 'ok  ' : 'FAIL'}  ${m}`); console.log(out.at(-1)); };
const page = await openPage({ port: 8798, cdpPort: 9338, profile: path.join(REPO, '.cache/replay-state/chrome-profile') });
const md5 = (buf) => createHash('md5').update(buf).digest('hex');
try {
  await page.boot();
  await page.until('prelude', `!!(window.pyodide && window.pyodide.globals.get('move_joints'))`, 180000);
  // As the Run handler does before every script (yield_control reads it).
  const py = (code) => page.ev(`(async () => { window._pythonShouldStop = false; const r = await window.pyodide.runPythonAsync(${JSON.stringify(code)}); return r && r.toJs ? r.toJs() : r; })()`);
  await page.ev(`(() => {
    const d = window._roboDemo;
    const draw = d._drawOverlays.bind(d);
    d._drawOverlays = () => { window.__drawnQ0 = d.simulation.qpos[0]; window.__draws = (window.__draws || 0) + 1; return draw(); };
    return true;
  })()`);
  const now = () => page.ev(`(() => { const d = window._roboDemo; return {
    drawn: window.__drawnQ0, draws: window.__draws || 0, live: d.simulation.qpos[0], liveV: d.simulation.qvel[0],
    playing: !!d.playback, borrowed: !!(d.playback && d.playback.borrowed) }; })()`);

  // Script A: a 3 s move of the first joint, recorded and left replaying.
  const [qEnd, vEnd] = await py(`
move_joints({joint_names()[0]: 1.2}, seconds=3.0)
[float(get_qpos()[0]), float(get_qvel()[0])]`);
  log(Math.abs(qEnd) > 0.5, `script A moves joint 0 to ${qEnd.toFixed(3)} (target 1.2) and leaves it replaying`);
  await sleep(600);
  const a = await now();
  log(a.playing && Math.abs(a.drawn - qEnd) > 0.05, `control: 0.6 s in, the screen draws joint 0 at ${a.drawn?.toFixed(3)}, not the end`);
  log(a.live === qEnd && a.liveV === vEnd && !a.borrowed,
    `between frames the page's simulation holds the true state (${a.live.toFixed(4)}, v ${a.liveV.toExponential(2)}), nothing borrowed`);

  // A save mid-replay (an autosave lands about 4 s after Run).
  const saved = await page.ev(`(() => { const s = window._roboDemo.parentBridge._serializeSim(); return [s.qpos[0], s.qvel[0]]; })()`);
  log(saved[0] === qEnd && saved[1] === vEnd, `a save mid-replay stores the true state (${saved[0].toFixed(4)})`);

  // Python after a plain await, not yield_control.
  const afterSleep = await py(`
import asyncio
await asyncio.sleep(0.4)
float(get_qpos()[0])`);
  const b = await now();
  log(afterSleep === qEnd && b.draws > a.draws && Math.abs(b.drawn - qEnd) > 0.01,
    `after asyncio.sleep mid-replay, get_qpos() reads the true ${afterSleep.toFixed(4)} while the screen keeps replaying (${b.drawn.toFixed(3)})`);

  // Paused mid-replay: the screen holds its frame; camera_image() shows the true state.
  await page.ev(`window._roboDemo.setPaused(true, 'user')`);
  await sleep(300);
  const p1 = await now();
  await sleep(300);
  const p2 = await now();
  log(p2.draws > p1.draws && p1.drawn === p2.drawn && Math.abs(p2.drawn - qEnd) > 0.01 && p2.live === qEnd,
    `paused mid-replay, the screen holds joint 0 at ${p2.drawn.toFixed(3)} while the simulation holds ${p2.live.toFixed(4)}`);
  // Two captures, keeping the second. A synthetic camera (UR5e has no MJCF camera) is
  // aimed from the previous capture's position (docs/rendering.md, "Synthetic cameras are
  // aimed from the previous capture"), so the first capture after the pose moves the
  // framing differs from the next one with no replay at all. The second is the settled one.
  const camHash = `import hashlib\ncamera_image()\nhashlib.md5(camera_image().tobytes()).hexdigest()`;
  const imgDuring = await py(camHash);
  // A write mid-replay, then skip the replay: the write is what is live.
  await py(`set_joint(joint_names()[1], 0.3)`);
  const w = await now();
  log(Math.abs(w.drawn - qEnd) > 0.01, `control: the screen still holds a replayed pose after the write (${w.drawn.toFixed(3)})`);
  await py(`skip_playback()`);
  await sleep(300);
  const q1 = await page.ev(`window._roboDemo.simulation.qpos[1]`);
  const after = await now();
  log(!after.playing && after.live === qEnd && Math.abs(q1 - 0.3) < 1e-12,
    `skipping the replay keeps the mid-replay write (joint 1 = ${q1}) and joint 0's true ${after.live.toFixed(4)}`);
  log(typeof imgDuring === 'string' && imgDuring.length === 32, `camera_image() works mid-replay (${String(imgDuring).slice(0, 8)})`);

  // camera_image() mid-replay against after it: the same scene state, so the same bytes.
  // Fresh motion, paused mid-replay, no write in between this time.
  await page.ev(`window._roboDemo.setPaused(false, 'user')`);
  await py(`
move_joints({joint_names()[0]: -0.4}, seconds=3.0)`);
  await sleep(700);
  await page.ev(`window._roboDemo.setPaused(true, 'user')`);
  await sleep(250);
  const c1 = await now();
  const camMid = await py(camHash);
  const screenMid = md5(await page.screenshot());
  await py(`skip_playback()`);
  await sleep(250);
  const camEnd = await py(camHash);
  const screenEnd = md5(await page.screenshot());
  log(Math.abs(c1.drawn - c1.live) > 0.05 && screenMid !== screenEnd,
    `control: mid-replay the screen showed joint 0 at ${c1.drawn.toFixed(3)}, not the true ${c1.live.toFixed(3)}, and changed when skipped`);
  log(camMid === camEnd, `camera_image() mid-replay shows the true state: the same bytes as after the replay (${camMid.slice(0, 8)} = ${camEnd.slice(0, 8)})`);
  await page.ev(`window._roboDemo.setPaused(false, 'user')`);

  // The Run button mid-replay: the script reads the true state first.
  const [qEnd2] = await py(`
move_joints({joint_names()[0]: 0.9}, seconds=3.0)
[float(get_qpos()[0])]`);
  await sleep(500);
  const ran = await page.ev(`(() => {
    const code = "print('RS_START', repr(float(get_qpos()[0])))";
    if (!window.setPythonScript(code, { silent: true })) return { clicked: false };
    const shown = window.__drawnQ0;
    document.getElementById('run-python').click();
    return { clicked: true, shown };
  })()`);
  log(ran.clicked && Math.abs(ran.shown - qEnd2) > 0.01, `control: Run is pressed mid-replay, with joint 0 drawn at ${ran.shown?.toFixed(3)}`);
  await sleep(1500);
  const outText = await page.ev(`(document.getElementById('python-output')?.textContent || document.querySelector('.python-output')?.textContent || '')`);
  const s0 = /RS_START ([-\d.e]+)/.exec(outText);
  log(s0 && Number(s0[1]) === qEnd2, `a script started with Run mid-replay reads the true state first (${s0 ? s0[1] : 'no output: ' + outText.slice(-160)})`);

  const errs = page.events.filter((e) => /exception|error/i.test(e.type || '') && !/favicon/.test(JSON.stringify(e)));
  log(errs.length === 0, `no page exceptions (${errs.length})`);
} catch (e) {
  log(false, `probe threw: ${e.message}`);
} finally {
  page.close();
}
process.exit(out.some((l) => l.startsWith('FAIL')) ? 1 : 0);
