// tools/browser/replay-state.mjs   (npm run test:browser:replay)
//
// The real page, in headless Chrome: who owns the simulation state while a recorded motion
// replays (examples/utils/motionRunner.js). A script leaves a 3 s move replaying; then:
//   - the replay has kept the true end state aside and shows an earlier pose (control);
//   - after yield_control() Python reads the true state, while the screen keeps replaying;
//   - a script started with the Run button mid-replay reads the true state first, and its
//     set_qpos lands on it;
//   - the replay ends on that write, not on the first script's end state.
// test:physics-options covers the same rule in Node against a real model; this is the
// check that the page wires it (render loop, Run handler, frame waits) as the Node test's
// source scans say it does. Ports 8798/9338; the Chrome profile is under .cache/.

import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { openPage, sleep } from './cdpPage.mjs';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const out = [];
const log = (ok, m) => { out.push(`${ok ? 'ok  ' : 'FAIL'}  ${m}`); console.log(out.at(-1)); };
const page = await openPage({ port: 8798, cdpPort: 9338, profile: path.join(REPO, '.cache/replay-state/chrome-profile') });
try {
  await page.boot();
  await page.until('prelude', `!!(window.pyodide && window.pyodide.globals.get('move_joints'))`, 180000);
  // As the Run handler does before every script (yield_control reads it).
  const py = (code) => page.ev(`(async () => { window._pythonShouldStop = false; const r = await window.pyodide.runPythonAsync(${JSON.stringify(code)}); return r && r.toJs ? r.toJs() : r; })()`);
  const live0 = () => page.ev(`window._roboDemo.simulation.qpos[0]`);
  // Script A: a 3 s move of the first joint, recorded and left replaying.
  const q0 = await live0();
  const qEnd = await py(`
move_joints({joint_names()[0]: 1.2}, seconds=3.0)
float(get_qpos()[0])`);
  log(Math.abs(qEnd - q0) > 1, `script A moves joint 0 from ${q0.toFixed(3)} to ${qEnd.toFixed(3)} (target 1.2), left replaying`);
  await sleep(600);
  const st = await page.ev(`({ replaying: !!window._roboDemo.playback?.replaying, q: window._roboDemo.simulation.qpos[0], fin: window._roboDemo.playback?.finalState?.qpos?.[0] })`);
  log(st.replaying && Math.abs(st.q - qEnd) > 0.05 && Math.abs(st.fin - qEnd) < 1e-9,
    `control: 0.6 s into the replay the page shows ${st.q.toFixed(3)}, keeps ${st.fin?.toFixed(3)} aside, replaying=${st.replaying}`);
  // Script B, mid-replay: after a frame wait it reads the true state.
  const afterWait = await py(`
await yield_control()
float(get_qpos()[0])`);
  log(Math.abs(afterWait - qEnd) < 1e-9, `after yield_control() mid-replay, get_qpos() reads the true ${afterWait.toFixed(4)}`);
  const shown = await page.ev(`window._roboDemo.playback ? window._roboDemo.simulation.qpos[0] : null`);
  await sleep(200);
  const shown2 = await page.ev(`window._roboDemo.playback ? window._roboDemo.simulation.qpos[0] : null`);
  log(shown2 !== null && Math.abs(shown2 - qEnd) > 0.01, `and the screen keeps replaying (${shown2?.toFixed(3)})`);
  // The Run button path: put a script in the editor and press Run mid-replay.
  const ran = await page.ev(`(() => {
    const code = "print('RS_START', float(get_qpos()[0]))\\nset_qpos([0.0] + list(get_qpos())[1:])\\nc = list(get_control())\\nc[0] = 0.0\\nset_control(c)\\nprint('RS_PROBE', float(get_qpos()[0]))";
    if (!window.setPythonScript(code, { silent: true })) return { clicked: false };
    const d = window._roboDemo;
    const state = { replaying: !!d.playback?.replaying, shown: d.simulation.qpos[0] };
    document.getElementById('run-python').click();
    return { clicked: true, ...state };
  })()`);
  log(ran.clicked && ran.replaying && Math.abs(ran.shown - qEnd) > 0.01,
    `control: Run is pressed mid-replay, with ${ran.shown?.toFixed(3)} on screen`);
  await sleep(1500);
  const outText = await page.ev(`(document.getElementById('python-output')?.textContent || document.querySelector('.python-output')?.textContent || '')`);
  const s0 = /RS_START ([-\d.e]+)/.exec(outText);
  log(s0 && Math.abs(Number(s0[1]) - qEnd) < 1e-9, `a script started with Run mid-replay reads the true state first (${s0 ? s0[1] : 'no output: ' + outText.slice(-160)})`);
  const m = /RS_PROBE ([-\d.e]+)/.exec(outText);
  log(m && Math.abs(Number(m[1])) < 1e-9, `and its set_qpos writes joint 0 = 0 (${m ? m[1] : 'no output'})`);
  await page.until('replay over', `!window._roboDemo.playback`, 15000);
  const end = await live0();
  // The script also set joint 0's target to 0, so live physics after the replay holds it
  // there; ending on script A's state instead would put it back at qEnd.
  log(Math.abs(end) < 0.01 && Math.abs(end - qEnd) > 0.5, `the replay ends on the script's write, not on script A's end state (joint 0 = ${end.toFixed(4)}, script A ended at ${qEnd.toFixed(3)})`);
  const errs = page.events.filter((e) => /exception|error/i.test(e.type || '') && !/favicon/.test(JSON.stringify(e)));
  log(errs.length === 0, `no page exceptions (${errs.length})`);
} catch (e) {
  log(false, `probe threw: ${e.message}`);
} finally {
  page.close();
}
process.exit(out.some((l) => l.startsWith('FAIL')) ? 1 : 0);
