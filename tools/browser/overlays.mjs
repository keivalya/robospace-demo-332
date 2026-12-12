// tools/browser/overlays.mjs   (npm run test:browser:overlays)
//
// The teaching overlays and live-plot sources in the real page, in headless Chrome:
//   - visualize() turns the overlays on, and the toolbar's checkboxes follow it;
//   - with the simulation paused, the screen changes when they come on (control: two
//     screenshots with them off are the same bytes);
//   - camera_image() is the same bytes with them on and off: a policy never sees them;
//   - in the kitchen, contacts() lists the props resting on the worktop, with forces,
//     and the overlays draw a dot per contact;
//   - energy() and plot('energy'), plot('contact_force'): the plot samples while the
//     simulation runs live;
//   - a mistake (visualize(com=1), plot('torque')) is refused and changes nothing.
// Screenshots go to .cache/overlays/ for a person to look at. Ports 8799/9339.

import fs from 'node:fs';
import path from 'node:path';
import { createHash } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { openPage, sleep } from './cdpPage.mjs';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const OUT = path.join(REPO, '.cache/overlays');
fs.mkdirSync(OUT, { recursive: true });
const out = [];
const log = (ok, m) => { out.push(`${ok ? 'ok  ' : 'FAIL'}  ${m}`); console.log(out.at(-1)); };
const md5 = (buf) => createHash('md5').update(buf).digest('hex');
const page = await openPage({ port: 8799, cdpPort: 9339, profile: path.join(OUT, 'chrome-profile') });
try {
  await page.boot();
  await page.until('prelude', `!!(window.pyodide && window.pyodide.globals.get('visualize'))`, 180000);
  const py = (code) => page.ev(`(async () => { window._pythonShouldStop = false; const r = await window.pyodide.runPythonAsync(${JSON.stringify(code)}); return r && r.toJs ? r.toJs({ dict_converter: Object.fromEntries }) : r; })()`);
  const shot = async (name) => { const b = await page.screenshot(); fs.writeFileSync(path.join(OUT, `${name}.png`), b); return md5(b); };
  // Two captures, keeping the second (docs/rendering.md, "Synthetic cameras are aimed
  // from the previous capture").
  const camHash = () => py(`import hashlib\ncamera_image()\nhashlib.md5(camera_image().tobytes()).hexdigest()`);
  const boxes = () => page.ev(`Object.fromEntries([...document.querySelectorAll('#overlay-menu input[data-visualizer]')].map((b) => [b.dataset.visualizer, b.checked]))`);

  // In the kitchen: props resting on the worktop give contacts.
  await py(`await load_environment('kitchen')`);
  await sleep(1500);
  await page.ev(`window._roboDemo.setPaused(true, 'user')`);
  await sleep(400);

  const offA = await shot('off-a');
  await sleep(300);
  const offB = await shot('off-b');
  log(offA === offB, 'control: paused, two screenshots with the overlays off are the same bytes');
  const camOff = await camHash();

  const on = await py(`visualize(contacts=True, com=True, joint_axes=True, frames=True)`);
  await sleep(400);
  log(on && on.contacts && on.com && on.joint_axes && on.frames, `visualize() turns all four on: ${JSON.stringify(on)}`);
  const ticked = await boxes();
  log(Object.keys(ticked).length === 4 && Object.values(ticked).every(Boolean), `the toolbar's checkboxes follow: ${JSON.stringify(ticked)}`);
  const onShot = await shot('on');
  log(onShot !== offA, 'paused, the screen changes when the overlays come on');
  const camOn = await camHash();
  log(camOn === camOff, `camera_image() is the same bytes with the overlays on and off (${camOn.slice(0, 8)} = ${camOff.slice(0, 8)})`);
  const last = await page.ev(`window._roboDemo.visualizers.last`);
  // What the overlays cost a frame: all four on, in the kitchen. JavaScript and WASM
  // calls, not drawing, so SwiftShader does not inflate it much.
  const ms = await page.ev(`(() => { const d = window._roboDemo, v = d.visualizers; v.update(d.model, d.simulation);
    const t0 = performance.now(); for (let i = 0; i < 50; i++) v.update(d.model, d.simulation); return (performance.now() - t0) / 50; })()`);
  log(ms < 4, `all four overlays cost ${ms.toFixed(2)} ms a frame to update in the kitchen`);
  log(last.centers >= 1 && last.axes >= 1 && last.frames >= 1, `drawn: ${JSON.stringify(last)}`);

  // contacts(): a prop resting on the worktop.
  const cs = await py(`
import json
cs = contacts()
json.dumps(cs)`);
  const list = JSON.parse(cs);
  await sleep(400);          // a redraw, from the same paused state contacts() read
  const drawn = await page.ev(`window._roboDemo.visualizers.last.contacts`);
  const props = list.filter((c) => /rs_env_prop|^rs_env_/.test(`${c.body1} ${c.body2}`));
  log(list.length >= 1 && list.length === drawn, `contacts() lists ${list.length}, and the overlay draws a dot for each (${drawn})`);
  const keys = ['geom1', 'geom2', 'body1', 'body2', 'pos', 'normal', 'dist', 'normal_force', 'force'];
  log(list.every((c) => keys.every((k) => k in c)) && list.every((c) => c.normal_force >= 0 && c.force.length === 3),
    'each has names, position, normal, distance and forces; normal forces are pushes, never pulls');
  log(props.length >= 1, `some are the room's props resting on it (${props.length})`);

  // Energy.
  const e = await py(`energy()`);
  log(e && Math.abs(e.total - (e.potential + e.kinetic)) < 1e-9 && Number.isFinite(e.potential), `energy(): ${JSON.stringify(e)}`);

  // A mistake changes nothing.
  const refused = await py(`
r = []
for call in (lambda: visualize(com=1), lambda: plot('torque')):
    try:
        call()
        r.append('accepted')
    except ValueError as err:
        r.append(str(err))
r`);
  const after = await boxes();
  log(/True or False/.test(refused[0]) && /plot source/.test(refused[1]) && Object.values(after).every(Boolean),
    `visualize(com=1) and plot('torque') are refused, and nothing changed: ${refused.map((s) => s.slice(0, 40)).join(' | ')}`);

  // The live plot: energy, then contact force, while the simulation runs.
  // One sample per frame that stepped, so count the frames too: SwiftShader draws the
  // kitchen with every overlay on at a few frames a second.
  // Counts frames for at least `ms` and at least `min` frames (a loaded machine drew
  // 3 frames in 2 s once), giving up after 30 s.
  const frames = (ms, min = 8) => page.ev(`new Promise((r) => { let n = 0; const t0 = performance.now(); const f = () => { n++; const t = performance.now() - t0; if ((t < ${ms} || n < ${min}) && t < 30000) requestAnimationFrame(f); else r(n); }; requestAnimationFrame(f); })`);
  const pe = await py(`plot('energy')`);
  await page.ev(`window._roboDemo.setPaused(false, 'user')`);
  const nE = await frames(2000);
  const plotE = await page.ev(`(() => { const p = window._roboDemo.livePlotter; return { visible: p.visible, count: p._count, traces: p._data.length, source: document.getElementById('live-plot-source')?.value }; })()`);
  log(pe.source === 'energy' && pe.visible && plotE.visible && plotE.count >= 5 && plotE.count >= nE - 3 && plotE.traces === 3 && plotE.source === 'energy',
    `plot('energy') shows the plot and samples three traces on every frame while running (${plotE.count} samples in ${nE} frames)`);
  await shot('plot-energy');
  await py(`plot('contact_force')`);
  await frames(1500);
  const plotF = await page.ev(`(() => { const p = window._roboDemo.livePlotter; const h = (p._head - 1 + p._data[0].length) % p._data[0].length; return { count: p._count, traces: p._data.length, last: p._data.map((d) => d[h]), labels: p._labels }; })()`);
  log(plotF.traces === 1 && plotF.count >= 5 && plotF.last.every(Number.isFinite) && JSON.stringify(plotF.labels) === '["on the robot"]',
    `plot('contact_force') on a fixed arm samples the force on it alone, no weight beside it: ${plotF.last.map((v) => v.toFixed(2)).join(', ')} N, legend ${JSON.stringify(plotF.labels)}`);
  await shot('plot-contact-force');
  const hidden = await py(`plot(show=False)`);
  const btn = await page.ev(`document.getElementById('plot-toggle-button')?.classList.contains('active')`);
  log(hidden.visible === false && btn === false, 'plot(show=False) hides it, and the toolbar button follows');

  // Real clicks: open the menu with the Show button, untick "Centre of mass".
  const centre = async (sel) => page.ev(`(() => { const r = document.querySelector(${JSON.stringify(sel)}).getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2]; })()`);
  const click = async (sel) => {
    const [x, y] = await centre(sel);
    for (const type of ['mouseMoved', 'mousePressed', 'mouseReleased']) {
      await page.send('Input.dispatchMouseEvent', { type, x, y, button: 'left', clickCount: 1 });
    }
    await sleep(250);
  };
  await click('#overlay-toggle-button');
  const menuOpen = await page.ev(`!document.getElementById('overlay-menu').hidden && document.getElementById('overlay-toggle-button').getAttribute('aria-expanded') === 'true'`);
  await shot('menu');
  await click('#overlay-menu input[data-visualizer="com"]');
  const clicked = await page.ev(`window._roboDemo.visualizers.state`);
  log(menuOpen && clicked.com === false && clicked.contacts && clicked.joint_axes && clicked.frames,
    `clicking Show opens the menu; clicking "Centre of mass" turns that one off alone: ${JSON.stringify(clicked)}`);
  await click('#overlay-toggle-button');

  // Off again.
  const offAll = await py(`visualize(contacts=False, com=False, joint_axes=False, frames=False)`);
  log(Object.values(offAll).every((v) => v === false) && Object.values(await boxes()).every((v) => !v), 'all off, and the checkboxes follow');

  // A robot that stands on its own: H1, alone on a floor. Its centre of mass gets the
  // line down to the floor; the UR5e above, bolted to the island, did not.
  await page.ev(`window._roboDemo.setPaused(false, 'user')`);
  await py(`await load_robot('unitree_h1')`);
  await py(`visualize(com=True, contacts=True)`);
  await sleep(300);
  await page.ev(`window._roboDemo.setPaused(true, 'user')`);
  await sleep(400);
  const h1 = await page.ev(`(() => { const v = window._roboDemo.visualizers; return { last: v.last, feet: v.pools.comFeet.mesh.count, lines: v.comLines.geometry.drawRange.count }; })()`);
  await shot('h1-com');
  log(h1.last.centers === 1 && h1.feet === 1 && h1.lines === 2 && h1.last.contacts >= 1,
    `H1 on a floor: one centre of mass with its line down to the floor, ${h1.last.contacts} contacts at the feet`);
  await py(`visualize(com=False, contacts=False)`);

  const errs = page.events.filter((x) => /exception|error/i.test(x.type || '') && !/favicon/.test(JSON.stringify(x)));
  log(errs.length === 0, `no page exceptions (${errs.length})${errs.length ? ': ' + JSON.stringify(errs[0]).slice(0, 200) : ''}`);
} catch (e) {
  log(false, `probe threw: ${e.message}`);
} finally {
  page.close();
}
console.log(`screenshots: ${OUT}`);
process.exit(out.some((l) => l.startsWith('FAIL')) ? 1 : 0);
