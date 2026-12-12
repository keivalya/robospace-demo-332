// tools/browser/capture-cameras.mjs   (npm run test:browser:cameras [-- <checkout>])
//
// A synthetic camera's capture must not depend on which camera was captured before it.
// The Panda VLA loop captures front_camera and gripper_camera alternately; until this
// check existed, each was aimed from the previous capture's position, because three's
// lookAt() reads a stale matrixWorld while matrixAutoUpdate is off (docs/rendering.md,
// "Synthetic cameras are aimed from the previous capture").
//
// For each synthetic camera on the default robot (UR5e, which has no camera of its own),
// paused: capture it after itself and after each other camera, and compare bytes.
// Controls: the cameras show different views, and no image is blank, so equal bytes
// mean something. Pass another checkout to run the same checks there: on one without
// the fix (main at 61bda86), the "after another camera" checks must fail.
// Ports 8800/9340.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { openPage, sleep } from './cdpPage.mjs';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const root = path.resolve(process.argv[2] || REPO);
const OUT = path.join(REPO, '.cache/capture-cameras');
fs.mkdirSync(OUT, { recursive: true });
const out = [];
const log = (ok, m) => { out.push(`${ok ? 'ok  ' : 'FAIL'}  ${m}`); console.log(out.at(-1)); };
console.log(`checkout: ${root}`);
const page = await openPage({ root, port: 8800, cdpPort: 9340, profile: path.join(OUT, 'chrome-profile') });
try {
  await page.boot();
  await page.until('prelude', `!!(window.pyodide && window.pyodide.globals.get('camera_image'))`, 180000);
  const py = (code) => page.ev(`(async () => { window._pythonShouldStop = false; const r = await window.pyodide.runPythonAsync(${JSON.stringify(code)}); return r && r.toJs ? r.toJs() : r; })()`);
  await page.ev(`window._roboDemo.setPaused(true, 'user')`);
  await sleep(400);
  await py(`
import numpy as np
def _rs_grab(cam):
    return camera_image(cam, 256, 256).astype(np.float64)
`);
  const cams = ['front_camera', 'gripper_camera', 'overhead_camera'];
  // r[a][b]: camera a captured right after camera b, as {std, diff against a after a}.
  const r = await py(`
import json
cams = ${JSON.stringify(cams)}
_rs_grab(cams[0])
ref = {}
for a in cams:
    _rs_grab(a)
    ref[a] = _rs_grab(a)
res = {}
for a in cams:
    res[a] = {}
    for b in cams:
        if a == b:
            continue
        _rs_grab(b)
        img = _rs_grab(a)
        res[a][b] = float(np.abs(img - ref[a]).mean())
views = {a: {b: float(np.abs(ref[a] - ref[b]).mean()) for b in cams if b != a} for a in cams}
std = {a: float(ref[a].std()) for a in cams}
json.dumps({'after': res, 'views': views, 'std': std})`);
  const { after, views, std } = JSON.parse(r);
  for (const a of cams) {
    log(std[a] > 5, `control: ${a} is not blank (std ${std[a].toFixed(1)} of 255)`);
  }
  log(views.front_camera.gripper_camera > 5 && views.front_camera.overhead_camera > 5 && views.gripper_camera.overhead_camera > 5,
    `control: the three cameras show different views (mean differences ${Object.values(views.front_camera).concat(views.gripper_camera.overhead_camera).map((v) => v.toFixed(1)).join(', ')} of 255)`);
  for (const a of cams) {
    for (const [b, d] of Object.entries(after[a])) {
      log(d === 0, `${a} captured after ${b} is the same image as after itself (mean difference ${d.toFixed(2)} of 255)`);
    }
  }
} catch (e) {
  log(false, `probe threw: ${e.message}`);
} finally {
  page.close();
}
process.exit(out.some((l) => l.startsWith('FAIL')) ? 1 : 0);
