// Render parity: the same scene and cameras drawn by native MuJoCo 3.14 and by the
// browser, compared pixel by pixel.
//
//   npm run render:parity                          this checkout
//   npm run render:parity -- --base <checkout>     and prove the capture is unchanged
//
// Needs Google Chrome, the network (Pyodide and three.js come from CDNs) and
// tools/physics/.venv (native mujoco + Pillow; see docs/physics-accuracy.md).
// Writes .cache/render-parity/report.md, report.json and every image.
//
// Scenes are test/fixtures/render_parity.xml with its placeholders filled:
//   policy    floor tiled per object (texuniform false), as Meta-World's floor is
//   uniform   floor tiled per metre (texuniform true), as every Menagerie floor is
//   recolour  "policy" with the checker's second colour changed
//
// Gates (exit 1 if any fails):
//   G0  no page exception or console error.
//   G1  determinism: two captures of a paused scene are identical, and a capture after
//       a studio capture is unchanged. Without this, G2 could pass or fail by noise.
//   G2  (with --base) the "policy" and "uniform" captures in profile "mujoco" (what
//       camera_image() and the VLA loop return) are byte-identical to the base
//       checkout's: the screen's realism, and its corrected floor tiling, never reach a
//       policy's eyes until a board run says they may.
//   G3  positive control for G2: recolouring one texture moves the 8x8 luma signature
//       by more than LUMA_CONTROL, natively and in the browser.
//   G4  tiling: the screen's floor (a studio capture of top_cam) has native's checker
//       period within PERIOD_TOL, for both tiling modes. Positive control: native with texrepeat
//       doubled must differ by more than PERIOD_CONTROL, or G4 could not see an error.
// Reported, not gated: each capture against native (mean abs, PSNR, luma8), and the
// base checkout's tiling, to show what G4 caught.

import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { openPage, sleep } from '../browser/cdpPage.mjs';

const REPO = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const args = process.argv.slice(2);
const arg = (n, d) => { const i = args.indexOf(`--${n}`); return i >= 0 ? args[i + 1] : d; };
const BASE = arg('base', null);
const OUT = path.resolve(arg('out', path.join(REPO, '.cache/render-parity')));
const PY = path.join(REPO, 'tools/physics/.venv/bin/python');
const W = 320, H = 240;
const LUMA_CONTROL = 3;            // of 255; a recoloured checker moves it by far more
const PERIOD_TOL = 0.05;
const PERIOD_CONTROL = 0.3;
fs.mkdirSync(OUT, { recursive: true });

const fixture = fs.readFileSync(path.join(REPO, 'test/fixtures/render_parity.xml'), 'utf8');
const fill = ({ recolour = '0.85 0.85 0.8', uniform = 'false', repeat = '8 8' } = {}) => fixture
  .replace('rgb2="RECOLOUR"', `rgb2="${recolour}"`)
  .replace('texuniform="UNIFORM"', `texuniform="${uniform}"`)
  .replace('texrepeat="REPEAT"', `texrepeat="${repeat}"`);
const scenes = {
  policy: fill(),
  uniform: fill({ uniform: 'true' }),
  recolour: fill({ recolour: '0.9 0.55 0.1' }),
};
const nativeOnly = { uniform_2x: fill({ uniform: 'true', repeat: '16 16' }) };
for (const [k, xml] of Object.entries({ ...scenes, ...nativeOnly })) fs.writeFileSync(path.join(OUT, `${k}.xml`), xml);

const py = (script, ...a) => execFileSync(PY, [path.join(REPO, 'tools/render', script), ...a], { encoding: 'utf8' }).trim();
const json = (out) => JSON.parse(out.split('\n').pop());
const compare = (a, b) => json(py('compare.py', path.join(OUT, a), path.join(OUT, b)));
const period = (a) => json(py('compare.py', '--period', path.join(OUT, a))).period_px;

// ── native ──
let nativeVersion = '';
for (const k of Object.keys({ ...scenes, ...nativeOnly })) {
  for (const cam of ['parity_cam', 'top_cam']) {
    nativeVersion = py('native_render.py', path.join(OUT, `${k}.xml`), cam, path.join(OUT, `native-${k}-${cam}.png`), String(W), String(H)).split(' ').pop();
  }
}

// ── browser ──
const savePng = (name, dataUrl) => fs.writeFileSync(path.join(OUT, name), Buffer.from(String(dataUrl).split(',')[1], 'base64'));

async function browserCaptures(root, tag, { studio = false } = {}) {
  const page = await openPage({ root, port: 8797, cdpPort: 9337, profile: path.join(OUT, 'chrome-profile') });
  try {
    await page.boot();
    await page.until('the scene and camera APIs', `typeof window.robospaceLoadScene === 'function' && typeof window.renderCameraImage === 'function'`, 240000);
    const load = async (xml) => {
      await page.ev(`(async () => { await window.robospaceLoadScene(${JSON.stringify(xml)}, null, 'render_parity'); return true; })()`, 240000);
      await page.until('idle', `document.getElementById('sim-status')?.classList.contains('ready')`, 120000);
      // Paused, so nothing moves between captures (the pause button, as a user would).
      await page.ev(`(() => { const d = window._roboDemo; if (!d.params.paused) document.getElementById('pause-button').click(); return true; })()`);
      await sleep(1500);
    };
    // The base checkout's renderCameraImage takes four arguments; the fifth is ignored there.
    const capture = (cam, profile) => page.ev(`window.renderCameraImage(${JSON.stringify(cam)}, ${W}, ${H}, 'base64', ${JSON.stringify(profile)})`);
    for (const [k, xml] of Object.entries(scenes)) {
      await load(xml);
      savePng(`${tag}-${k}-parity_cam-mujoco.png`, await capture('parity_cam', 'mujoco'));
      savePng(`${tag}-${k}-top_cam-mujoco.png`, await capture('top_cam', 'mujoco'));
      if (studio) savePng(`${tag}-${k}-top_cam-studio.png`, await capture('top_cam', 'studio'));
      if (k !== 'policy') continue;
      savePng(`${tag}-${k}-parity_cam-mujoco-again.png`, await capture('parity_cam', 'mujoco'));
      if (studio) {
        savePng(`${tag}-${k}-parity_cam-studio.png`, await capture('parity_cam', 'studio'));
        savePng(`${tag}-${k}-parity_cam-mujoco-after-studio.png`, await capture('parity_cam', 'mujoco'));
        fs.writeFileSync(path.join(OUT, `${tag}-${k}-screen.png`), await page.screenshot());
      }
    }
    return { errors: page.events.filter((e) => e.kind === 'exception' || e.kind === 'console.error').map((e) => e.text.split('\n').slice(0, 3).join(' | ')) };
  } finally {
    page.close();
    await sleep(500);
  }
}

const results = { gates: [], info: {}, pageErrors: {} };
const gate = (name, ok, detail) => { results.gates.push({ name, ok, detail }); console.log(`${ok ? 'ok  ' : 'FAIL'}  ${name}: ${detail}`); };

const current = await browserCaptures(REPO, 'current', { studio: true });
results.pageErrors.current = current.errors;
gate('G0 no page exceptions or console errors', current.errors.length === 0, current.errors.join(' || ') || 'none');

const det = compare('current-policy-parity_cam-mujoco.png', 'current-policy-parity_cam-mujoco-again.png');
gate('G1 two captures of a paused scene are identical', det.identical, JSON.stringify(det));
const after = compare('current-policy-parity_cam-mujoco.png', 'current-policy-parity_cam-mujoco-after-studio.png');
gate('G1 a capture after a studio capture is unchanged', after.identical, JSON.stringify(after));

if (BASE) {
  const base = await browserCaptures(path.resolve(BASE), 'base');
  results.pageErrors.base = base.errors;
  const same = compare('base-policy-parity_cam-mujoco.png', 'current-policy-parity_cam-mujoco.png');
  gate('G2 the "policy" capture is byte-identical to the base checkout', same.identical, JSON.stringify(same));
  const sameTop = compare('base-policy-top_cam-mujoco.png', 'current-policy-top_cam-mujoco.png');
  gate('G2 the "policy" top-down capture is byte-identical to the base checkout', sameTop.identical, JSON.stringify(sameTop));
  // Menagerie floors too: their native tiling is on the screen only until a board run.
  for (const cam of ['parity_cam', 'top_cam']) {
    const u = compare(`base-uniform-${cam}-mujoco.png`, `current-uniform-${cam}-mujoco.png`);
    gate(`G2 the "uniform" (Menagerie floor) ${cam} capture is byte-identical to the base checkout`, u.identical, JSON.stringify(u));
  }
  results.info.base_uniform_period_px = period('base-uniform-top_cam-mujoco.png');
}

const nativeCtl = compare('native-policy-parity_cam.png', 'native-recolour-parity_cam.png');
gate('G3 native: recolouring the floor texture is visible', nativeCtl.luma8 > LUMA_CONTROL, JSON.stringify(nativeCtl));
const browserCtl = compare('current-policy-parity_cam-mujoco.png', 'current-recolour-parity_cam-mujoco.png');
gate('G3 browser: recolouring the floor texture is visible', browserCtl.luma8 > LUMA_CONTROL, JSON.stringify(browserCtl));

const rel = (a, b) => Math.abs(a - b) / b;
const pNative = { policy: period('native-policy-top_cam.png'), uniform: period('native-uniform-top_cam.png'), uniform_2x: period('native-uniform_2x-top_cam.png') };
gate('G4 control: native at twice the repeat has a clearly different period', rel(pNative.uniform_2x, pNative.uniform) > PERIOD_CONTROL,
  `uniform ${pNative.uniform} px, doubled ${pNative.uniform_2x} px`);
for (const k of ['policy', 'uniform']) {
  // The screen's tiling, in a studio capture; the policy capture keeps the old tiling.
  const pb = period(`current-${k}-top_cam-studio.png`);
  gate(`G4 ${k}: the screen's floor tiles as native does`, rel(pb, pNative[k]) < PERIOD_TOL, `browser ${pb} px, native ${pNative[k]} px`);
  results.info[`capture_${k}_period_px`] = period(`current-${k}-top_cam-mujoco.png`);
}
if (results.info.base_uniform_period_px != null) {
  console.log(`base checkout, uniform floor: ${results.info.base_uniform_period_px} px against native ${pNative.uniform} px`);
}

for (const k of Object.keys(scenes)) results.info[`${k}: capture (mujoco) vs native`] = compare(`current-${k}-parity_cam-mujoco.png`, `native-${k}-parity_cam.png`);
results.info['policy: capture (studio) vs native'] = compare('current-policy-parity_cam-studio.png', 'native-policy-parity_cam.png');
results.info.native_period_px = pNative;

fs.writeFileSync(path.join(OUT, 'report.json'), `${JSON.stringify(results, null, 2)}\n`);
const md = [
  '# Render parity',
  '',
  `Scene: test/fixtures/render_parity.xml, ${W}x${H}. Native: MuJoCo ${nativeVersion}.${BASE ? ` Base checkout: ${BASE}.` : ''}`,
  '',
  '| gate | result | detail |',
  '|---|---|---|',
  ...results.gates.map((g) => `| ${g.name} | ${g.ok ? 'ok' : 'FAIL'} | \`${g.detail}\` |`),
  '',
  '| comparison | mean abs | PSNR dB | luma8 |',
  '|---|---|---|---|',
  ...Object.entries(results.info).filter(([, v]) => v && typeof v === 'object' && 'mean_abs' in v)
    .map(([k, v]) => `| ${k} | ${v.mean_abs} | ${v.psnr ?? 'inf'} | ${v.luma8} |`),
  '',
  `Checker period from top_cam, native: ${JSON.stringify(pNative)}${results.info.base_uniform_period_px != null ? `; base checkout, uniform: ${results.info.base_uniform_period_px}` : ''}.`,
  '',
  'Images: native-*.png (MuJoCo), current-*-mujoco.png (the capture), current-policy-parity_cam-studio.png, current-policy-screen.png.',
  '',
];
fs.writeFileSync(path.join(OUT, 'report.md'), md.join('\n'));
const failed = results.gates.filter((g) => !g.ok).length;
console.log(`\n${failed ? `${failed} gate(s) failed` : 'all gates passed'}: ${path.join(OUT, 'report.md')}`);
process.exit(failed ? 1 : 0);
