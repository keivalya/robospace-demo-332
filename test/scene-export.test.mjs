// export_scene(): the zip loads in native MuJoCo 3.14 and runs as this build runs.
//
//   npm run test:export        (no network; the native part needs tools/physics/.venv,
//                               see docs/physics-accuracy.md, else it is SKIPPED, exit 1,
//                               unless ALLOW_SKIP=1)
//
// The uploaded fixture arm is placed in the kitchen (drawer, props) by the product's own
// controller, driven for 0.5 s with the integrator changed to RK4 through
// writePhysicsOptions (set_physics), and exported mid-run. Then:
//   - the zip is read back by Python's zipfile, CRCs checked, deflated and stored;
//   - load_in_mujoco.py from the zip loads it natively, and both sides step 1 s more
//     with the same controls; the robot's dofs and the props are compared;
//   - controls: the XML alone (no exported state) and the state without the exported
//     options must both be clearly further from this build, or the comparison could
//     not see what the export carries.

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

globalThis.window = {
  location: { search: '', origin: 'http://localhost:8000', hostname: 'localhost' },
  addEventListener: () => {},
  removeEventListener: () => {},
  parent: { postMessage: () => {} },
};
globalThis.document = { getElementById: () => null };

const { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk } = await import('./envHarness.mjs');
const { EnvironmentController } = await import('../examples/utils/environmentUI.js');
const { buildSceneExport, zipFiles, crc32, collectSceneFiles, LOADER_PY } = await import('../examples/utils/sceneExport.js');
const { writePhysicsOptions } = await import('../examples/utils/physicsOptions.js');

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));

const REPO = fileURLToPath(new URL('..', import.meta.url));
const PY = path.join(REPO, 'tools/physics/.venv/bin/python');
const OUT = fs.mkdtempSync(path.join(os.tmpdir(), 'rs-export-'));

console.log('zip writer');
{
  check(crc32(new TextEncoder().encode('123456789')) === 0xcbf43926, 'CRC-32 of "123456789" is the standard check value cbf43926');
  const files = [{ path: 'a.txt', bytes: new TextEncoder().encode('hello '.repeat(100)) }, { path: 'dir/b.bin', bytes: new Uint8Array([0, 1, 2, 255]) }];
  const z1 = await zipFiles(files);
  const z2 = await zipFiles(files);
  check(Buffer.compare(Buffer.from(z1), Buffer.from(z2)) === 0, 'two zips of the same files are byte-identical');
  const stored = await zipFiles(files, { compress: false });
  check(z1.length < stored.length, `deflate is used where it helps (${z1.length} B against ${stored.length} B stored)`);
}

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
const vec = () => ({ v: [0, 0, 0], toArray() { return this.v.slice(); }, fromArray(a) { this.v = a.slice(); return this; } });
demo.camera = { position: vec() };
demo.controls = { target: vec(), update() {} };
let simTime = 0;
demo.simClock = { get time() { return simTime; }, advance(n, dt) { simTime += n * dt; }, reset(t = 0) { simTime = t; } };
const env = new EnvironmentController(demo, { say: () => {} });
env._readRoomXml = readRoomXmlFromDisk;
demo.environments = env;
const FS = mujoco.FS;

console.log('a root-level scene is refused');
{
  let msg = '';
  try { collectSceneFiles(FS, 'scene.xml'); } catch (e) { msg = e.message; }
  check(/not in a folder of its own/.test(msg), `"${msg.slice(0, 80)}"`);
}

// The uploaded arm in the kitchen, as the toolbar would place it.
const FIXTURE = fileURLToPath(new URL('./fixtures/upload_arm/scene.xml', import.meta.url));
for (const d of ['/working/custom_scenes', '/working/custom_scenes/upload_arm']) {
  try { FS.mkdir(d); } catch (_) { /* exists */ }
}
FS.writeFile('/working/custom_scenes/upload_arm/scene.xml', fs.readFileSync(FIXTURE, 'utf8'));
FS.writeFile('/working/custom_scenes/upload_arm/robospace_upload.json', JSON.stringify({ schema: 1, entry: 'scene.xml', label: 'fixture arm' }));
await demo.reloadScene('custom_scenes/upload_arm/scene.xml');
await env.apply('kitchen', env.describeScene().robot);
const model = demo.model;
const sim = demo.simulation;
const robotNq = model.jnt_qposadr ? (() => {
  // The robot's dofs lead (its <include> is first): everything before the first room joint or prop.
  const names = new TextDecoder().decode(model.names);
  for (let j = 0; j < model.njnt; j++) {
    const a = model.name_jntadr[j];
    const n = names.slice(a, names.indexOf('\0', a));
    if (n.startsWith('rs_env') || model.jnt_type[j] === 0) return model.jnt_qposadr[j];
  }
  return model.nq;
})() : model.nq;
check(robotNq > 0 && robotNq < model.nq, `the arm has ${robotNq} of the scene's ${model.nq} qpos (the rest are the drawer and props)`);

// Driven for 0.5 s under RK4, then exported mid-run.
writePhysicsOptions(model, { integrator: 'RK4' });
const dt = model.opt.timestep;
const drive = (k) => { for (let i = 0; i < model.nu; i++) sim.ctrl[i] = 0.3 * Math.sin(0.7 * k * dt + i); };
let k = 0;
for (; k < Math.round(0.5 / dt); k++) { drive(k); sim.step(); demo.simClock.advance(1, dt); }
const exp = buildSceneExport(demo, { appVersion: 'test', now: new Date(0) });
const zip = await zipFiles(exp.files);
const zipPath = path.join(OUT, exp.name);
fs.writeFileSync(zipPath, zip);
check(exp.manifest.entry === 'scene/robospace_environment.xml' && exp.manifest.environment?.envId === 'kitchen',
  `the manifest names the composed entry and the room (${exp.manifest.entry}, ${exp.manifest.environment?.envId})`);
check(exp.manifest.physics_options.integrator === 1, 'it carries the live integrator (RK4 = 1), which the XML does not');
check(exp.manifest.state.qpos.length === model.nq && exp.manifest.state.qacc_warmstart?.length === model.nv
  && (exp.manifest.spawn_state === null || exp.manifest.spawn_state.qpos.length === model.nq),
  'and the state now, with the solver warm start');
check(exp.files.some((f) => f.path === 'load_in_mujoco.py') && !LOADER_PY.includes('`'), 'and load_in_mujoco.py');
const again = await zipFiles(buildSceneExport(demo, { appVersion: 'test', now: new Date(0) }).files);
check(Buffer.compare(Buffer.from(zip), Buffer.from(again)) === 0, `exporting twice gives the same ${(zip.length / 1024).toFixed(0)} KB zip`);

// This build's next second, with the same controls.
const steps = Math.round(1 / dt);
const controls = [];
for (let s = 0; s < steps; s++, k++) { drive(k); controls.push(Array.from(sim.ctrl)); sim.step(); }
const wasm = Array.from(sim.qpos);
fs.writeFileSync(path.join(OUT, 'controls.json'), JSON.stringify(controls));

console.log('native MuJoCo');
if (!fs.existsSync(PY)) {
  console.log('  SKIPPED  tools/physics/.venv is missing (docs/physics-accuracy.md says how to make it)');
  console.log(`\n${failures} failure(s)`);
  process.exit(failures ? 1 : (process.env.ALLOW_SKIP ? 0 : 1));
}
const script = `
import json, sys, zipfile, pathlib
import numpy as np
import mujoco
zip_path, out_dir, controls_path = sys.argv[1], pathlib.Path(sys.argv[2]), sys.argv[3]
with zipfile.ZipFile(zip_path) as z:
    bad = z.testzip()
    methods = sorted({i.compress_type for i in z.infolist()})
    z.extractall(out_dir)
sys.path.insert(0, str(out_dir))
import load_in_mujoco
controls = json.load(open(controls_path))
def run(model, data):
    for c in controls:
        data.ctrl[:] = c
        mujoco.mj_step(model, data)
    return data.qpos.tolist()
m, d = load_in_mujoco.load()
full = run(m, d)
# Control 1: the XML alone, as a fresh MjData starts it.
m2 = mujoco.MjModel.from_xml_path(str(out_dir / json.load(open(out_dir / "robospace_export.json"))["entry"]))
m2.opt.integrator = 1
xml_only = run(m2, mujoco.MjData(m2))
# Control 2: the exported state, but the file's own options (Euler).
m3, d3 = load_in_mujoco.load()
m3.opt.integrator = 0
no_opts = run(m3, d3)
print(json.dumps({"bad": bad, "methods": methods, "version": mujoco.__version__, "full": full, "xml_only": xml_only, "no_opts": no_opts}))
`;
let native;
try {
  const out = execFileSync(PY, ['-I', '-c', script, zipPath, path.join(OUT, 'unzipped'), path.join(OUT, 'controls.json')], { encoding: 'utf8', maxBuffer: 64 << 20 });
  native = JSON.parse(out.trim().split('\n').pop());
} catch (e) {
  bad(`native run failed: ${String(e.stderr || e.message).split('\n').slice(-4).join(' | ')}`);
  console.log(`\n${failures} failure(s)`);
  process.exit(1);
}
check(native.bad === null && native.methods.includes(8), `Python's zipfile reads it with every CRC correct (methods ${native.methods.join(', ')}; mujoco ${native.version})`);
const maxDiff = (a, b, from, to) => { let m = 0; for (let i = from; i < to; i++) m = Math.max(m, Math.abs(a[i] - b[i])); return m; };
const robot = maxDiff(native.full, wasm, 0, robotNq);
const rest = maxDiff(native.full, wasm, robotNq, model.nq);
const robotXml = maxDiff(native.xml_only, wasm, 0, robotNq);
const robotEuler = maxDiff(native.no_opts, wasm, 0, robotNq);
console.log(`        robot dofs: export ${robot.toExponential(2)}, XML alone ${robotXml.toExponential(2)}, without its options ${robotEuler.toExponential(2)}; props and drawer ${rest.toExponential(2)}`);
check(robot < 1e-8, `the arm's ${robotNq} dofs match this build to ${robot.toExponential(2)} rad after 1 s`);
check(rest < 1e-3, `the drawer and props match to ${rest.toExponential(2)} (resting contact, as in test:physics)`);
check(robotXml > 1e3 * Math.max(robot, 1e-12), `control: the XML alone is ${robotXml.toExponential(2)} away; the exported state is what makes it match`);
check(robotEuler > 1e3 * Math.max(robot, 1e-12), `control: without the exported options (Euler) it is ${robotEuler.toExponential(2)} away`);

fs.rmSync(OUT, { recursive: true, force: true });
console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
