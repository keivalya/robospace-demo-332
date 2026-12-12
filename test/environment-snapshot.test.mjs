// An environment survives save and reload: real MuJoCo, the real ParentBridge
// snapshot code, the real EnvironmentController. A pack robot (Panda, in the
// kitchen) and an uploaded robot (the fixture arm, in the warehouse) are each
// placed, serialized, wiped from MEMFS, and restored from the snapshot alone.
//
//   npm run test:env:snapshot      (Panda from .cache/robot-packs; network on first run)
//
// What is faked: the browser (window, document, camera) — the bridge and the
// controller only need their outlines here. Nothing that decides what is saved or
// restored is faked; ensureRobotPack is the real one, handed the disk cache.

import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

globalThis.window = {
  location: { search: '', origin: 'http://localhost:8000', hostname: 'localhost' },
  addEventListener: () => {},
  removeEventListener: () => {},
  parent: { postMessage: () => {} },
  getPythonScript: () => 'print(environment_info())',
};
globalThis.document = { getElementById: () => null };

const { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk } = await import('./envHarness.mjs');
const { createDiskPackCache } = await import('./diskPackCache.mjs');
const { ParentBridge } = await import('../examples/utils/ParentBridge.js');
const { EnvironmentController } = await import('../examples/utils/environmentUI.js');
const sceneWriter = await import('../examples/utils/sceneWriter.js');
const robotPacks = await import('../examples/utils/robotPacks.js');

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
const vec = () => ({ v: [0, 0, 0], toArray() { return this.v.slice(); }, fromArray(a) { this.v = a.slice(); return this; } });
demo.camera = { position: vec() };
demo.controls = { target: vec(), update() {} };
const cache = createDiskPackCache();

const bridge = new ParentBridge(demo);
demo.parentBridge = bridge;
// The real modules, with the disk cache threaded into the pack fetch the bridge does
// on restore (in the browser that is IndexedDB, which Node does not have).
bridge._agentModulesPromise = Promise.resolve({
  sceneWriter,
  robotPacks: {
    ...robotPacks,
    ensureRobotPack: (m, id, dir, opts = {}) => robotPacks.ensureRobotPack(m, id, dir, { ...opts, cache }),
  },
});
const messages = [];
const env = new EnvironmentController(demo, { packCache: cache, say: (t) => messages.push(t) });
env._readRoomXml = readRoomXmlFromDisk;
demo.environments = env;

const FS = mujoco.FS;
const wipe = (dir) => sceneWriter.rmrf(FS, `/working/${dir}`);
const qposCopy = () => Array.from(demo.simulation.qpos);

async function roundTrip(label, envId, robot, expectFiles, forbidFiles) {
  console.log(`\n${label}`);
  const placed = await env.apply(envId, robot);
  check(env.active?.envId === envId, `placed in the ${envId}`);
  // Move a prop, so restoring the saved state is distinguishable from re-placing.
  const prop = placed.props[0];
  const bodyNames = (await import('../examples/mujocoUtils.js')).readNames(demo.model, demo.model.name_bodyadr, demo.model.nbody, 'body');
  const b = bodyNames.indexOf(prop.name);
  const qadr = demo.model.jnt_qposadr[demo.model.body_jntadr[b]];
  demo.simulation.qpos[qadr] += 0.05;
  demo.simulation.forward();
  demo.camera.position.fromArray([3, 2, 1]);
  const before = { scene: demo.params.scene, qpos: qposCopy(), nbody: demo.model.nbody };

  const snap = JSON.parse(JSON.stringify(bridge.serializeSnapshot()));
  const paths = snap.files.map((f) => f.path.split('/').pop());
  for (const f of expectFiles) check(paths.includes(f), `snapshot inlines ${f}`);
  for (const f of forbidFiles) check(!paths.includes(f), `snapshot does not inline ${f}`);
  const bytes = JSON.stringify(snap).length;
  check(bytes < 200_000, `snapshot is ${(bytes / 1024).toFixed(1)} KB`);
  if (robot.kind === 'pack') {
    check(snap.robotPack?.id === robot.id && snap.robotPack?.commit === robotPacks.packCommit(robot.id),
      `the pack is a reference: ${JSON.stringify(snap.robotPack)}`);
    const dir = snap.entryXmlPath.split('/').slice(0, 2).join('/');
    const inlined = new Set(snap.files.map((f) => f.path.slice(dir.length + 1)));
    check(placed.packPaths.length > 20, `the pack has ${placed.packPaths.length} files to keep out (must happen)`);
    check(!placed.packPaths.some((pp) => inlined.has(pp)), 'none of the pack files is inlined');
  } else {
    check(snap.robotPack === null, 'an upload has no pack reference');
  }

  // Lose everything, as a page reload does, and put something else on screen.
  wipe(snap.entryXmlPath.split('/').slice(0, 2).join('/'));
  env.reset();
  check(!env.active, 'the room is forgotten before restore (must happen, or the restore proves nothing)');

  await bridge.applySnapshot(snap);
  check(demo.params.scene === before.scene, `restored scene ${demo.params.scene}`);
  check(env.active?.envId === envId, `the Environment dropdown comes back as ${env.active?.envId}`);
  check(JSON.stringify(env.active?.robot) === JSON.stringify(placed.robot), `the robot source comes back: ${JSON.stringify(env.active?.robot)}`);
  check(demo.model.nbody === before.nbody, `same model (${demo.model.nbody} bodies)`);
  const after = qposCopy();
  const maxDiff = Math.max(...after.map((v, i) => Math.abs(v - before.qpos[i])));
  check(maxDiff < 1e-12, `saved state restored, including the moved ${prop.name} (max diff ${maxDiff.toExponential(1)})`);
  check(JSON.stringify(demo.camera.position.toArray()) === '[3,2,1]', 'saved camera restored');
  const info = env.info();
  check(info && info.slot.id === placed.meta.slot.id && info.props.length === placed.props.length,
    'environment_info() reads the same placement after restore');
}

await roundTrip('pack robot: franka_panda in the kitchen', 'kitchen', { kind: 'pack', id: 'franka_panda' },
  ['robospace_environment.xml', 'robospace_env.json'], ['panda.xml']);

// A switch that fails must leave the scene that is still running intact: its files,
// params.scene, the dropdown and what a save would write. The failure injected is
// the one the heap ceiling produces (apollo after another robot, measured in
// env-sweep), raised where it really happens: compiling the new composed scene, after
// its files are on disk.
const readText = (scene) => { try { return FS.readFile(`/working/${scene}`, { encoding: 'utf8' }); } catch (_) { return null; } };
const savedView = () => {
  const s = bridge.serializeSnapshot();
  return JSON.stringify({ entry: s.entryXmlPath, pack: s.robotPack, files: s.files });
};
async function withFailingCompile(fn) {
  const real = demo.reloadScene;
  const seen = [];
  demo.reloadScene = async function (override) {
    const scene = override ?? this.params.scene;
    seen.push({ scene, text: readText(scene), packFiles: (() => { try { return FS.readdir(`/working/${scene.split('/').slice(0, 2).join('/')}`).length; } catch (_) { return 0; } })() });
    throw new Error('Cannot enlarge memory, requested 2162364416 bytes, but the limit is 2147483648 bytes!');
  };
  try { await fn(); return { error: null, seen }; } catch (e) { return { error: e, seen }; } finally { demo.reloadScene = real; }
}

console.log('\na failed switch keeps the running pack scene');
{
  const live = { scene: demo.params.scene, text: readText(demo.params.scene), saved: savedView(), nbody: demo.model.nbody };
  const { error, seen } = await withFailingCompile(() => env.apply('warehouse', { kind: 'pack', id: 'franka_panda' }));
  const liveDir = live.scene.split('/').slice(0, 2).join('/');
  check(seen.length === 1 && /warehouse/.test(seen[0].text || ''), `the new scene was written and its compile attempted (must happen): ${seen[0]?.scene}`);
  check(seen[0] && !seen[0].scene.startsWith(`${liveDir}/`) && seen[0].packFiles > 3,
    'into a directory other than the live one, with the pack in it');
  check(error?.code === 'ENV_OUT_OF_MEMORY', `reported as out of memory: ${error?.code}`);
  check(demo.model.nbody === live.nbody, 'the kitchen scene is still the one simulating');
  check(demo.params.scene === live.scene, `params.scene still names it: ${demo.params.scene}`);
  check(readText(live.scene) === live.text, 'its composed file is untouched');
  check(env.active?.envId === 'kitchen', `the Environment dropdown still says ${env.active?.envId}`);
  check(savedView() === live.saved, 'a save now writes exactly what it would have before the attempt');

  // And a switch that works moves to the other directory and drops the one it replaced.
  const placed = await env.apply('warehouse', { kind: 'pack', id: 'franka_panda' });
  check(env.active?.envId === 'warehouse' && placed.sceneDir !== liveDir, `the next switch works, in ${placed.sceneDir}`);
  check(!FS.analyzePath(`/working/${liveDir}`).exists, `and ${liveDir} is gone`);
  check(bridge.serializeSnapshot().entryXmlPath.startsWith(`${placed.sceneDir}/`), 'a save follows it');
}

// The upload goes where FileUploadManager puts it, with its marker.
const FIXTURE = fileURLToPath(new URL('./fixtures/upload_arm/scene.xml', import.meta.url));
for (const d of ['/working/custom_scenes', '/working/custom_scenes/upload_arm']) {
  try { FS.mkdir(d); } catch (_) { /* exists */ }
}
FS.writeFile('/working/custom_scenes/upload_arm/scene.xml', fs.readFileSync(FIXTURE, 'utf8'));
FS.writeFile('/working/custom_scenes/upload_arm/robospace_upload.json', JSON.stringify({ schema: 1, entry: 'scene.xml', label: 'fixture arm' }));
await demo.reloadScene('custom_scenes/upload_arm/scene.xml');
env.refresh();
const described = env.describeScene();
check(described.robot?.kind === 'upload', 'a marked upload is recognised as a robot that can be placed');
await roundTrip('uploaded robot: fixture arm in the warehouse', 'warehouse', described.robot,
  ['scene.xml', 'robospace_robot.xml', 'robospace_environment.xml', 'robospace_env.json', 'robospace_upload.json'], []);

console.log('\na failed switch keeps the running upload scene');
{
  const live = { scene: demo.params.scene, text: readText(demo.params.scene), saved: savedView(), nbody: demo.model.nbody };
  const { error, seen } = await withFailingCompile(() => env.apply('kitchen', env.active.robot));
  check(seen.length === 1 && seen[0].scene === live.scene && /kitchen/.test(seen[0].text || '') && !/kitchen/.test(live.text),
    'the upload\'s composed file was overwritten with the kitchen before the compile (must happen)');
  check(error?.code === 'ENV_OUT_OF_MEMORY', `reported as out of memory: ${error?.code}`);
  check(demo.model.nbody === live.nbody && demo.params.scene === live.scene, 'the warehouse scene is still the one simulating');
  check(readText(live.scene) === live.text, 'its composed file is put back');
  check(env.active?.envId === 'warehouse', `the Environment dropdown still says ${env.active?.envId}`);
  check(savedView() === live.saved, 'a save now writes exactly what it would have before the attempt');
}

// None takes the upload back to its own file and leaves its own scene intact.
await env.clear();
check(demo.params.scene === 'custom_scenes/upload_arm/scene.xml' && !env.active, 'None returns the upload to its own scene');
check(!FS.analyzePath('/working/custom_scenes/upload_arm/robospace_environment.xml').exists, 'and removes the composed files');

// Python load_robot(): the library robot alone on a floor, in custom_scenes/<id>_dev/.
// It used to be refused a room ("already has its own world"): describeScene knew only
// the picker's Menagerie paths and uploads. The files are the ones main.js writes.
console.log('\nload_robot() then load_environment()');
{
  const src = fs.readFileSync(new URL('../examples/main.js', import.meta.url), 'utf8');
  const body = src.slice(src.indexOf('window.robospaceLoadRobot = async'), src.indexOf('window.robospaceLoadRobot = async') + 3000);
  check(/packMarkerFile\(packId\)/.test(body) && /sceneName: `\$\{packId\}_dev`/.test(body),
    'window.robospaceLoadRobot writes the pack marker beside its scene (source scan)');
  const manifest = robotPacks.getRobotManifest('franka_panda');
  const { packMarkerFile } = await import('../examples/utils/environmentUI.js');
  await sceneWriter.writeGeneratedScene(demo, {
    sceneName: 'franka_panda_dev', robotPack: 'franka_panda', packCache: cache,
    files: [{ path: 'scene.xml', content: sceneWriter.defaultRobotScene(manifest.entry, 'franka_panda dev scene') }, packMarkerFile('franka_panda')],
  });
  env.refresh();
  const bare = env.describeScene();
  check(bare.robot?.kind === 'pack' && bare.robot.id === 'franka_panda', `the bare robot is offered a room: ${JSON.stringify(bare.robot || bare.reason)}`);
  const placed = await env.apply('warehouse', bare.robot);
  check(env.active?.envId === 'warehouse' && placed.sceneDir && demo.params.scene.startsWith(placed.sceneDir), `and is placed in the warehouse (${placed.sceneDir})`);
  await env.clear();
  check(!env.active && demo.params.scene === 'franka_emika_panda/scene.xml', `None returns it to the picker's Panda: ${demo.params.scene}`);

  // The marker must not make anything else in the folder a robot, nor carry any id.
  const dir = '/working/custom_scenes/franka_panda_dev';
  FS.writeFile(`${dir}/other.xml`, '<mujoco><worldbody/></mujoco>');
  check(env.describeScene('custom_scenes/franka_panda_dev/other.xml').robot === null, 'another file beside the marker is not the robot');
  check(env.describeScene('custom_scenes/franka_panda_dev/scene.xml').robot?.id === 'franka_panda', 'the file the marker names still is (must happen)');
  FS.writeFile(`${dir}/robospace_pack.json`, JSON.stringify({ pack: '../evil', entry: 'scene.xml' }));
  check(env.describeScene('custom_scenes/franka_panda_dev/scene.xml').robot === null, 'a marker whose id is not a pack id is ignored');
}

// Agent-style scenes under custom_scenes/ are not uploads.
FS.mkdir('/working/custom_scenes/agent_scene');
FS.writeFile('/working/custom_scenes/agent_scene/scene.xml', '<mujoco><worldbody><geom type="box" size=".1 .1 .1"/></worldbody></mujoco>');
check(env.describeScene('custom_scenes/agent_scene/scene.xml').robot === null, 'an unmarked custom scene is not offered a room');

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
