// Stage scenes: the three Robot-picker entries with no floor and no light load on a
// generated stage (floor + lights) beside the model, and nothing else does. And stands:
// in a room, a fixed robot whose base starts above its own origin gets a visual-only
// plinth or clamp under it instead of hovering over the table (placement.standFor).
//
//   npm run test:stage
//
// Measured before the fix (native MuJoCo 3.14 and this build agree): franka_emika_panda/
// hand.xml, ufactory_xarm7/hand.xml and realsense_d435i/d435i.xml compile with no plane
// geom and no light, so the Robot picker showed them hanging in a void.
//
// Each case checks the stage both ways: the bare model has no plane (the positive
// control — if Menagerie ever adds one, the stage is no longer needed and this says
// so), and the staged scene has exactly one, just under the model's lowest drawn
// point. A scene that has its own floor (iit_softfoot) gets no stage.

import { loadMujocoForTests, createNodeDemo } from './envHarness.mjs';
import { createLocalMenagerieFetch } from './localMenagerieFetch.mjs';
import { createDiskPackCache } from './diskPackCache.mjs';
import { ensureRobotPack, PACK_ID_BY_MENAGERIE_PATH, ROBOT_MANIFESTS } from '../examples/utils/robotPacks.js';
import { writeStageScene } from '../examples/utils/sceneWriter.js';
import { geomBox } from '../examples/utils/robotProfile.js';
import { finishSceneLoad } from '../examples/utils/spawnState.js';
import { checkScene } from '../examples/utils/sceneHealth.js';
import { SimClock } from '../examples/utils/simClock.js';
import {
  stagePathFor, entryForStagePath, stageSceneXml, STAGE_CLEARANCE,
} from '../examples/utils/stageScene.js';
import { EnvironmentController } from '../examples/utils/environmentUI.js';
import { applyEnvironment } from '../examples/utils/environmentLoader.js';
import { readRoomXmlFromDisk } from './envHarness.mjs';
import { readNames } from '../examples/mujocoUtils.js';

if (!process.env.ROBOSPACE_STAGE_NETWORK) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));

// ── path helpers: pure ──
console.log('\npaths');
check(stagePathFor('franka_emika_panda/hand.xml') === 'franka_emika_panda/robospace_stage__hand.xml', 'stagePathFor puts the stage beside the model');
check(entryForStagePath('franka_emika_panda/robospace_stage__hand.xml') === 'franka_emika_panda/hand.xml', 'entryForStagePath maps it back');
check(entryForStagePath('franka_emika_panda/hand.xml') === null, 'a plain entry is not a stage');
check(entryForStagePath('custom_scenes/x/robospace_stage__a.xml') === null, 'a stage name inside custom_scenes/ is not a stage');
check(entryForStagePath('../robospace_stage__a.xml') === null, 'a path segment is not a maker folder');
check(stagePathFor('hand.xml') === null, 'a bare file name has no folder to put a stage in');
check(stageSceneXml('a"b.xml', 0.1).includes('file="a&quot;b.xml"'), 'the include attribute is escaped');
check(/^<mujoco[^>]*>\s*<include /.test(stageSceneXml('hand.xml', 0)), '<include> is the first element (home pose slots stay leading)');

// ── which packs are floorless, by manifest ──
const flagged = Object.entries(ROBOT_MANIFESTS).filter(([, m]) => m.entryIsScene).map(([id]) => id).sort();
console.log(`\nmanifest: entryIsScene packs = ${flagged.join(', ')}`);

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
demo.simClock = new SimClock();
demo.homePoses = new Map();
const cache = createDiskPackCache();

const planesOf = (model) => {
  let n = 0;
  for (let g = 0; g < model.ngeom; g++) if (model.geom_type[g] === 0) n++;
  return n;
};
const lowestDrawn = (model, sim) => {
  let lo = Infinity;
  const ctx = {};
  for (let g = 0; g < model.ngeom; g++) {
    if (model.geom_bodyid[g] === 0 || model.geom_group[g] >= 3) continue;
    const z = geomBox(model, sim.geom_xpos, sim.geom_xmat, g, ctx)[2];
    if (Number.isFinite(z) && z < lo) lo = z;
  }
  return lo;
};
const planeZ = (model, sim) => {
  for (let g = 0; g < model.ngeom; g++) if (model.geom_type[g] === 0) return sim.geom_xpos[g * 3 + 2];
  return null;
};

const CASES = [
  ['franka_emika_panda/hand.xml', { staged: true }],
  ['ufactory_xarm7/hand.xml', { staged: true }],
  ['realsense_d435i/d435i.xml', { staged: true }],
  // A scene with the robot inline and its own floor: no stage.
  ['iit_softfoot/scene.xml', { staged: false }],
];

for (const [xmlPath, expect] of CASES) {
  const makerDir = xmlPath.split('/')[0];
  const packId = PACK_ID_BY_MENAGERIE_PATH[xmlPath];
  console.log(`\n${xmlPath} (${packId})`);
  if (!packId) { bad('has a pinned pack'); continue; }
  check(!!ROBOT_MANIFESTS[packId]?.entryIsScene, 'the manifest marks its entry as a scene (the picker only stages these)');

  const pack = await ensureRobotPack(mujoco, packId, makerDir, { includeScene: true, cache });
  const entry = `${makerDir}/${pack.scene || pack.entry}`;
  check(entry === xmlPath, `the pack entry is the picker path (${entry})`);

  await demo.reloadScene(entry);
  const barePlanes = planesOf(demo.model);
  const bareNq = demo.model.nq;
  if (expect.staged) check(barePlanes === 0, `positive control: the bare model has no floor (${barePlanes} planes)`);
  else check(barePlanes > 0, `it has a floor of its own (${barePlanes} planes)`);

  const stage = writeStageScene(demo, entry, pack.homePose);
  if (!expect.staged) {
    check(stage === null, 'no stage is written for a model with a floor');
    continue;
  }
  check(stage === stagePathFor(entry), `a stage is written: ${stage}`);
  if (!stage) continue;

  await demo.reloadScene(stage);
  const { model, simulation: sim } = demo;
  check(planesOf(model) === 1, 'the staged scene has exactly one floor');
  check(model.nq === bareNq, `the stage adds no degrees of freedom (nq ${model.nq} = ${bareNq})`);
  check(model.nlight >= 1, `it has a light (${model.nlight})`);
  const spawn = finishSceneLoad(demo, { homePose: pack.homePose, recordHomePose: true, settle: {} });
  check(!!spawn && demo.spawnState?.model === model, 'the load finishes and records a spawn state');

  const gap = lowestDrawn(model, sim) - planeZ(model, sim);
  check(gap >= -1e-6 && gap <= STAGE_CLEARANCE + 1e-4,
    `the floor is just under the lowest drawn point (gap ${(gap * 1000).toFixed(2)} mm, limit ${(STAGE_CLEARANCE * 1000).toFixed(0)} mm)`);
  const health = checkScene(demo);
  const errors = health.issues.filter((i) => i.severity === 'error').map((i) => i.code);
  check(!errors.length, `scene health has no errors${errors.length ? ` (${errors.join(', ')})` : ''}`);

  // The Environment picker still sees the robot, not "a scene with its own world".
  const env = new EnvironmentController({ mujoco, params: { scene: stage } });
  const described = env.describeScene();
  check(described.robot?.kind === 'menagerie' && described.robot.xmlPath === entry,
    `the Environment picker reads the stage as ${entry}`);
}

// Negative control for describeScene: an arbitrary file in a maker folder is not a robot.
{
  const env = new EnvironmentController({ mujoco, params: { scene: 'franka_emika_panda/robospace_stage__nope.xml' } });
  check(env.describeScene().robot === null, 'a stage name for an entry not in the library is not a robot');
}

// ── stands in rooms ──
// Measured over the shipped profiles: these five are the fixed robots whose base starts
// above the surface. A fixed arm whose base is at its origin gets none (control).
const STANDS = [
  ['ufactory_xarm7__xarm7', 'plinth'],
  ['leap_hand', null],            // fingers hang under the palm: clamp if there is room, else none
  ['dynamixel_2r', 'clamp'],
  ['aloha', null],
  ['robotiq_2f85_v4', null],
  ['universal_robots_ur5e', 'none'],
];
for (const [id, kind] of STANDS) {
  console.log(`\nstand: ${id}`);
  let res;
  try {
    res = await applyEnvironment(demo, { envId: 'kitchen', robot: { kind: 'pack', id }, readRoomXml: readRoomXmlFromDisk, cache });
  } catch (e) { bad(`placed in the kitchen (${e.message.split('\n')[0]})`); continue; }
  const m = demo.model;
  const names = readNames(m, m.name_geomadr, m.ngeom, 'geom');
  const standGeoms = names.map((n, g) => [n, g]).filter(([n]) => /^rs_env_stand/.test(n || ''));
  const got = res.chosen.stand?.kind || 'none';
  if (kind === 'none') { check(!standGeoms.length && got === 'none', 'no stand for a base that rests on the surface (control)'); continue; }
  if (kind) check(got === kind, `gets a ${kind} (got ${got})`);
  else console.log(`  info  ${got}`);
  if (got === 'none') continue;
  check(standGeoms.length === res.chosen.stand.geoms.length, `the compiled scene has its ${standGeoms.length} stand geom(s)`);
  check(standGeoms.every(([, g]) => m.geom_contype[g] === 0 && m.geom_conaffinity[g] === 0), 'every stand geom is visual only');
  // The stand reaches from the surface to the base's underside, in the robot frame.
  const top = Math.max(...res.chosen.stand.geoms.map((g) => g.pos[2] + (g.type === 'box' ? g.size[2] : g.size[1])));
  check(top >= res.profile.rootZMin - 1e-9, `it reaches the base (${(top * 1000).toFixed(0)} mm, base underside ${(res.profile.rootZMin * 1000).toFixed(0)} mm)`);
}

console.log(failures ? `\n${failures} failure(s)` : '\nall stage checks passed');
process.exit(failures ? 1 : 0);
