// Spawn state: every load ends posed, on its support and settled, and Reset returns
// there rather than to qpos0. Real Menagerie robots, loaded the way the Robot picker
// loads them (the pack's own scene.xml, keyframe stripped, home pose applied after).
//
//   npm run test:spawn                 (all robots; packs from the local Menagerie checkout)
//   npm run test:spawn -- pal_tiago    (filter by Menagerie folder)
//
// What it guards, with the measurement that motivated it:
//   - Reset used to be mj_resetData, i.e. qpos0. For a registry robot that is wherever
//     the file is written: pal_tiago's lowest collision point 0.956 m above the floor.
//     The positive control below reproduces that, so the "after" checks cannot pass
//     by measuring nothing.
//   - Robots without any keyframe (pal_tiago_dual: 0.99 m) are put down on the floor.
//   - A pose that hovers on purpose (skydio_x2's hover keyframe carries its thrust) is
//     kept; only one that starts inside the floor is lifted.
//   - Settling a robot that cannot stand without a controller (unitree_h1) used to draw
//     it collapsed; it is now shown standing and flagged unstable.

import { loadMujocoForTests, createNodeDemo } from './envHarness.mjs';
import { createLocalMenagerieFetch } from './localMenagerieFetch.mjs';
import { createDiskPackCache } from './diskPackCache.mjs';
import { ensureRobotPack, PACK_ID_BY_MENAGERIE_PATH, chooseHomePose, includedFiles } from '../examples/utils/robotPacks.js';
import {
  finishSceneLoad, restoreSpawnState, measureSupport, floatingRoot, snapToSupport,
} from '../examples/utils/spawnState.js';
import { SimClock } from '../examples/utils/simClock.js';

if (!process.env.ROBOSPACE_SPAWN_NETWORK) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });

// [Menagerie scene, expectation]
const CASES = [
  ['pal_tiago/scene_position.xml', { floating: true, qpos0GapAbove: 0.5 }],
  ['pal_tiago_dual/scene_position.xml', { floating: true, noKeyframe: true }],
  ['boston_dynamics_spot/scene.xml', { floating: true }],
  ['unitree_go2/scene.xml', { floating: true }],
  // Its home keyframe lives in Menagerie's scene.xml, not the robot file; the pack
  // used to drop it, spawning the robot 95 mm inside the floor.
  ['google_barkour_vb/scene.xml', { floating: true, sceneHome: true }],
  ['robotis_op3/scene.xml', { floating: true, noKeyframe: true }],
  ['unitree_h1/scene.xml', { floating: true, mayFall: true }],
  ['skydio_x2/scene.xml', { floating: true, hovers: true }],
  ['universal_robots_ur5e/scene.xml', { floating: false }],
  // Its keyframe lives in keyframe_ctrl.xml, included from aloha.xml. The pack read only
  // the entry's keyframe, so aloha spawned at qpos0 with every target 0 and never rested.
  ['aloha/scene.xml', { floating: false, includedHome: 'neutral_pose', rests: true }],
];
// A resting robot sinks into soft contact, by however much its own model says:
// natively, Spot's feet rest 14.6 mm into the floor and barkour_vb's 4 mm (MuJoCo
// 3.14, 3 s from the home keyframe). So the floor of the band is generous and the
// ceiling is tight: hovering is the failure this guards against.
const HOVER_LIMIT = 0.004;    // m above the support
const SINK_LIMIT = -0.025;    // m into it

const only = process.argv.slice(2);
const cases = CASES.filter(([p]) => !only.length || only.some((o) => p.startsWith(o)));

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const mm = (v) => (v === null || v === undefined ? 'n/a' : `${(v * 1000).toFixed(1)} mm`);

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
demo.simClock = new SimClock();
demo.homePoses = new Map();
const cache = createDiskPackCache();

let controlSeen = false;
let fallSeen = false;

for (const [xmlPath, expect] of cases) {
  const makerDir = xmlPath.split('/')[0];
  const packId = PACK_ID_BY_MENAGERIE_PATH[xmlPath];
  console.log(`\n${xmlPath} (${packId})`);
  if (!packId) { bad('has a pinned pack'); continue; }

  const pack = await ensureRobotPack(mujoco, packId, makerDir, { includeScene: true, cache });
  const entry = `${makerDir}/${pack.scene || pack.entry}`;
  await demo.reloadScene(entry);
  const { model, simulation: sim } = demo;

  // ── before: qpos0, as the old Reset left it ──
  const atQpos0 = measureSupport(model, sim);
  check(!!floatingRoot(model) === expect.floating, `floating base detected: ${!!floatingRoot(model)}`);
  if (expect.noKeyframe) check(!pack.homePose, 'has no home pose of its own');
  if (expect.sceneHome) check(!!pack.homePose && pack.homePose.qpos.length === model.nq,
    `the pack returns the home pose kept in Menagerie's scene wrapper (${pack.homePose?.qpos?.length} of nq=${model.nq})`);
  if (expect.includedHome) check(pack.homePose?.name === expect.includedHome && pack.homePose.qpos.length === model.nq,
    `the home pose kept in an included file is found ("${pack.homePose?.name}", ${pack.homePose?.qpos?.length} of nq=${model.nq})`);
  if (expect.qpos0GapAbove) {
    const above = atQpos0 && atQpos0.gap > expect.qpos0GapAbove;
    check(above, `positive control: at qpos0 the robot hovers ${mm(atQpos0?.gap)} (old Reset)`);
    if (above) controlSeen = true;
  }

  // ── the load is finished the way reloadScene finishes it ──
  demo.params.scene = entry;
  const spawn = finishSceneLoad(demo, { homePose: pack.homePose || null, recordHomePose: true });
  check(!!spawn && spawn.model === demo.model, 'a spawn state is recorded for the live model');
  check(demo.homePoses.has(entry), 'the home pose is remembered for this scene path');
  const after = measureSupport(model, sim);

  if (!expect.floating) {
    check(after === null, 'a fixed robot has no support to snap to');
  } else if (expect.hovers) {
    check(spawn.snapped === null, 'a hovering keyframe is not pulled down');
    check(after.gap > 0.1, `and the robot still hovers where its keyframe put it (${mm(after.gap)})`);
  } else {
    check(after && after.support !== null, `found what it stands on (support at ${mm(after?.support)})`);
    const resting = after.gap <= HOVER_LIMIT && after.gap >= SINK_LIMIT;
    check(resting, `spawns on its support: gap ${mm(after.gap)}${spawn.snapped ? ` (snapped ${mm(spawn.snapped.moved)})` : ''}${spawn.settled.unstable ? ', unstable' : ''}`);
    if (expect.noKeyframe) check(!!spawn.snapped, 'a robot with no pose at all was put down on its floor');
  }
  if (expect.mayFall) {
    // Unconditional: had the settle been kept, the robot would be lying on the floor
    // here, still "on its support", so only its height shows the fall was undone.
    check(after.rootZ - after.lowest > 0.5, `upright at spawn (base ${mm(after.rootZ - after.lowest)} above its feet)${spawn.settled.unstable
      ? `; settling dropped it ${mm(spawn.settled.drop)} and tilted it ${(spawn.settled.tilt * 180 / Math.PI).toFixed(0)}°, so it is shown standing and flagged unstable` : ''}`);
    if (spawn.settled.unstable) fallSeen = true;
  }

  if (expect.rests) check(spawn.settled.atRest, `at rest after settling (${spawn.settled.seconds} s)`);

  // ── Reset returns to the spawn ──
  const want = Float64Array.from(sim.qpos);
  const root = floatingRoot(model);
  for (let i = 0; i < 300; i++) sim.step();
  if (root) { sim.qpos[root.qadr + 2] += 0.3; sim.forward(); }
  sim.qvel.fill(0.5);
  demo.simClock.advance(300, 0.002);
  const restored = restoreSpawnState(demo);
  check(restored, 'restoreSpawnState accepts the live model');
  let worst = 0;
  for (let i = 0; i < want.length; i++) worst = Math.max(worst, Math.abs(sim.qpos[i] - want[i]));
  check(worst < 1e-12, `Reset returns qpos exactly to the spawn (max error ${worst.toExponential(1)})`);
  let worstV = 0;
  for (let i = 0; i < sim.qvel.length; i++) worstV = Math.max(worstV, Math.abs(sim.qvel[i] - spawn.state.qvel[i]));
  check(worstV < 1e-12, `and qvel to the spawn velocity (max error ${worstV.toExponential(1)}, after setting every qvel to 0.5)`);
  check(demo.simClock.time === 0, 'and the clock to zero');

  // ── the old Reset, for contrast ──
  sim.resetData();
  sim.forward();
  const oldReset = measureSupport(model, sim);
  if (expect.floating && !expect.hovers && oldReset && after && Math.abs(oldReset.gap - after.gap) > 0.01) {
    ok(`(the old Reset would have left it ${mm(oldReset.gap)} off its support)`);
  }

  // A spawn recorded for one model must not be applied to the next one.
  const stale = demo.spawnState;
  demo.spawnState = { ...stale, model: {} };
  check(restoreSpawnState(demo) === false, 'a spawn recorded for another model is refused');
  demo.spawnState = stale;

  // The rest check's control: the same robot without its pose (what the pack used to
  // return) must still be moving when settling gives up, or "at rest" above proves nothing.
  if (expect.rests) {
    await demo.reloadScene(entry);
    const bare = finishSceneLoad(demo, { homePose: null, recordHomePose: false });
    check(!bare.settled.atRest, `control: from qpos0, without its pose, it is still moving after ${bare.settled.seconds} s`);
  }
}

// chooseHomePose on its own: which file's keyframe is the pack's home pose.
console.log('\nchooseHomePose, synthetic');
{
  const A = { name: 'a' }, B = { name: 'b' }, C = { name: 'c' };
  const inc = (o) => new Map(Object.entries(o));
  check(includedFiles('robot.xml', '<mujoco><include file="keys.xml"/><!-- <include file="gone.xml"/> --></mujoco>').join() === 'keys.xml',
    'includedFiles reads an include and skips a commented-out one');
  check(includedFiles('sub/dir/robot.xml', '<include file="../shared/a.xml"/><include file="./b.xml"/>').join() === 'sub/shared/a.xml,sub/dir/b.xml',
    'includedFiles resolves against the including file\'s directory');
  check(chooseHomePose('robot.xml', new Map([['robot.xml', A], ['keys.xml', B]]), inc({ 'robot.xml': ['keys.xml'] })) === A,
    "the entry's own keyframe wins");
  check(chooseHomePose('robot.xml', new Map([['keys.xml', B]]), inc({ 'robot.xml': ['keys.xml'] })) === B,
    'a keyframe in an included file is found (aloha)');
  check(chooseHomePose('robot.xml', new Map([['deep.xml', C], ['second.xml', B]]),
    inc({ 'robot.xml': ['first.xml', 'second.xml'], 'first.xml': ['deep.xml'] })) === C,
    'depth-first in document order: the keyframe MuJoCo would number 0');
  check(chooseHomePose('robot.xml', new Map([['keyframe_no_act.xml', B]]), inc({ 'robot.xml': ['actuators.xml'] })) === null,
    'a keyframe in a file the entry never includes is ignored');
  check(chooseHomePose('a.xml', new Map(), inc({ 'a.xml': ['b.xml'], 'b.xml': ['a.xml'] })) === null,
    'an include cycle ends');
  check(chooseHomePose('robot.xml', new Map([['keys.xml', B]]), inc({ 'robot.xml': ['keys.xml'] }), C) === B
    && chooseHomePose('robot.xml', new Map(), inc({}), C) === C,
    "the scene wrapper's pose is used only when no robot file carries one (barkour_vb)");
}

// snapToSupport on its own: a synthetic box robot dropped 0.25 m above a floor.
console.log('\nsnapToSupport, synthetic');
{
  mujoco.FS.mkdir('/working/spawn_test');
  const xml = (z, extra = '') => `<mujoco>
  <worldbody>
    <body name="bot" pos="0 0 ${z}">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.05" mass="1"/>
    </body>
    <geom name="floor" type="plane" size="0 0 0.05"/>
    ${extra}
  </worldbody>
</mujoco>`;
  mujoco.FS.writeFile('/working/spawn_test/hover.xml', xml(0.30));
  await demo.reloadScene('spawn_test/hover.xml');
  const m0 = measureSupport(demo.model, demo.simulation);
  check(Math.abs(m0.gap - 0.25) < 1e-9, `measures a 0.25 m gap exactly (got ${m0.gap})`);
  const s1 = snapToSupport(demo.model, demo.simulation, { onlyIfPenetrating: true });
  check(s1 === null, 'a posed robot that hovers is left alone');
  const s2 = snapToSupport(demo.model, demo.simulation, { onlyIfPenetrating: false });
  check(s2 && Math.abs(s2.after) < 1e-9, 'an unposed one is put down on the floor');

  mujoco.FS.writeFile('/working/spawn_test/buried.xml', xml(0.02));
  await demo.reloadScene('spawn_test/buried.xml');
  const s3 = snapToSupport(demo.model, demo.simulation, { onlyIfPenetrating: true });
  check(s3 && Math.abs(s3.moved - 0.03) < 1e-9, `a posed robot 30 mm inside the floor is lifted (${mm(s3?.moved)})`);

  // A table under the robot is its support; a shelf above it is not.
  mujoco.FS.writeFile('/working/spawn_test/table.xml',
    xml(1.0, '<geom name="table" type="box" pos="0 0 0.375" size="0.5 0.5 0.375"/><geom name="shelf" type="box" pos="0 0 1.6" size="0.5 0.5 0.02"/>'));
  await demo.reloadScene('spawn_test/table.xml');
  const m4 = measureSupport(demo.model, demo.simulation);
  check(Math.abs(m4.support - 0.75) < 1e-9, `the table top under the robot is its support, not the shelf above (${m4.support})`);

  // Rooms are turned around the robot. A long counter yawed 45 degrees beside it has a
  // world bounding box that covers the robot; the counter itself does not. Measured on
  // agility_cassie in the kitchen: the counter top became its "support", 860 mm up.
  // Positive control alongside: the same counter yawed 45 degrees but right under the
  // robot is its support.
  // Centred at (0.75, -0.75) with its long axis along y = x - 1.5: its bounding box
  // spans x -0.52..2.02, y -2.02..0.52, so it covers the origin; the box itself passes
  // 1.06 m from it.
  const counter = (x) => `<geom name="counter" type="box" pos="${x} ${-x} 0.43" size="1.5 0.3 0.43" euler="0 0 45"/>`;
  mujoco.FS.writeFile('/working/spawn_test/beside.xml', xml(1.2, counter(0.75)));
  await demo.reloadScene('spawn_test/beside.xml');
  const m5 = measureSupport(demo.model, demo.simulation);
  check(Math.abs(m5.support) < 1e-9, `a yawed counter beside the robot is not its support, the floor is (${m5.support})`);
  mujoco.FS.writeFile('/working/spawn_test/under.xml', xml(1.2, counter(0)));
  await demo.reloadScene('spawn_test/under.xml');
  const m6 = measureSupport(demo.model, demo.simulation);
  check(Math.abs(m6.support - 0.86) < 1e-9, `the same counter under the robot is its support (${m6.support})`);
  // Round shapes too: a ball beside the robot, inside its bounding-box corner, is not
  // under it; a cylinder stool under it is, at its exact top.
  mujoco.FS.writeFile('/working/spawn_test/round.xml',
    xml(1.2, '<geom name="ball" type="sphere" pos="0.38 0.38 0.3" size="0.5"/>'));
  await demo.reloadScene('spawn_test/round.xml');
  check(Math.abs(measureSupport(demo.model, demo.simulation).support) < 1e-9, 'a ball whose bounding box covers the robot, but not the ball itself, is not its support');
  mujoco.FS.writeFile('/working/spawn_test/stool.xml',
    xml(1.2, '<geom name="stool" type="cylinder" pos="0.1 0 0.3" size="0.2 0.3"/>'));
  await demo.reloadScene('spawn_test/stool.xml');
  check(Math.abs(measureSupport(demo.model, demo.simulation).support - 0.6) < 1e-9, 'a cylinder stool under the robot is its support, at its exact top');
  mujoco.FS.writeFile('/working/spawn_test/capsule.xml',
    xml(1.2, '<geom name="log" type="capsule" fromto="-1 0 0.2 1 0 0.2" size="0.2"/>'));
  await demo.reloadScene('spawn_test/capsule.xml');
  check(Math.abs(measureSupport(demo.model, demo.simulation).support - 0.4) < 1e-9, 'a lying capsule under the robot is its support, at its exact top');
}

// The fall guard's own positive control: a robot that cannot stand (H1, torque
// actuators, no controller) must actually have been caught falling, or the upright
// check above passed only because nothing ever fell.
if (cases.some(([, e]) => e.mayFall)) check(fallSeen, 'positive control: a robot that cannot stand was caught falling while settling');

console.log(`\n${controlSeen ? '' : 'WARNING: the positive control never ran (filtered out?)\n'}${failures} failure(s)`);
process.exit(failures ? 1 : 0);
