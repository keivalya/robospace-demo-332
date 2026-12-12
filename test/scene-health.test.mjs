// sceneHealth.checkScene: each invariant has a healthy case that must pass and a
// broken case that must be reported, so a check that silently measures nothing fails.
//
//   npm run test:health
//
// Synthetic scenes only (no network): a box "robot" on a free joint over a floor.

import { loadMujocoForTests, createNodeDemo } from './envHarness.mjs';
import { finishSceneLoad } from '../examples/utils/spawnState.js';
import { checkScene, formatHealth, buildDiagnostics, heapIssues } from '../examples/utils/sceneHealth.js';
import { SimClock } from '../examples/utils/simClock.js';

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const codes = (r) => r.issues.map((i) => i.code);
const has = (r, code) => codes(r).includes(code);

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
demo.simClock = new SimClock();
demo.params.paused = false;
demo.pausedBy = null;
demo._renderFaults = 0;

const robot = (z, { floor = true, extra = '' } = {}) => `<mujoco>
  <worldbody>
    ${floor ? '<geom name="floor" type="plane" size="0 0 0.05"/>' : ''}
    <body name="bot" pos="0 0 ${z}">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.05" mass="1"/>
    </body>
    ${extra}
  </worldbody>
</mujoco>`;
mujoco.FS.mkdir('/working/health');
async function load(name, xml) {
  mujoco.FS.writeFile(`/working/health/${name}.xml`, xml);
  await demo.reloadScene(`health/${name}.xml`);
  demo.playback = null;
  demo.params.paused = false;
  demo.pausedBy = null;
  demo._renderFaults = 0;
  demo.simClock.reset(0);
}

console.log('a healthy scene');
await load('ok', robot(0.05));
finishSceneLoad(demo, {});
let r = checkScene(demo);
check(r.ok, `ok (issues: ${codes(r).join(', ') || 'none'})`);
check(r.metrics.base === 'floating' && Math.abs(r.metrics.gap) < 0.004, `measures the box resting on the floor (gap ${(r.metrics.gap * 1000).toFixed(2)} mm)`);
check(r.metrics.spawnRecorded === true, 'sees the spawn record');
check(formatHealth(r)[0] === 'Scene health: OK', 'formats as OK');

console.log('\nI1 playback');
demo.playback = { frames: [new Float64Array(demo.model.nq)], index: 0 };
r = checkScene(demo);
check(!has(r, 'playback_mismatch'), 'a recording of the right length is fine');
demo.playback = { frames: [new Float64Array(demo.model.nq + 3)], index: 0 };
r = checkScene(demo);
check(has(r, 'playback_mismatch') && !r.ok, 'a recording for another model is an error');
demo.playback = null;

console.log('\nI2 pause');
demo.params.paused = true; demo.pausedBy = 'user';
r = checkScene(demo);
check(has(r, 'paused') && r.ok, 'a pause the user chose is information, not a fault');
demo.pausedBy = 'fault';
r = checkScene(demo);
check(has(r, 'paused_after_fault') && !r.ok, 'a pause after a fault is an error');
demo.params.paused = false; demo.pausedBy = null;

console.log('\nI3 spawn');
const spawn = demo.spawnState;
demo.spawnState = null;
r = checkScene(demo);
check(has(r, 'no_spawn'), 'no spawn record is reported');
demo.spawnState = { ...spawn, model: {} };
r = checkScene(demo);
check(has(r, 'no_spawn'), 'a spawn recorded for another model does not count');
demo.spawnState = spawn;
r = checkScene(demo);
check(!has(r, 'no_spawn'), 'the live record counts');
check(!has(r, 'not_at_spawn') && r.metrics.spawnDeviation === 0, 'at time zero the state is the spawn (control)');
demo.simulation.qpos[0] += 0.01; demo.simulation.forward();
r = checkScene(demo);
check(has(r, 'not_at_spawn'), 'at time zero, a state that is not the spawn is reported');
demo.simClock.advance(10, 0.002);
r = checkScene(demo);
check(!has(r, 'not_at_spawn'), 'once time has run, the state is free to differ');
demo.simClock.reset(0);
demo.simulation.qpos[0] -= 0.01; demo.simulation.forward();

console.log('\nI4 support');
const sim = demo.simulation;
sim.qpos[2] += 0.3; sim.forward();
demo.params.paused = true; demo.pausedBy = 'user';
r = checkScene(demo);
check(has(r, 'hovering_not_stepping'), 'hovering while paused is explained');
demo.params.paused = false; demo.pausedBy = null;
demo.simClock.advance(1500, 0.002);          // 3 s of running simulation, still up there
r = checkScene(demo);
check(has(r, 'hovering') && !r.ok, 'hovering after 2 s of running simulation is an error');
demo.simClock.reset(0);
r = checkScene(demo);
check(has(r, 'hovering_now') && r.ok, 'hovering in the first moments is only information');
sim.qpos[2] -= 0.38; sim.forward();          // 3 cm into the floor... and then some
r = checkScene(demo);
check(has(r, 'inside_support') && !r.ok, 'a robot inside the floor is an error');
sim.qpos[2] += 0.08; sim.forward();

await load('floorless', robot(0.5, { floor: false }));
finishSceneLoad(demo, { settle: 0 });
r = checkScene(demo);
check(has(r, 'no_support') && !r.ok, 'a floating robot with no floor under it is an error');

// A drone at its hover keyframe: the thrust in its ctrl holds it up through a real
// settle, which is what makes the hover its design rather than a bug.
const drone = (thrust) => `<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05"/>
    <body name="bot" pos="0 0 0.35">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.05" mass="1"/>
      <site name="thrust"/>
    </body>
  </worldbody>
  <actuator><motor site="thrust" gear="0 0 1 0 0 0" ctrlrange="0 20" ctrllimited="true"/></actuator>
</mujoco>`;
await load('drone', drone());
finishSceneLoad(demo, { homePose: { qpos: [0, 0, 0.35, 1, 0, 0, 0], ctrl: [9.81] }, settle: {} });
r = checkScene(demo);
check(has(r, 'hovering_by_design') && r.ok && demo.spawnState.settled.steps > 0,
  `a posed hover that stays up through a real settle (thrust) is by design (gap ${(r.metrics.gap * 1000).toFixed(0)} mm)`);
// Control: the same pose with no thrust is not excused. It lands while settling, and
// landing by the gap it started with is not falling over.
await load('drone_off', drone());
finishSceneLoad(demo, { homePose: { qpos: [0, 0, 0.35, 1, 0, 0, 0], ctrl: [0] }, settle: {} });
r = checkScene(demo);
check(!has(r, 'hovering_by_design') && Math.abs(demo.spawnState.gap) < 0.004 && !demo.spawnState.settled.unstable,
  `control: posed in the air with nothing holding it, it lands while settling and is stable (spawn gap ${(demo.spawnState.gap * 1000).toFixed(1)} mm)`);
// The same, judged only on its pose (no settle): no evidence it is held up, so the
// hover is reported, not excused.
await load('drone_unsettled', drone());
finishSceneLoad(demo, { homePose: { qpos: [0, 0, 0.35, 1, 0, 0, 0], ctrl: [9.81] }, settle: 0 });
r = checkScene(demo);
check(!has(r, 'hovering_by_design') && has(r, 'hovering_now'), 'a posed hover that was never settled is not excused');

console.log('\nI4 fixed base');
const arm = (z, extra = '') => `<mujoco>
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05"/>
    <body name="arm" pos="0 0 ${z}">
      <geom type="box" size="0.05 0.05 0.05"/>
      <body pos="0 0 0.1"><joint type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02"/></body>
    </body>
    ${extra}
  </worldbody>
</mujoco>`;
await load('arm_ok', arm(0.05));
finishSceneLoad(demo, { settle: 0 });
r = checkScene(demo);
check(r.metrics.base === 'fixed' && Math.abs(r.metrics.gap) < 1e-6 && !has(r, 'base_unsupported'), 'a fixed base on the floor is fine (control)');
await load('arm_up', arm(0.15));
finishSceneLoad(demo, { settle: 0 });
r = checkScene(demo);
check(has(r, 'base_unsupported') && Math.abs(r.metrics.gap - 0.1) < 1e-6, 'a fixed base 100 mm up with nothing under it is reported');
await load('arm_plinth', arm(0.15, '<geom type="cylinder" pos="0 0 0.025" size="0.05 0.025" contype="0" conaffinity="0"/><geom type="box" pos="0 0 0.075" size="0.05 0.05 0.025" contype="0" conaffinity="0"/>'));
finishSceneLoad(demo, { settle: 0 });
r = checkScene(demo);
check(r.metrics.mounted === true && !has(r, 'base_unsupported'), 'the same base on a riser and a plinth, stacked, is mounted');
await load('arm_short', arm(0.15, '<geom type="cylinder" pos="0 0 0.025" size="0.05 0.025" contype="0" conaffinity="0"/>'));
finishSceneLoad(demo, { settle: 0 });
r = checkScene(demo);
check(has(r, 'base_unsupported'), 'a riser that stops short of the base does not count');

console.log('\nI5 cannot stand');
await load('ok2', robot(0.05));
finishSceneLoad(demo, {});
r = checkScene(demo);
check(!has(r, 'cannot_stand'), 'a robot that settles is not flagged');
demo.spawnState.settled = { ...demo.spawnState.settled, unstable: true };
r = checkScene(demo);
check(has(r, 'cannot_stand') && r.ok, 'an unstable spawn is explained, not failed');

console.log('\nI6 finite and rendering');
demo.simulation.qpos[0] = NaN;
r = checkScene(demo);
check(has(r, 'non_finite') && !r.ok, 'NaN state is an error');
demo.simulation.qpos[0] = 0; demo.simulation.forward();
demo._renderFaults = 3;
r = checkScene(demo);
check(has(r, 'render_faults') && !r.ok, 'three render faults are an error');
demo._renderFaults = 0;
r = checkScene(demo);
check(!has(r, 'render_faults') && !has(r, 'non_finite'), 'and neither fires on a clean scene');

console.log('\nI7 heap');
r = checkScene(demo);
check(typeof r.metrics.heapMB === 'number' && r.metrics.heapMB > 0, `reads the heap (${r.metrics.heapMB} MB)`);
check(!has(r, 'heap_high') && heapIssues(100 * 1048576).length === 0, 'a small heap is not reported (control)');
check(heapIssues(1800 * 1048576)[0]?.code === 'heap_high', 'a heap past 1700 MB is reported');

console.log('\nnever throws');
r = checkScene({});
check(has(r, 'no_scene') && !r.ok, 'no model: an error, not an exception');
r = checkScene({ model: { get nq() { throw new Error('boom'); } }, simulation: {}, params: {} });
check(has(r, 'check_failed'), 'a model that throws is reported as a failed check');

console.log('\nfixed base');
await load('fixed', `<mujoco><worldbody><geom name="floor" type="plane" size="0 0 0.05"/>
  <body name="arm" pos="0 0 0.1"><joint type="hinge"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.03"/></body></worldbody></mujoco>`);
finishSceneLoad(demo, {});
r = checkScene(demo);
check(r.metrics.base === 'fixed' && r.ok, 'a fixed robot is not measured for support');

console.log('\ndiagnostics');
demo.loadHistory = [{ scene: 'health/fixed.xml', route: 'test', ok: true }];
const diag = buildDiagnostics(demo);
check(diag.health && diag.loads.length === 1 && diag.scene === 'health/fixed.xml', 'bundles health, recent loads and the scene');
check(JSON.stringify(diag).length < 20000, 'and stays small enough to paste');

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
