// Physics settings, the render loop's timing rules and the real-time meter.
//
//   npm run test:physics-options
//
// Parts:
//   1. stepFrame, the render loop's stepping: it keeps stepping on a slow device, and
//      keeps the page drawing when a step is expensive. The controls are the rule it
//      replaced, which must freeze in the same harness, and the same loop with no wall
//      budget, which must fall to a few frames a second.
//   2. advanceReplay: a recorded motion replays in simulated time at 30, 60, 120 Hz
//      and at 9 fps, survives a pause and an append, and follows its frame times.
//   3. RealTimeMeter, including stalls.
//   4. physics_options / set_physics against the real WASM model, including the
//      energy-drift lesson (Euler against RK4), with the numbers measured 2026-12-11.
//   5. runMotion (run, move_joints) on the real model: appending to a replay, and
//      refusing a motion longer than one call may step.
//   6. friction on an incline.

import fs from 'node:fs';
import { loadMujocoForTests, createNodeDemo } from './envHarness.mjs';
import {
  catchUpFrom, stepFrame, advanceReplay, holdReplay, RealTimeMeter, readoutText,
  MAX_FRAME_DEBT_MS, MAX_REPLAY_GAP_MS, FRAME_STEP_BUDGET_MS, STALL_MS, SLOW_FACTOR,
} from '../examples/utils/realTime.js';
import { readPhysicsOptions, writePhysicsOptions, PHYSICS_ENUMS } from '../examples/utils/physicsOptions.js';
import {
  runMotion, MAX_MOTION_STEPS, syncPlayback, endPlayback, trueState,
  nextReplayPose, withReplayPose, heldReplayFrame,
} from '../examples/utils/motionRunner.js';

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const throwsWith = (fn, re, m) => {
  try { fn(); bad(`${m} (did not throw)`); } catch (e) { check(re.test(e.message), `${m}: "${e.message.slice(0, 90)}"`); }
};

// ─── 1. the step loop ───────────────────────────────────────────────────────────
console.log('step loop');

// Frames of the render loop on a modelled device. Each frame starts at the rAF time t,
// steps through `stepper` with a wall clock that a step advances by stepCostMs, then
// draws for renderMs; the next frame comes at the later of t + frameMs and that end.
// Returns simulated seconds per wall second and frames per second.
function device(stepper, frameMs, { seconds = 5, dtMs = 2, firstMs = 500, stepCostMs = 0, renderMs = 0 } = {}) {
  let mujocoTime = 0;            // the constructor's value: a resync is pending
  let sim = 0;
  let t = firstMs;
  let frames = 0;
  let simAtStart = null;
  let lastT = t;
  const end = firstMs + seconds * 1000;
  while (t <= end) {
    let clock = t;
    const r = stepper(mujocoTime, t, dtMs, () => { sim += dtMs / 1000; clock += stepCostMs; }, () => clock);
    mujocoTime = r.mujocoTime;
    if (simAtStart === null) simAtStart = sim;     // the first frame only resyncs
    frames++;
    lastT = t;
    t = Math.max(t + frameMs, clock + renderMs);
  }
  // From the first frame's timestamp to the last's: the steps of frames 2..n cover it.
  const wall = (lastT - firstMs) / 1000;
  return { rate: (sim - simAtStart) / wall, fps: (frames - 1) / wall };
}
const real = (m, t, dt, step, now) => stepFrame(m, t, dt, step, { now });
const noBudget = (m, t, dt, step, now) => stepFrame(m, t, dt, step, { now, budgetMs: Infinity });
// What main.js did until 2026-12-11: drop the whole debt on a 35 ms gap.
const oldRule = (m, t, dt, step) => {
  let mt = t - m > 35.0 ? t : m;
  let n = 0;
  while (mt < t && n++ < 1000) { step(); mt += dt; }
  return { mujocoTime: mt };
};

const control9 = device(oldRule, 110).rate;
check(control9 < 0.01, `control: the old 35 ms rule freezes at 9 fps (${control9.toFixed(3)}x), as measured in the browser`);
const control60 = device(oldRule, 1000 / 60).rate;
check(control60 > 0.98, `control: the old rule kept real time at 60 fps (${control60.toFixed(3)}x)`);

for (const [fps, want] of [[120, 1], [60, 1], [30, 1], [9, 100 / 110], [4, 100 / 250]]) {
  const { rate } = device(real, 1000 / fps);
  check(Math.abs(rate - want) < 0.02, `${fps} fps: stepFrame steps ${rate.toFixed(3)}x real time (expected ${want.toFixed(3)})`);
}

// A device that cannot step in real time: 1.2 ms of wall per ms simulated. Capping only
// the simulated debt spends 120 ms stepping every frame; the wall budget keeps the page
// drawing, for a little less simulated time (it can never beat 1 / 1.2 = 0.83x).
{
  const heavy = { stepCostMs: 2.4, renderMs: 3 };
  const capped = device(real, 1000 / 60, heavy);
  const uncapped = device(noBudget, 1000 / 60, heavy);
  check(uncapped.fps < 10, `control: with no wall budget the page drops to ${uncapped.fps.toFixed(1)} fps (${uncapped.rate.toFixed(2)}x)`);
  check(capped.fps > 25 && capped.rate > 0.7, `with the ${FRAME_STEP_BUDGET_MS} ms budget it draws ${capped.fps.toFixed(1)} fps and steps ${capped.rate.toFixed(2)}x real time`);
  // A device that just keeps up (0.9 ms per ms) is not slowed by the budget.
  const near = device(real, 1000 / 60, { stepCostMs: 1.8, renderMs: 3 });
  check(near.rate > 0.97, `a 0.9x-cost step still keeps real time under the budget (${near.rate.toFixed(3)}x, ${near.fps.toFixed(1)} fps)`);
  // set_physics can make one step cost 75 ms. One step a frame, never a frozen page.
  const awful = device(real, 1000 / 60, { stepCostMs: 75, renderMs: 3, seconds: 3 });
  const awfulCtl = device(noBudget, 1000 / 60, { stepCostMs: 75, renderMs: 3, seconds: 10 });
  check(awful.fps > 10 && awful.rate > 0, `a 75 ms step: ${awful.fps.toFixed(1)} fps at ${awful.rate.toFixed(3)}x, still stepping`);
  check(awfulCtl.fps < 1, `control: without the budget each frame takes seconds (${awfulCtl.fps.toFixed(2)} fps)`);
}
{
  // At least one step a frame, however slow the clock says the step was.
  let n = 0;
  let c = 0;
  const r = stepFrame(1000, 1010, 2, () => { n++; c += 1e6; }, { now: () => c });
  check(n === 1 && r.steps === 1 && r.mujocoTime === 1002, 'a frame always takes at least one step');
  let n2 = 0;
  stepFrame(1000, 1010, 2, () => { n2++; }, { now: () => 0 });
  check(n2 === 5, 'control: with a free step it takes all five 2 ms steps to reach the frame');
}
check(catchUpFrom(0, 5000) === 5000, 'mujoco_time 0 resyncs to now: no catch-up burst after a load or a replay');
check(catchUpFrom(4990, 5000) === 4990, 'a small debt is kept');
check(catchUpFrom(1000, 5000) === 5000 - MAX_FRAME_DEBT_MS, `a long gap (a hidden tab) catches up only ${MAX_FRAME_DEBT_MS} ms`);
check(catchUpFrom(5001.5, 5000) === 5001.5, 'an overshoot of less than a step waits for the clock');

// The render loop must actually use these. Source scans, as test:clock does for steps:
// _renderFrame needs a WebGL renderer, which Node does not have.
const mainSrc = fs.readFileSync(new URL('../examples/main.js', import.meta.url), 'utf8');
const branch = (from, len = 900) => { const k = mainSrc.indexOf(from); return k < 0 ? '' : mainSrc.slice(k, k + len); };
check(/stepFrame\(this\.mujoco_time, timeMS, timestep \* 1000\.0, stepOnce\)/.test(mainSrc), 'main.js _renderFrame steps through stepFrame');
check(!/while \(this\.mujoco_time < timeMS/.test(mainSrc), 'main.js has no step loop of its own left');
check(!/timeMS - this\.mujoco_time > 35/.test(mainSrc), 'main.js no longer drops the debt on a 35 ms gap');
const runnerSrc0 = fs.readFileSync(new URL('../examples/utils/motionRunner.js', import.meta.url), 'utf8');
check(/nextReplayPose\(this, timeMS\)/.test(mainSrc) && /advanceReplay\(pb, timeMS\)/.test(runnerSrc0),
  'main.js places replay with advanceReplay (through motionRunner.nextReplayPose)');
check(!/frames\[this\.playback\.index\+\+\]/.test(mainSrc), 'main.js no longer replays one frame per rendered frame');
const pausedBranch = branch('} else if (this.params["paused"]) {', 400);
check(/holdReplay\(this\.playback\)/.test(pausedBranch) && /this\.mujoco_time = 0;/.test(pausedBranch),
  'the paused branch holds the replay and asks for a resync, so Play does not burst');
const replayBranch = branch('const pose = nextReplayPose(this, timeMS);', 1400);
check(/this\.mujoco_time = 0;\s*\n\s*this\._sampleRealTime\(timeMS, false\);/.test(replayBranch),
  'every replay frame asks for a resync, so skip_playback or Reset during a replay does not burst');

// ─── 2. replay ──────────────────────────────────────────────────────────────────
console.log('replay');

// A 2 s motion recorded every 8 steps of 2 ms (16 ms), as robospaceRunMotion records it.
function recording(seconds = 2, every = 8, dtMs = 2, t0 = 0) {
  const frames = [];
  const frameTimes = [];
  const steps = Math.round(seconds * 1000 / dtMs);
  for (let s = 1; s <= steps; s++) {
    if (s % every === 0 || s === steps) { frames.push(Float64Array.of(t0 + s * dtMs)); frameTimes.push(t0 + s * dtMs); }
  }
  return { frames, frameTimes, index: 0, elapsedMs: 0, lastMS: null };
}
// Renders at `fps` until the replay ends. Returns wall seconds, frames shown, and
// whether the shown frames only ever moved forward.
function play(pb, fps, { maxSeconds = 30, start = 1000 } = {}) {
  let t = start;
  const shown = [];
  for (; t < start + maxSeconds * 1000; t += 1000 / fps) {
    const { frame, done } = advanceReplay(pb, t);
    shown.push(frame ? frame[0] : null);
    if (done) break;
  }
  const forward = shown.every((v, i) => i === 0 || v >= shown[i - 1]);
  return { wall: (t - start) / 1000, shown, forward };
}

for (const fps of [120, 60, 30, 9, 5]) {
  const pb = recording();
  const r = play(pb, fps);
  const sim = (pb.frameTimes.at(-1) - pb.frameTimes[0]) / 1000;
  check(Math.abs(r.wall - sim) <= 1 / fps + 1e-9 && r.forward,
    `${fps} Hz: a ${sim.toFixed(3)} s recording replays in ${r.wall.toFixed(3)} s, always forward`);
}
{
  const pb = recording();
  const r = play(pb, 60);
  check(r.shown[0] === pb.frames[0][0], 'the first rendered frame shows frame 0');
  check(r.shown.at(-1) === pb.frames.at(-1)[0], 'the last rendered frame shows the last frame, then done');
}
{
  // Control: twice the simulated time per frame must take twice as long, or the
  // replay is not following frameTimes at all.
  const pb = recording();
  pb.frameTimes = pb.frameTimes.map((x) => 2 * x);
  const r = play(pb, 60);
  check(Math.abs(r.wall - 2 * 1.984) < 0.05, `control: doubled frame times replay in ${r.wall.toFixed(3)} s (about 3.97)`);
}
{
  // Old shape, no frameTimes: falls back to 60 frames a second.
  const pb = recording();
  delete pb.frameTimes;
  const r = play(pb, 120);
  check(Math.abs(r.wall - (pb.frames.length - 1) / 60) < 0.02, `no frameTimes: 60 frames a second even at 120 Hz (${r.wall.toFixed(3)} s)`);
}
{
  // A pause: the paused branch calls holdReplay, so the paused time is not replay time.
  // Control below: without it, the same gap does advance the replay (capped).
  const pb = recording();
  let t = 1000;
  for (let i = 0; i < 30; i++, t += 1000 / 60) advanceReplay(pb, t);
  const before = pb.index;
  holdReplay(pb);                    // what the paused branch does; paused for 10 s
  t += 10000;
  advanceReplay(pb, t);
  check(pb.index === before, `a 10 s pause does not skip ahead (index ${before} -> ${pb.index})`);
  // Without the reset, a gap is still capped.
  const pb2 = recording();
  advanceReplay(pb2, 1000);
  advanceReplay(pb2, 11000);
  check(pb2.elapsedMs === MAX_REPLAY_GAP_MS, `a hidden-tab gap advances the replay ${pb2.elapsedMs} ms, not 10 s`);
}
{
  // The replay arithmetic for an append (part 5 runs the real runMotion): a second
  // motion recorded at a different timestep keeps the position and its own timing.
  const pb = recording(1, 8, 2);
  let t = 1000;
  for (let i = 0; i < 20; i++, t += 1000 / 60) advanceReplay(pb, t);
  const at = pb.index;
  const tail = recording(1, 16, 1, pb.frameTimes.at(-1));
  pb.frames.push(...tail.frames);
  pb.frameTimes.push(...tail.frameTimes);
  const { frame } = advanceReplay(pb, t);
  check(pb.index >= at && frame && frame[0] >= pb.frames[at - 1][0], 'an appended motion continues from where the replay was');
  const remaining = (pb.frameTimes.at(-1) - pb.frameTimes[0] - pb.elapsedMs) / 1000;
  const r = play(pb, 60, { start: t + 1000 / 60 });
  check(r.forward && Math.abs(r.wall - remaining) <= 2 / 60, `the rest of a 1 s + 1 s replay takes ${r.wall.toFixed(3)} s (${remaining.toFixed(3)} s of motion left)`);
}

// ─── 3. meter ───────────────────────────────────────────────────────────────────
console.log('real-time meter');
{
  const m = new RealTimeMeter();
  let t = 0;
  let sim = 0;
  for (; t <= 1100; t += 16) { m.sample(t, sim, true); sim += 0.016; }
  check(m.factor !== null && Math.abs(m.factor - 1) < 0.03 && !m.slow, `real time reads ${m.factor?.toFixed(3)}, not slow`);
  for (let i = 0; i < 160; i++, t += 16) { m.sample(t, sim, true); sim += 0.008; }
  check(m.slow && Math.abs(m.factor - 0.5) < 0.05, `half speed reads ${m.factor?.toFixed(3)} and is slow (below ${SLOW_FACTOR})`);
  m.sample(t, sim, false);
  check(m.factor === null && !m.slow, 'paused or replaying: unknown, not slow');
  // A count that goes back is a different simulation: unknown until a window runs.
  let w = t + 16;
  for (let i = 0; i < 70; i++, w += 16) { m.sample(w, 5 + i * 0.016, true); }
  check(m.factor !== null, `control: a full window reads again (${m.factor?.toFixed(3)})`);
  m.sample(w, 0.5, true);
  check(m.factor === null, 'a count that goes back forgets the old reading');
  let sim2 = 0.5;
  for (let i = 0; i < 70; i++) { w += 16; sim2 += 0.016; m.sample(w, sim2, true); }
  check(m.factor !== null && Math.abs(m.factor - 1) < 0.03, `and the next window reads ${m.factor?.toFixed(3)}`);
  m.reset();
  check(m.factor === null && !m.slow, 'reset() (a new model) forgets it too');

  // The status-bar chip. Review E: after a reload's reset() the chip kept "0.50x",
  // because the readout only updated when the factor changed inside a sample.
  const s = new RealTimeMeter();
  let ts = 0, ss = 0;
  for (let i = 0; i < 160; i++, ts += 16) { s.sample(ts, ss, true); ss += 0.008; }
  check(readoutText(s) === `${s.factor.toFixed(2)}\u00d7` && /^0\.\d\d\u00d7$/.test(readoutText(s)), `control: a slow meter shows "${readoutText(s)}"`);
  s.reset();
  s.sample(ts, ss, false);                 // the first frame after a reload: paused or replaying
  check(readoutText(s) === null, 'after reset() the chip says nothing, even before the next reading');
  check(readoutText(null) === null, 'and with no meter at all');
  check(/const text = readoutText\(meter\);\s*if \(text === this\._rtfShown\) return;/.test(mainSrc) && !/meter\.factor === before/.test(mainSrc),
    'the status bar compares with what it shows, not with the last factor (source scan)');
}
{
  // A stall is not slowness: real time, then the page blocks for 3 s (a compile, a long
  // script) with no stepping, then real time again. It must never read slow.
  const m = new RealTimeMeter();
  let t = 0, sim = 0, lowest = Infinity;
  const run = (ms) => { for (const end = t + ms; t < end; t += 16, sim += 0.016) { m.sample(t, sim, true); if (m.factor !== null) lowest = Math.min(lowest, m.factor); } };
  run(1500);
  t += 3000;                               // blocked: no frames, no steps
  run(2500);
  check(lowest > 0.95, `a 3 s stall between frames never reads slow (lowest ${lowest.toFixed(3)})`);
  // Control: a genuinely slow device at 4 fps (250 ms between frames, under STALL_MS)
  // stepping at half speed must still read slow.
  const m2 = new RealTimeMeter();
  let t2 = 0, s2 = 0;
  for (let i = 0; i < 12; i++, t2 += 250, s2 += 0.125) m2.sample(t2, s2, true);
  check(m2.slow && Math.abs(m2.factor - 0.5) < 0.01, `control: 4 fps at half speed reads ${m2.factor?.toFixed(3)}, slow (frames ${250} ms apart, stall at ${STALL_MS})`);
}

// ─── 4. physics options on the real model ───────────────────────────────────────
console.log('physics options');
const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
mujoco.FS.mkdir('/working/phys');
async function load(name, xml) {
  mujoco.FS.writeFile(`/working/phys/${name}.xml`, xml);
  await demo.reloadScene(`phys/${name}.xml`);
  return [demo.model, demo.simulation];
}
const ball = `<mujoco><worldbody><geom type="plane" size="0 0 1"/>
  <body pos="0 0 5"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>`;
{
  const [m] = await load('ball', ball);
  const o = readPhysicsOptions(m);
  check(o.timestep === 0.002 && o.integrator === 'Euler' && o.cone === 'pyramidal' && o.solver === 'Newton'
    && o.jacobian === 'auto' && o.iterations === 100,
    `MuJoCo's defaults read by name: ${JSON.stringify({ timestep: o.timestep, integrator: o.integrator, cone: o.cone, solver: o.solver, jacobian: o.jacobian, iterations: o.iterations })}`);
  check(JSON.stringify(o.gravity) === JSON.stringify([0, 0, -9.81]) && o.wind.length === 3, `gravity ${JSON.stringify(o.gravity)}, wind has 3 values`);
  for (const k of ['timestep', 'integrator', 'cone', 'solver', 'iterations', 'ls_iterations', 'tolerance', 'impratio', 'gravity', 'wind', 'density', 'viscosity']) {
    if (!(k in o)) bad(`physics_options() lacks ${k}`);
  }

  const after = writePhysicsOptions(m, { integrator: 'rk4', timestep: 0.001, cone: 'elliptic', iterations: 50 });
  check(after.integrator === 'RK4' && after.timestep === 0.001 && after.cone === 'elliptic' && after.iterations === 50,
    'set integrator (any case), timestep, cone and iterations; read back');
  check(m.getOptions().timestep === 0.001, 'the render loop sees the new timestep (getOptions reads the live model)');

  // Validate-first: one bad value and nothing is written. Control: the good half alone does apply.
  throwsWith(() => writePhysicsOptions(m, { timestep: 0.004, integrator: 'Verlet' }), /integrator must be one of Euler, RK4, implicit, implicitfast/,
    'an unknown integrator is refused');
  check(readPhysicsOptions(m).timestep === 0.001, 'and the valid timestep in the same call was not written');
  writePhysicsOptions(m, { timestep: 0.004 });
  check(readPhysicsOptions(m).timestep === 0.004, 'control: the same timestep alone is written');

  throwsWith(() => writePhysicsOptions(m, { timestep: 0 }), /timestep must be a number from 0.00001 to 0.05|timestep must be a number from 1e-5 to 0.05/, 'timestep 0 is refused (it would hang the step loop)');
  throwsWith(() => writePhysicsOptions(m, { iterations: 2.5 }), /whole number/, 'a fractional iteration count is refused');
  throwsWith(() => writePhysicsOptions(m, { gravity: [0, -9.81] }), /gravity must be 3 numbers/, 'gravity needs three numbers');
  throwsWith(() => writePhysicsOptions(m, { gravty: [0, 0, -1] }), /Unknown physics setting "gravty"\. Settable: .*gravity/, 'a misspelt setting names the settable ones');
  // Types are checked, not coerced. Each of these was accepted before, as 0, 1 or [1, 2, 3].
  const before = JSON.stringify(readPhysicsOptions(m));
  throwsWith(() => writePhysicsOptions(m, { gravity: '123' }), /gravity must be 3 numbers/, 'gravity "123" is refused (was read as [1, 2, 3])');
  throwsWith(() => writePhysicsOptions(m, { gravity: [0, 0, '-9.81'] }), /gravity must be 3 numbers/, 'a gravity holding a string is refused');
  throwsWith(() => writePhysicsOptions(m, { iterations: [7] }), /iterations must be a whole number/, 'iterations [7] is refused');
  throwsWith(() => writePhysicsOptions(m, { tolerance: [] }), /tolerance must be a number/, 'tolerance [] is refused (was 0)');
  throwsWith(() => writePhysicsOptions(m, { tolerance: '' }), /tolerance must be a number/, 'tolerance "" is refused (was 0)');
  throwsWith(() => writePhysicsOptions(m, { iterations: true }), /iterations must be a whole number/, 'Python True as a number is refused (was 1)');
  throwsWith(() => writePhysicsOptions(m, { integrator: true }), /integrator must be one of/, 'Python True as an integrator is refused');
  throwsWith(() => writePhysicsOptions(m, { integrator: 'RK4', timestep: null }), /timestep needs a value \(got None\)/,
    'set_physics(timestep=None) is refused, not skipped (review E), and the integrator beside it is not written');
  throwsWith(() => writePhysicsOptions(m, { gravity: null }), /gravity needs a value/, 'so is None for a vector');
  throwsWith(() => writePhysicsOptions(m, { warp: null }), /Unknown physics setting "warp"/, 'an unknown name with None is still reported as unknown');
  check(JSON.stringify(readPhysicsOptions(m)) === before, 'and none of those changed anything');
  const ok1 = writePhysicsOptions(m, { gravity: [0, 0, -9.81], iterations: 100, integrator: 1, tolerance: 1e-8 });
  check(ok1.integrator === 'RK4' && ok1.iterations === 100 && ok1.tolerance === 1e-8,
    'control: numbers, a list of numbers and an enum index are still accepted');
  writePhysicsOptions(m, { integrator: 'Euler', timestep: 0.004 });
  check(writePhysicsOptions(m, {}).timestep === 0.004, 'an empty change writes nothing (Python refuses it before here)');
  throwsWith(() => readPhysicsOptions({ getOptions: () => ({}) }), /default engine build/, 'the legacy binding gets a clear message');
  throwsWith(() => readPhysicsOptions(null), /No scene is loaded/, 'no model: says so');
  check(PHYSICS_ENUMS.integrator[1] === 'RK4' && PHYSICS_ENUMS.cone[1] === 'elliptic', 'enum order matches mjtIntegrator and mjtCone');
}
{
  // Gravity is written in place and the physics uses it: a dropped ball's fall over
  // 0.5 s matches g t^2 / 2 for the Moon, and for Earth as the control.
  for (const [g, label] of [[-1.62, 'Moon'], [-9.81, 'Earth (control)']]) {
    const [m, d] = await load('ball', ball);
    writePhysicsOptions(m, { gravity: [0, 0, g], integrator: 'RK4' });
    const z0 = d.qpos[2];
    const n = Math.round(0.5 / m.opt.timestep);
    for (let i = 0; i < n; i++) d.step();
    const fell = z0 - d.qpos[2];
    const want = -g * 0.25 / 2;
    check(Math.abs(fell - want) < 1e-6, `${label}: fell ${fell.toFixed(6)} m in 0.5 s, expected ${want.toFixed(6)}`);
  }
}
{
  // The energy-drift lesson. An undamped pendulum conserves energy; an integrator does
  // not quite. Measured 2026-12-11 on this build (20 s, from 1.2 rad, max |E - E0|):
  //   Euler  dt 0.01: 3.93e-2   dt 0.002: 7.73e-3   (first order: x5.1 for a 5x smaller step)
  //   RK4    dt 0.01: 1.10e-5   dt 0.002: 6.75e-8   (x163)
  //   implicit and implicitfast: identical to Euler, since nothing here depends on velocity.
  const pend = `<mujoco><option timestep="0.01"><flag energy="enable"/></option><worldbody>
    <body pos="0 0 1"><joint type="hinge" axis="0 1 0" damping="0"/>
    <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.02" mass="1"/></body></worldbody></mujoco>`;
  const drift = async (integrator, timestep) => {
    const [m, d] = await load('pend', pend);
    writePhysicsOptions(m, { integrator, timestep });
    d.qpos[0] = 1.2;
    d.forward();
    const e0 = d.energy[0] + d.energy[1];
    let max = 0;
    for (let i = 0, n = Math.round(20 / timestep); i < n; i++) {
      d.step();
      max = Math.max(max, Math.abs(d.energy[0] + d.energy[1] - e0));
    }
    return max;
  };
  const eu1 = await drift('Euler', 0.01), eu5 = await drift('Euler', 0.002);
  const rk1 = await drift('RK4', 0.01), rk5 = await drift('RK4', 0.002);
  const im1 = await drift('implicit', 0.01), if1 = await drift('implicitfast', 0.01);
  console.log(`        Euler ${eu1.toExponential(2)} / ${eu5.toExponential(2)}, RK4 ${rk1.toExponential(2)} / ${rk5.toExponential(2)}, implicit ${im1.toExponential(2)}, implicitfast ${if1.toExponential(2)}`);
  check(eu1 > 1e-3, `control: the measure sees Euler's drift at dt 0.01 (${eu1.toExponential(2)} J)`);
  check(rk1 < eu1 / 100, `RK4 drifts over 100x less than Euler at dt 0.01 (${(eu1 / rk1).toFixed(0)}x)`);
  check(eu1 / eu5 > 3 && eu1 / eu5 < 8, `Euler is first order: a 5x smaller step cuts drift ${(eu1 / eu5).toFixed(1)}x`);
  check(rk1 / rk5 > 50, `RK4 is higher order: a 5x smaller step cuts drift ${(rk1 / rk5).toFixed(0)}x`);
  check(Math.abs(im1 - eu1) < 1e-12 && Math.abs(if1 - eu1) < 1e-12, 'implicit and implicitfast equal Euler with no velocity-dependent force');
}

// ─── 5. runMotion on the real model ───────────────────────────────────────────
console.log('run() and move_joints(): runMotion');
{
  // A ball thrown straight up at 10 m/s, no floor in reach: z(t) = 5 + 10 t - g t^2 / 2.
  const up = `<mujoco><option integrator="RK4"/><worldbody>
    <body pos="0 0 5"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>`;
  const [m, d] = await load('up', up);
  demo.playback = null;
  d.qvel[2] = 10;
  const z = (tt) => 5 + 10 * tt - 9.81 * tt * tt / 2;
  const first = runMotion(demo, { seconds: 0.5 });
  const pb = demo.playback;
  check(first.steps === 250 && pb.frames.length === pb.frameTimes.length, `0.5 s is 250 steps, ${pb.frames.length} frames each with its time`);
  check(Math.abs(d.qpos[2] - z(0.5)) < 1e-6, `the script's state is z(0.5) = ${d.qpos[2].toFixed(4)}`);

  // The render loop replays the first third through the functions main.js _drawFrame
  // uses, and then the script appends a second motion.
  let t = 1000;
  let drawnZ = null;
  for (let i = 0; i < 10; i++, t += 1000 / 60) {
    withReplayPose(demo, nextReplayPose(demo, t), () => { drawnZ = d.qpos[2]; });
  }
  check(drawnZ < z(0.5) - 1, `control: while a frame is drawn the simulation shows an earlier pose (z ${drawnZ.toFixed(3)})`);
  check(Math.abs(d.qpos[2] - z(0.5)) < 1e-12 && Math.abs(d.qvel[2] - (10 - 9.81 * 0.5)) < 1e-12,
    `between frames it holds the true state (z ${d.qpos[2].toFixed(4)}, v ${d.qvel[2].toFixed(3)})`);
  const shownBefore = pb.index;
  const n1 = pb.frames.length;
  runMotion(demo, { seconds: 0.5 });
  const after = demo.playback;
  check(Math.abs(d.qpos[2] - z(1)) < 1e-6 && Math.abs(d.qvel[2] - (10 - 9.81)) < 1e-6,
    `the appended motion starts where the first really ended: z(1) = ${d.qpos[2].toFixed(4)}, v = ${d.qvel[2].toFixed(4)}`);
  const jump = Math.abs(after.frames[n1][2] - after.frames[n1 - 1][2]);
  check(jump < 0.1, `no jump where the motions meet in the recording (${(jump * 1000).toFixed(1)} mm in one frame)`);
  const monotone = after.frames.slice(0, -1).every((f, k) => after.frames[k + 1][2] >= f[2] - 1e-9);
  check(monotone, 'the ball rises through the whole recording, never jumps back');
  check(after.index === shownBefore && after.frameTimes.length === after.frames.length && after.frameTimes.at(-1) === 1000,
    `the replay keeps its place (frame ${after.index}) and the times run to 1000 ms`);

  // Too many steps for one call: refused with the numbers, nothing stepped.
  writePhysicsOptions(m, { timestep: 1e-5 });
  demo.playback = null;
  const zBefore = d.qpos[2];
  const timeBefore = demo.simClock?.time;
  throwsWith(() => runMotion(demo, { seconds: 5 }), /5 s at a timestep of 0\.00001 s is 500000 steps; one call takes at most 200000 \(2 s at this timestep\)/,
    'run(5) at a 1e-5 timestep is refused, not cut to 2 s');
  check(d.qpos[2] === zBefore && demo.playback === null && demo.simClock?.time === timeBefore, 'and nothing was stepped or recorded');
  const okRun = runMotion(demo, { seconds: 0.2 });
  check(okRun.steps === 20000 && MAX_MOTION_STEPS === 200000, 'control: 0.2 s at the same timestep runs all 20000 steps');
}

// Who owns the state during a replay (motionRunner.js, since 2026-12-12): the render loop
// borrows the simulation only while it draws a recorded pose, and gives it back before
// the frame returns. So whatever runs between frames sees and writes the true state.
// Review E (2026-12-11) measured an older rule, an unconditional restore of the last
// motion's end state: run(.5); set_qvel(up 10 m/s); run(.5) ended at v -9.81 instead of
// +5.10. A review on 2026-12-12 found the rule after it (leave the recorded pose in the
// simulation, sync before each read and write) missing a sync at a save, after awaits,
// and in five JS helpers.
console.log('state during and between replays');
{
  const up = `<mujoco><option integrator="RK4"/><worldbody>
    <body pos="0 0 5"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>`;
  const g = 9.81;
  const fresh = async () => { const [, d] = await load('up2', up); demo.playback = null; return d; };
  const near = (a, b, tol = 1e-6) => Math.abs(a - b) < tol;
  // n frames of the render loop, as main.js draws them. Returns the poses it drew.
  let clock = 5000;
  const frames = (n, onDraw = () => {}) => {
    const seen = [];
    for (let i = 0; i < n; i++, clock += 1000 / 60) {
      withReplayPose(demo, nextReplayPose(demo, clock), () => { seen.push([demo.simulation.qpos[2], demo.simulation.qvel[2]]); onDraw(); });
    }
    return seen;
  };
  const same = (a, b) => a.length === b.length && a.every((v, i) => Object.is(v, b[i]));

  // One script: run(.5); set_qvel(up 10); run(.5). No frame runs inside a script.
  let d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  const z1 = d.qpos[2];
  check(near(d.qvel[2], -g * 0.5), `control: after run(.5) from rest it falls at ${d.qvel[2].toFixed(3)} m/s`);
  d.qvel[2] = 10; d.forward();                    // what set_qvel writes
  runMotion(demo, { seconds: 0.5 });
  check(near(d.qvel[2], 10 - g * 0.5) && near(d.qpos[2], z1 + 10 * 0.5 - g * 0.125),
    `set_qvel between two runs is kept: v ${d.qvel[2].toFixed(3)} (want ${(10 - g * 0.5).toFixed(3)}), z ${d.qpos[2].toFixed(3)} (want ${(z1 + 3.77375).toFixed(3)})`);

  // set_qpos(z=100) then a short run; step(250) between two runs.
  d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  d.qpos[2] = 100; d.qvel.fill(0); d.forward();
  runMotion(demo, { seconds: 0.01 });
  check(near(d.qpos[2], 100 - g * 0.01 * 0.01 / 2), `set_qpos(z=100) then run(.01) starts at 100: z ${d.qpos[2].toFixed(5)}`);
  d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  for (let i = 0; i < 250; i++) d.step();
  runMotion(demo, { seconds: 0.5 });
  check(near(d.qpos[2], 5 - g * 1.5 * 1.5 / 2) && near(d.qvel[2], -g * 1.5),
    `step(250) between two runs is kept: z ${d.qpos[2].toFixed(4)} = z(1.5) = ${(5 - g * 1.125).toFixed(4)}`);

  // Frames drawn between two reads (any await: asyncio.sleep, a network call, a save
  // event): the simulation is bit-for-bit the true state before and after them.
  d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  const before = { qpos: Float64Array.from(d.qpos), qvel: Float64Array.from(d.qvel) };
  const seen = frames(12);
  check(seen.every(([z, v]) => z > before.qpos[2] + 1e-3 && v === 0),
    `control: all 12 frames drew an earlier pose at rest (z ${seen[0][0].toFixed(3)} .. ${seen.at(-1)[0].toFixed(3)})`);
  check(same(d.qpos, before.qpos) && same(d.qvel, before.qvel) && demo.playback.borrowed === null,
    'between frames the simulation holds the true state, bit for bit, with nothing borrowed');
  check(syncPlayback(demo) === false, 'so a sync between frames has nothing to give back');

  // A read-modify-write after frames (set_joint reads get_qpos, then writes it all).
  const q = Float64Array.from(d.qpos); q[0] = 0.3;
  d.qpos.set(q); d.forward();
  frames(5);
  check(near(d.qpos[0], 0.3) && near(d.qpos[2], before.qpos[2]) && near(d.qvel[2], before.qvel[2]),
    `a write between frames survives later frames (x ${d.qpos[0]}, z ${d.qpos[2].toFixed(4)})`);

  // Stepping between frames (the Meta-World helpers, step()) advances the true state.
  for (let i = 0; i < 250; i++) d.step();
  frames(3);
  check(near(d.qpos[2], 5 - g * 1.0 * 1.0 / 2, 1e-5), `250 steps between frames are kept: z ${d.qpos[2].toFixed(4)} = z(1)`);

  // A draw that throws still gives the state back.
  const z0 = d.qpos[2];
  let threw = false;
  try { withReplayPose(demo, heldReplayFrame(demo.playback), () => { throw new Error('render fault'); }); } catch (_) { threw = true; }
  check(threw && d.qpos[2] === z0 && demo.playback.borrowed === null, 'a draw that throws still leaves the true state live');

  // Dropping a playback at any moment (a new room, a snapshot) loses nothing.
  demo.playback = null;
  check(d.qpos[2] === z0, 'a playback dropped without endPlayback leaves the true state');

  // The replay runs out: the last frames, then the true state, and the playback is gone.
  d = await fresh();
  runMotion(demo, { seconds: 0.2 });
  d.qvel[2] = 3; d.forward();                     // written after the motion
  const end = { z: d.qpos[2] };
  frames(60);
  check(demo.playback === null && d.qvel[2] === 3 && d.qpos[2] === end.z, 'the replay ends on the true state, with the later write');

  // A paused replay keeps showing where it got to, and the first frame shows before any
  // is due (not the motion's end).
  d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  const first = nextReplayPose(demo, 9e9);        // a new playback: nothing due yet
  check(first === demo.playback.frames[0], 'before the first frame is due, the first frame is drawn, not the end');
  frames(10);
  const held = heldReplayFrame(demo.playback);
  check(held === demo.playback.frames[demo.playback.index - 1], `a pause holds the last frame shown (frame ${demo.playback.index})`);

  // skip_playback() after a write keeps the write.
  d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  d.qvel[2] = 3; d.forward();
  check(endPlayback(demo) === true && d.qvel[2] === 3, 'skip_playback() right after set_qvel keeps the written velocity');

  // trueState: the true state, as copies, even if asked from inside a draw.
  d = await fresh();
  runMotion(demo, { seconds: 0.5 });
  const tsLive = trueState(demo);
  let tsDraw = null;
  frames(1, () => { tsDraw = trueState(demo); });
  check(near(tsLive.qpos[2], 5 - g * 0.125) && near(tsDraw.qpos[2], 5 - g * 0.125) && tsLive.qpos !== d.qpos,
    'trueState is the true pose outside and inside a draw, and always a copy');

  // The places that matter go through these functions.
  const pySrc = fs.readFileSync(new URL('../examples/pythonIntegration.js', import.meta.url), 'utf8');
  const bridgeSrc = fs.readFileSync(new URL('../examples/utils/ParentBridge.js', import.meta.url), 'utf8');
  const exportSrc = fs.readFileSync(new URL('../examples/utils/sceneExport.js', import.meta.url), 'utf8');
  const runnerSrc = fs.readFileSync(new URL('../examples/utils/motionRunner.js', import.meta.url), 'utf8');
  check(/const pose = nextReplayPose\(this, timeMS\)/.test(mainSrc) && /withReplayPose\(this, pose, \(\) => \{/.test(mainSrc)
    && !/showReplayFrame|qvel\.fill\(0\)|advanceReplay\(/.test(mainSrc), 'the render loop borrows only through nextReplayPose and withReplayPose');
  check((runnerSrc.match(/showReplayFrame\(demo, pose\)/g) || []).length === 1, 'and the only call that borrows is inside withReplayPose');
  check(/heldReplayFrame\(this\.playback\)/.test(mainSrc) && /if \(this\.playback\) endPlayback\(this\)/.test(mainSrc),
    'a paused replay holds its frame, and a drag ends it first');
  check(/window\.robospaceSkipPlayback = \(\) => endPlayback\(demo\)/.test(pySrc), 'skip_playback() ends through endPlayback');
  const saveBody = bridgeSrc.slice(bridgeSrc.indexOf('_serializeSim() {'), bridgeSrc.indexOf('async applySnapshot'));
  check(/trueState\(this\.demo\)/.test(saveBody) && !/sim\.qpos/.test(saveBody), 'a save stores the true state');
  check(/trueState\(demo\)/.test(exportSrc), 'export_scene() reports the true state');
  check(/if \(demo\.playback && typeof demo\._syncTransforms === 'function'\) demo\._syncTransforms\(\);\s*return demo\.cameraViewer\.captureImage/.test(pySrc),
    'camera_image() during a replay poses the bodies from the true state');
}

// ─── 6. friction on an incline ──────────────────────────────────────────────────
console.log('friction on an incline');
{
  // A box on a plane tilted by theta, by tilting gravity (the same thing). Coulomb says it
  // holds while tan(theta) < mu and otherwise accelerates at g (sin - mu cos). Both geoms
  // carry mu, because MuJoCo takes the larger of the two. Measured 2026-12-11, mm moved in
  // the second after 0.5 s of settling, mu = 0.5:
  //                               0.5 mu  0.9 mu  0.95 mu  1.1 mu (Coulomb 429.7)
  //   pyramidal (MuJoCo default)   0.88    5.10    5.86    431.2
  //   elliptic                     0.62    1.44    1.57    429.9
  //   elliptic, impratio 10        0.06    0.14    0.16    430.4
  //   elliptic, impratio 100       0.01    0.01    0.02    430.3
  //   elliptic, noslip 10          0.00    0.00    0.96    430.0
  //   pyramidal, noslip 10         0.72    5.11    5.79    431.2   (noslip does not help here)
  // So sliding is Coulomb's to within 0.5%, and below the threshold MuJoCo's soft contacts
  // creep. That creep is why a cup on a tilted tray slowly walks off it.
  const mu = 0.5;
  const boxXml = `<mujoco><worldbody><geom name="floor" type="plane" size="0 0 1" friction="${mu} 0.005 0.0001"/>
    <body pos="0 0 0.05"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="1" friction="${mu} 0.005 0.0001"/></body></worldbody></mujoco>`;
  const incline = async (ratio, opts) => {
    const [m, d] = await load('incline', boxXml);
    const th = Math.atan(mu * ratio);
    writePhysicsOptions(m, { ...opts, gravity: [9.81 * Math.sin(th), 0, -9.81 * Math.cos(th)] });
    const dt = m.opt.timestep;
    for (let i = 0, n = Math.round(0.5 / dt); i < n; i++) d.step();
    const x0 = d.qpos[0];
    for (let i = 0, n = Math.round(1 / dt); i < n; i++) d.step();
    // From rest at t = 0, x(1.5) - x(0.5) = a.
    return { moved: d.qpos[0] - x0, coulomb: 9.81 * (Math.sin(th) - mu * Math.cos(th)) };
  };
  for (const cone of ['pyramidal', 'elliptic']) {
    const { moved, coulomb } = await incline(1.1, { cone });
    check(Math.abs(moved - coulomb) / coulomb < 0.01, `${cone}: above the threshold it slides ${(moved * 1000).toFixed(1)} mm in 1 s; Coulomb says ${(coulomb * 1000).toFixed(1)}`);
  }
  const pyr = (await incline(0.9, { cone: 'pyramidal' })).moved;
  check(pyr > 1e-3 && pyr < 1e-2, `the default pyramidal cone creeps below the threshold: ${(pyr * 1000).toFixed(2)} mm/s at 0.9 mu (measured 5.10)`);
  const ell = (await incline(0.9, { cone: 'elliptic' })).moved;
  check(ell < pyr / 2, `an elliptic cone creeps less: ${(ell * 1000).toFixed(2)} mm/s`);
  const imp = (await incline(0.9, { cone: 'elliptic', impratio: 100 })).moved;
  check(Math.abs(imp) < 1e-4, `elliptic with impratio 100 holds: ${(imp * 1000).toFixed(3)} mm/s`);
  const ns = (await incline(0.9, { cone: 'elliptic', noslip_iterations: 10 })).moved;
  check(Math.abs(ns) < 1e-5, `elliptic with noslip_iterations 10 holds: ${(ns * 1000).toFixed(4)} mm/s`);
}

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
