// The environment health gate: every room with Panda, UR5e, SO-101, Stretch 3 and a
// synthetic upload, through the product's own applyEnvironment().
//
//   npm run test:env:gate                         (all; network on first run, then cached)
//   npm run test:env:gate -- kitchen stretch_3    (filter by room and/or robot ids)
//
// Packs are cached on disk under .cache/robot-packs (ROBOSPACE_PACK_CACHE to move it),
// so after the first run this needs no network.
//
// What "physically sound" means here, per pairing:
//   1. spawn      after the home pose, no robot-vs-room and no room-vs-room contact
//                 deeper than 1 mm (MuJoCo's own contacts, spawnCheck.js)
//   2. at rest    props are still at spawn: peak |qvel| of every prop dof over the
//                 first second stays under PROP_REST. Peak over the window, not the
//                 last step — a prop that bounces and lands passes a last-step check.
//                 The first 10 ms are skipped: a prop resting flush on a surface reads
//                 exactly g*dt on step one (0.0196 at 2 ms, 0.0491 on SO-101's 5 ms),
//                 because soft contact builds its force from zero penetration. A prop
//                 with any air under it is still falling after 10 ms, and is caught.
//                 The limit is max(PROP_REST, g*dt): resting chatter scales with the
//                 timestep (SO-101's 5 ms props peak at 2.1e-2, the 2 ms robots' at
//                 under 1e-2). Speed alone misses a small gap on a long timestep, so
//                 each prop must also move less than 0.5 mm in that second: flush props
//                 sink 0.18-0.39 mm into soft contact, while 0.5 mm of air moves them
//                 1.07-1.16 mm (measured on SO-101, Panda and Stretch in the kitchen).
//   3. settles    the robot comes to rest within the product's settle budget
//   4. holds      holding home ctrl for 5 s of simulated time: props drift < 1 mm and
//                 < 0.5 deg; a fixed arm's tip < 5 mm; a mobile base < 5 mm in the
//                 plane and < 2 mm vertically (the "wheels creep" symptom); prop
//                 kinetic energy < 1e-4 J; nothing non-finite.
//
// PROP_REST is 2e-2, not 1e-3: the kitchen kettle chatters at 3.7e-3 rad/s on its
// contact while drifting 0.004 mm in 10 s (measured), which is solver noise, not
// motion. A prop dropped from 5 cm lands at ~1 m/s, two orders above the threshold.
//
// Each check has a positive control after the loop, because a gate that never ran a
// contact query, or measured the wrong bodies, would pass everything.

import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

import { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk, freeBodies, tipBody } from './envHarness.mjs';
import { createDiskPackCache } from './diskPackCache.mjs';
import { applyEnvironment } from '../examples/utils/environmentLoader.js';
import { ENVIRONMENT_IDS } from '../examples/environments/environments.js';
import { settle } from '../examples/utils/sceneWriter.js';
import { findPenetrations, describePenetrations } from '../examples/utils/spawnCheck.js';

const ROBOTS = ['franka_panda', 'universal_robots_ur5e', 'robotstudio_so101', 'stretch_3', 'upload:upload_arm'];
const LIMITS = {
  propRest: 2e-2,          // rad/s or m/s, peak over the first second
  propSettle: 5e-4,        // m, largest move of any prop over the first second
  propDrift: 1e-3,         // m
  propTurn: 0.5,           // degrees
  tipDrift: 5e-3,          // m, fixed arm end
  basePlanar: 5e-3,        // m, mobile base
  baseVertical: 2e-3,      // m
  propEnergy: 1e-4,        // J
};
const HOLD_SECONDS = 5;

const args = process.argv.slice(2);
const rooms = ENVIRONMENT_IDS.filter((id) => !args.some((a) => ENVIRONMENT_IDS.includes(a)) || args.includes(id));
const robots = ROBOTS.filter((id) => {
  const named = args.filter((a) => !ENVIRONMENT_IDS.includes(a));
  return !named.length || named.includes(id) || named.includes(id.replace(/^upload:/, ''));
});

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
const cache = createDiskPackCache();

// The synthetic upload goes where FileUploadManager puts real ones.
const FIXTURE = fileURLToPath(new URL('./fixtures/upload_arm/scene.xml', import.meta.url));
function writeUpload() {
  for (const d of ['/working/custom_scenes', '/working/custom_scenes/upload_arm']) {
    try { mujoco.FS.mkdir(d); } catch (_) { /* exists */ }
  }
  mujoco.FS.writeFile('/working/custom_scenes/upload_arm/scene.xml', fs.readFileSync(FIXTURE, 'utf8'));
}

const robotSpec = (id) => (id.startsWith('upload:')
  ? { kind: 'upload', dir: `custom_scenes/${id.slice(7)}`, entry: 'scene.xml', label: 'uploaded arm' }
  : { kind: 'pack', id });

function stepFor(seconds, each) {
  const dt = demo.model.getOptions().timestep;
  const n = Math.round(seconds / dt);
  for (let i = 0; i < n; i++) {
    demo.simulation.step();
    if (each) each(i);
  }
  return n;
}

function peakPropSpeed(props) {
  const qvel = demo.simulation.qvel;
  let peak = 0;
  for (const p of props) for (let k = 0; k < 6; k++) peak = Math.max(peak, Math.abs(qvel[p.vadr + k]));
  return peak;
}

const SKIP_TRANSIENT = 0.01;      // seconds; see "at rest" above

/** Peak prop speed (after the contact transient) and largest prop move over `seconds`. */
function restingPeak(props, seconds = 1.0) {
  const skip = Math.round(SKIP_TRANSIENT / demo.model.getOptions().timestep);
  const qpos = demo.simulation.qpos;
  const from = props.map((p) => [qpos[p.qadr], qpos[p.qadr + 1], qpos[p.qadr + 2]]);
  let peak = 0;
  let moved = 0;
  stepFor(seconds, (i) => {
    if (i >= skip) peak = Math.max(peak, peakPropSpeed(props));
    const q = demo.simulation.qpos;
    props.forEach((p, k) => {
      moved = Math.max(moved, Math.hypot(q[p.qadr] - from[k][0], q[p.qadr + 1] - from[k][1], q[p.qadr + 2] - from[k][2]));
    });
  });
  return { peak, moved };
}

/** Both halves of the at-rest check: true when the props really are at rest. */
const atRest = (r) => r.peak < restLimitFor() && r.moved < LIMITS.propSettle;
const describeRest = (r) => `peak |qvel| ${r.peak.toExponential(2)} (limit ${restLimitFor().toExponential(2)}), moved ${(r.moved * 1000).toFixed(3)} mm`;

const restLimitFor = () => Math.max(LIMITS.propRest, 9.81 * demo.model.getOptions().timestep);

function propEnergy(props) {
  const qvel = demo.simulation.qvel;
  let e = 0;
  for (const p of props) {
    const v = qvel.subarray ? qvel.subarray(p.vadr, p.vadr + 6) : Array.from(qvel).slice(p.vadr, p.vadr + 6);
    e += 0.5 * p.mass * (v[0] ** 2 + v[1] ** 2 + v[2] ** 2);
    e += 0.5 * (p.inertia[0] * v[3] ** 2 + p.inertia[1] * v[4] ** 2 + p.inertia[2] * v[5] ** 2);
  }
  return e;
}

/** Angle between two unit quaternions, in degrees. */
function quatAngle(a, b) {
  const d = Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
  return (2 * Math.acos(Math.min(1, d)) * 180) / Math.PI;
}

const xposOf = (b) => Array.from(demo.simulation.xpos.subarray(b * 3, b * 3 + 3));
const summary = [];

for (const robotId of robots) {
  if (robotId.startsWith('upload:')) writeUpload();
  for (const envId of rooms) {
    console.log(`\n── ${envId} × ${robotId}`);
    let res;
    try {
      res = await applyEnvironment(demo, {
        envId, robot: robotSpec(robotId), readRoomXml: readRoomXmlFromDisk, cache, settle: 0,
      });
    } catch (e) {
      bad(`compose/apply threw: ${String(e.message).split('\n')[0]}`);
      continue;
    }
    const m = demo.model;
    const rbc = res.profile.robotBodyCount;
    const slot = `${res.chosen.slotLabel} (${res.chosen.mount})`;
    console.log(`  placed at the ${slot}; ${res.props.length} prop(s); ${res.retries} retr${res.retries === 1 ? 'y' : 'ies'}`);
    for (const w of res.warnings) console.log(`  warn  ${w}`);

    // 1. spawn
    const pen = res.penetrations;
    check(pen.available, 'contact data available');
    check(!pen.robot.length, `robot clear of the room at spawn${pen.robot.length ? `: ${describePenetrations(pen.robot)}` : ''}`);
    check(!pen.room.length, `room and props clear of each other at spawn${pen.room.length ? `: ${describePenetrations(pen.room)}` : ''}`);

    // 2. props at rest from the first step
    const props = freeBodies(m, rbc);
    check(props.length >= 1, `found ${props.length} free prop(s) to watch`);
    const rest = restingPeak(props);
    const restPeak = rest.peak;
    check(atRest(rest), `props at rest over the first 1 s (${describeRest(rest)})`);

    // 3. the robot settles the way the product settles it
    const st = settle(demo);
    check(st.atRest, `robot at rest after settle (${st.seconds.toFixed(2)} s)`);

    // 4. hold
    const fixed = res.profile.baseType === 'fixed';
    const watch = fixed ? tipBody(m, rbc) : 1;
    const start = {
      props: props.map((p) => Array.from(demo.simulation.qpos.subarray(p.qadr, p.qadr + 7))),
      watch: xposOf(watch),
    };
    let energyPeak = 0;
    const holdSteps = stepFor(HOLD_SECONDS, (i) => {
      if (i % 10 === 0) energyPeak = Math.max(energyPeak, propEnergy(props));
    });
    const finite = Array.from(demo.simulation.qpos).every(Number.isFinite)
      && Array.from(demo.simulation.qvel).every(Number.isFinite);
    check(finite, `${holdSteps} steps, all state finite`);
    let worstDrift = 0, worstTurn = 0, worstName = '';
    props.forEach((p, k) => {
      const q = Array.from(demo.simulation.qpos.subarray(p.qadr, p.qadr + 7));
      const d = Math.hypot(q[0] - start.props[k][0], q[1] - start.props[k][1], q[2] - start.props[k][2]);
      const t = quatAngle(q.slice(3), start.props[k].slice(3));
      if (d > worstDrift) { worstDrift = d; worstName = p.name; }
      worstTurn = Math.max(worstTurn, t);
    });
    check(worstDrift < LIMITS.propDrift, `props hold position (worst ${(worstDrift * 1000).toFixed(3)} mm${worstName ? `, ${worstName}` : ''})`);
    check(worstTurn < LIMITS.propTurn, `props hold orientation (worst ${worstTurn.toFixed(3)} deg)`);
    check(energyPeak < LIMITS.propEnergy, `prop kinetic energy stays low (peak ${energyPeak.toExponential(2)} J)`);
    const w1 = xposOf(watch);
    const planar = Math.hypot(w1[0] - start.watch[0], w1[1] - start.watch[1]);
    const vertical = Math.abs(w1[2] - start.watch[2]);
    if (fixed) {
      const drift = Math.hypot(planar, vertical);
      check(drift < LIMITS.tipDrift, `arm tip holds (${(drift * 1000).toFixed(2)} mm)`);
    } else {
      check(planar < LIMITS.basePlanar, `base holds in the plane (${(planar * 1000).toFixed(2)} mm)`);
      check(vertical < LIMITS.baseVertical, `base holds vertically (${(vertical * 1000).toFixed(2)} mm)`);
    }
    summary.push({ envId, robotId, slot, worstDrift, restPeak, energyPeak });
  }
}

// ── positive controls ────────────────────────────────────────────────────────
// Each must FAIL the check it controls. Run against the first room × robot that
// has props, recomposed fresh.
console.log('\n── positive controls');
{
  const envId = rooms[0];
  const robotId = robots.find((r) => !r.startsWith('upload:')) || robots[0];
  if (robotId.startsWith('upload:')) writeUpload();
  const fresh = () => applyEnvironment(demo, {
    envId, robot: robotSpec(robotId), readRoomXml: readRoomXmlFromDisk, cache, settle: 0,
  });

  // A prop sunk 2 cm into its surface must be reported as a room penetration.
  let res = await fresh();
  let props = freeBodies(demo.model, res.profile.robotBodyCount);
  const target = props.find((p) => res.props.some((rp) => rp.name === p.name)) || props[0];
  check(!!target, `control prop: ${target?.name}`);
  const clean = findPenetrations(demo.model, demo.simulation, res.profile.robotBodyCount);
  check(!clean.room.length, 'control baseline: no room penetration before sinking (must happen)');
  demo.simulation.qpos[target.qadr + 2] -= 0.02;
  demo.simulation.forward();
  const sunk = findPenetrations(demo.model, demo.simulation, res.profile.robotBodyCount);
  check(sunk.room.some((p) => p.depth > 0.015),
    `a prop sunk 2 cm is caught (${sunk.room.length ? describePenetrations(sunk.room, 1) : 'NOT caught'})`);

  // A prop dropped from 5 cm must fail the at-rest check.
  res = await fresh();
  props = freeBodies(demo.model, res.profile.robotBodyCount);
  demo.simulation.qpos[target.qadr + 2] += 0.05;
  demo.simulation.forward();
  let rest = restingPeak(props);
  check(!atRest(rest), `a prop dropped from 5 cm is caught (${describeRest(rest)})`);
  // The bug this check found first: 0.5 mm of air under a prop.
  res = await fresh();
  props = freeBodies(demo.model, res.profile.robotBodyCount);
  demo.simulation.qpos[target.qadr + 2] += 0.0005;
  demo.simulation.forward();
  rest = restingPeak(props);
  check(!atRest(rest), `a prop 0.5 mm above its surface is caught (${describeRest(rest)})`);

  // A prop moved into the robot must be reported against the robot, not the room.
  res = await fresh();
  const tip = tipBody(demo.model, res.profile.robotBodyCount);
  const at = xposOf(tip);
  demo.simulation.qpos.set(at, target.qadr);
  demo.simulation.forward();
  const hit = findPenetrations(demo.model, demo.simulation, res.profile.robotBodyCount);
  check(hit.robot.length > 0, `a prop inside the robot is caught as a robot clash (${hit.robot.length ? describePenetrations(hit.robot, 1) : 'NOT caught'})`);
}

console.log('\n── summary');
for (const s of summary) {
  console.log(`  ${s.envId.padEnd(12)} ${s.robotId.padEnd(22)} ${s.slot.padEnd(30)} prop drift ${(s.worstDrift * 1000).toFixed(3)} mm, rest peak ${s.restPeak.toExponential(1)}, KE ${s.energyPeak.toExponential(1)} J`);
}
console.log(`\ncache: ${cache.stats.hits} hit(s), ${cache.stats.misses} miss(es)`);
console.log(`${failures} failure(s)`);
process.exit(failures ? 1 : 0);
