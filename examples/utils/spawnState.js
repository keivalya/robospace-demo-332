// examples/utils/spawnState.js
//
// What a freshly loaded scene looks like, and how to get back to it.
//
// WHY THIS EXISTS
//
// Registry robots lose their <keyframe> at load time (robotPacks.extractAndStripKeyframes:
// a keyframe plus any added joint aborts mj_makeData), so `nkey` is 0 and MuJoCo's own
// reset goes to qpos0, the pose the model file happens to be written in. For a floating
// robot that is often nowhere near the floor. Measured natively against Menagerie, as
// the lowest collision point above the floor:
//
//     pal_tiago      +0.956 m at qpos0   at home: on the floor
//     spot           +0.057 m at qpos0   at home: on the floor
//     barkour_vb     -0.103 m at qpos0   (starts buried, so it is thrown upward)
//
// Only applyHomePose put such a robot where it belongs, and five paths never called
// it: Reset, Python reset(), the NaN tripwire, E / "Reload Env", and re-picking a robot
// that was already downloaded. In a room, whose floor is fitted to the home pose,
// Reset dropped TIAGo about a metre.
//
// So every load now ends in finishSceneLoad(), which poses, snaps, settles and then
// records the result as the scene's spawn state; and every reset returns to that
// record instead of to qpos0.
//
// This module must stay light: main.js imports it statically, and it must not pull
// in robotPacks (and with it ~70 robot manifests). sceneWriter.js re-exports
// applyHomePose and settle from here for its existing importers.

import { geomBox } from './robotProfile.js';

const JNT_FREE = 0;
const GEOM_PLANE = 0;

/** A home pose more than this far into its support is lifted out (metres). */
export const SNAP_PENETRATION = 0.002;
/** A robot spawned with no pose at all is snapped when its gap exceeds this (metres). */
export const SNAP_MIN_GAP = 0.0005;
/** A settle that drops the root this far, or this fraction of its height, is a fall. */
export const FALL_DROP = 0.05;
export const FALL_DROP_FRACTION = 0.25;
/** ...or tilts the root this much (radians). */
export const FALL_TILT = 25 * Math.PI / 180;

// ─── home pose and settling ─────────────────────────────────────────────────

/**
 * Puts the robot into its home pose by writing state, since the <keyframe> that
 * used to carry it has been removed (see robotPacks.extractAndStripKeyframes —
 * leaving it in aborts mj_makeData as soon as the scene adds a joint).
 *
 * Writing only the leading values is what makes this safe: an <include> placed
 * first means the robot's bodies are created first, so its qpos/ctrl occupy the
 * leading slots and anything the scene adds lands after them. That ordering is
 * why generated scenes must keep <include> as the first element.
 *
 * Without this, robots spawn at qpos0 and visibly lurch: Panda's arm starts
 * straight out and sags ~0.19 rad against its position actuators, and Stretch
 * drifts ~2.4° of yaw before settling.
 */
export function applyHomePose(demo, homePose) {
  if (!homePose || !demo.simulation || !demo.model) return false;
  const { qpos, ctrl } = homePose;
  try {
    if (qpos && qpos.length) {
      demo.simulation.qpos.set(qpos.slice(0, Math.min(qpos.length, demo.model.nq)), 0);
    }
    if (ctrl && ctrl.length) {
      demo.simulation.ctrl.set(ctrl.slice(0, Math.min(ctrl.length, demo.model.nu)), 0);
    }
    // qvel stays zero: mj_makeData zeroes it, and a fresh scene should start at rest.
    demo.simulation.forward();
    return true;
  } catch (e) {
    // A pose that no longer fits the model is not worth failing a load over.
    console.warn('[spawnState] could not apply home pose:', e);
    return false;
  }
}

/**
 * Runs the simulation forward before the first frame is drawn, so the scene
 * appears at rest instead of visibly lurching.
 *
 * Even from a correct home pose there is an unavoidable startup transient: a
 * fresh mjData has every joint exactly at its target with zero velocity, and the
 * first few steps resolve initial contact and gravity all at once. Measured on
 * Stretch 3, joint_wrist_pitch peaks at 24.6 rad/s on the second timestep and the
 * base yaws ~5° before coming to rest — all of it inside the first half second,
 * which reads as the robot twitching or spinning as it spawns. Panda's arm sags
 * onto its position targets over a similar window.
 *
 * Stepping headlessly is cheap (a few hundred steps of wall time) and makes the
 * first rendered frame the settled one.
 */
export function settle(demo, opts = {}) {
  const { maxSeconds = 3.0, restThreshold = 1e-2, chunk = 25 } =
    typeof opts === 'number' ? { maxSeconds: opts } : (opts || {});
  if (!demo.simulation || !demo.model || !(maxSeconds > 0)) return { steps: 0, seconds: 0, atRest: false };

  const timestep = demo.model.getOptions().timestep || 0.002;
  const budget = Math.min(Math.round(maxSeconds / timestep), 5000);   // cap: never hang the tab

  // Stop as soon as it is actually at rest rather than after a fixed time: the
  // two robots need very different amounts. Panda quiets down in ~0.2 s, while
  // Stretch's lift has to travel 0.6 m to reach its home target and is still
  // moving at 0.5 s. A fixed window either wastes time or shows a moving robot.
  let steps = 0;
  let atRest = false;
  try {
    while (steps < budget) {
      const n = Math.min(chunk, budget - steps);
      for (let i = 0; i < n; i++) demo.simulation.step();
      // Every stepping site feeds the clock, without exception — that invariant is
      // what test/sim-clock.test.mjs enforces. Optional chaining because
      // tools/check-scene.mjs builds a bare demo with no clock.
      demo.simClock?.advance(n, timestep);
      steps += n;
      let peak = 0;
      const qvel = demo.simulation.qvel;
      for (let i = 0; i < qvel.length; i++) {
        const a = Math.abs(qvel[i]);
        if (a > peak) peak = a;
      }
      if (peak < restThreshold) { atRest = true; break; }
    }
    demo.simulation.forward();
  } catch (e) {
    console.warn('[spawnState] settling failed:', e);
    return { steps: 0, seconds: 0, atRest: false };
  }
  // Reset the render loop's wall-clock accumulator: 0 asks realTime.catchUpFrom for a
  // resync, so the first frame after a load steps from now instead of catching up on
  // however long the load took (it would otherwise step up to MAX_FRAME_DEBT_MS at once).
  if (typeof demo.mujoco_time === 'number') demo.mujoco_time = 0.0;
  // The clock was advanced per chunk above, so settle() on its own keeps time honest.
  // finishSceneLoad then zeroes it: a load's settle is part of loading, and the spawn
  // is time zero for the user, exactly as after a Reset to the same state.
  return { steps, seconds: steps * timestep, atRest };
}

// ─── geometry: what the robot stands on ─────────────────────────────────────

/**
 * The robot's floating base: a free joint at qpos address 0 on a body attached to
 * the world. Address 0 is what identifies it as the robot's — generated scenes put the
 * robot's <include> first, so a free-jointed prop never holds the leading slots.
 */
export function floatingRoot(model) {
  const njnt = model?.njnt || 0;
  if (!njnt) return null;
  const type = model.jnt_type;
  const qadr = model.jnt_qposadr;
  const jbody = model.jnt_bodyid;
  const parent = model.body_parentid;
  // Test doubles (and the legacy build) may not carry every array; no root then.
  if (!type || !qadr || !jbody || !parent) return null;
  for (let j = 0; j < njnt; j++) {
    if (type[j] === JNT_FREE && qadr[j] === 0 && parent[jbody[j]] === 0) {
      return { joint: j, body: jbody[j], qadr: 0, vadr: model.jnt_dofadr[j] };
    }
  }
  return null;
}

/** Geoms that take part in contacts: contype/conaffinity, or named by a <pair>. */
function collidingGeoms(model) {
  const n = model.ngeom;
  const out = new Uint8Array(n);
  const contype = model.geom_contype;
  const conaff = model.geom_conaffinity;
  for (let g = 0; g < n; g++) if ((contype[g] | conaff[g]) !== 0) out[g] = 1;
  // apptronik_apollo and toddlerbot touch the ground only through explicit pairs.
  const npair = model.npair || 0;
  if (npair) {
    const g1 = model.pair_geom1;
    const g2 = model.pair_geom2;
    for (let p = 0; p < npair; p++) { out[g1[p]] = 1; out[g2[p]] = 1; }
  }
  return out;
}

const GEOM_SPHERE = 2;
const GEOM_CAPSULE = 3;
const GEOM_ELLIPSOID = 4;
const GEOM_CYLINDER = 5;
const GEOM_BOX = 6;

/** Entry interval of a ray against the slab |o + t d| <= s, intersected with [lo, hi]. */
function slab(o, d, s, lo, hi) {
  if (Math.abs(d) < 1e-12) return Math.abs(o) <= s ? [lo, hi] : null;
  let t1 = (-s - o) / d;
  let t2 = (s - o) / d;
  if (t1 > t2) [t1, t2] = [t2, t1];
  const a = Math.max(lo, t1);
  const b = Math.min(hi, t2);
  return a <= b ? [a, b] : null;
}

/** Entry t of a ray against the sphere |o + t d - c| = r, or null. */
function sphereEntry(o, d, r) {
  const a = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
  const b = 2 * (o[0] * d[0] + o[1] * d[1] + o[2] * d[2]);
  const c = o[0] * o[0] + o[1] * o[1] + o[2] * o[2] - r * r;
  const disc = b * b - 4 * a * c;
  if (disc < 0 || a < 1e-18) return null;
  const t = (-b - Math.sqrt(disc)) / (2 * a);
  return t >= 0 ? t : (c <= 0 ? 0 : null);
}

/** Entry interval of a ray against the infinite cylinder x^2 + y^2 <= r^2 (local z axis). */
function cylinderInterval(o, d, r) {
  const a = d[0] * d[0] + d[1] * d[1];
  const c = o[0] * o[0] + o[1] * o[1] - r * r;
  if (a < 1e-18) return c <= 0 ? [-Infinity, Infinity] : null;
  const b = 2 * (o[0] * d[0] + o[1] * d[1]);
  const disc = b * b - 4 * a * c;
  if (disc < 0) return null;
  const q = Math.sqrt(disc);
  return [(-b - q) / (2 * a), (-b + q) / (2 * a)];
}

/**
 * The top of geom g on the vertical line through (x, y): where a ray cast straight down
 * from above enters it, exactly, for the primitive shapes; or null when the line misses
 * the geom. Meshes (and anything else) fall back to their world bounding box, which a
 * caller has already checked contains (x, y).
 *
 * Exact matters because rooms are rotated around the robot: a kitchen counter's
 * world-aligned bounding box, turned with the room, contained agility_cassie's centre
 * of mass while the counter itself was a metre away, and the counter top (0.86 m)
 * became its "support".
 */
function topAlongVertical(model, xpos, xmat, g, x, y, zAbove, aabbTop) {
  const type = model.geom_type[g];
  if (type !== GEOM_BOX && type !== GEOM_SPHERE && type !== GEOM_ELLIPSOID
    && type !== GEOM_CYLINDER && type !== GEOM_CAPSULE) return aabbTop;
  const c = [xpos[g * 3], xpos[g * 3 + 1], xpos[g * 3 + 2]];
  const R = (i, j) => xmat[g * 9 + i * 3 + j];
  const w = [x - c[0], y - c[1], zAbove - c[2]];
  // local = R^T (world - c); the ray points straight down, so d_local = -(row 2 of R).
  const o = [0, 1, 2].map((i) => R(0, i) * w[0] + R(1, i) * w[1] + R(2, i) * w[2]);
  const d = [-R(2, 0), -R(2, 1), -R(2, 2)];
  const sz = model.geom_size;
  const s = [sz[g * 3], sz[g * 3 + 1], sz[g * 3 + 2]];
  let t = null;
  if (type === GEOM_BOX) {
    let iv = [0, Infinity];
    for (let i = 0; i < 3 && iv; i++) iv = slab(o[i], d[i], s[i], iv[0], iv[1]);
    t = iv ? iv[0] : null;
  } else if (type === GEOM_SPHERE) {
    t = sphereEntry(o, d, s[0]);
  } else if (type === GEOM_ELLIPSOID) {
    t = sphereEntry([o[0] / s[0], o[1] / s[1], o[2] / s[2]], [d[0] / s[0], d[1] / s[1], d[2] / s[2]], 1);
  } else {
    const r = s[0];
    const h = s[1];
    const side = cylinderInterval(o, d, r);
    const body = side ? slab(o[2], d[2], h, Math.max(0, side[0]), side[1]) : null;
    t = body ? body[0] : null;
    if (type === GEOM_CAPSULE) {
      for (const zc of [h, -h]) {
        const te = sphereEntry([o[0], o[1], o[2] - zc], d, r);
        if (te !== null && (t === null || te < t)) t = te;
      }
    }
  }
  return t === null ? null : zAbove - t;
}

/**
 * The tops of every colliding geom outside the robot (body tree `robotRoot`) that a
 * vertical line through (x, y) meets, in world z. Exact for primitives, the AABB top
 * for meshes (topAlongVertical); level planes only, read at (x, y).
 */
function surfaceTopsUnder(model, data, colliding, robotRoot, rx, ry, ctx) {
  const xpos = data.geom_xpos;
  const xmat = data.geom_xmat;
  const gbody = model.geom_bodyid;
  const rootOf = model.body_rootid;
  const gtype = model.geom_type;
  const gsize = model.geom_size;
  const tops = [];
  for (let g = 0; g < model.ngeom; g++) {
    if (!colliding[g] || rootOf[gbody[g]] === robotRoot) continue;
    let top = null;
    if (gtype[g] === GEOM_PLANE) {
      // Only a level plane is a floor; a tilted one is a ramp or a wall.
      if (xmat[g * 9 + 8] < 0.99) continue;
      const sx = gsize[g * 3];
      const sy = gsize[g * 3 + 1];
      if (sx > 0 && sy > 0) {
        // A finite plane: is the point over it? (Its frame's x and y axes are near level.)
        const dx = rx - xpos[g * 3];
        const dy = ry - xpos[g * 3 + 1];
        const lx = dx * xmat[g * 9] + dy * xmat[g * 9 + 3];
        const ly = dx * xmat[g * 9 + 1] + dy * xmat[g * 9 + 4];
        if (Math.abs(lx) > sx || Math.abs(ly) > sy) continue;
      }
      // Height of the plane at (x, y), not at its centre: a plane within the level
      // test above can still be a gentle ramp. n.(p - c) = 0 solved for z.
      const nx = xmat[g * 9 + 2], ny = xmat[g * 9 + 5], nz = xmat[g * 9 + 8];
      top = xpos[g * 3 + 2] - (nx * (rx - xpos[g * 3]) + ny * (ry - xpos[g * 3 + 1])) / nz;
    } else {
      const box = geomBox(model, xpos, xmat, g, ctx);
      // The bounding box is a cheap first cut; the shape itself decides.
      if (rx < box[0] || rx > box[3] || ry < box[1] || ry > box[4]) continue;
      top = topAlongVertical(model, xpos, xmat, g, rx, ry, box[5] + 1, box[5]);
    }
    if (top !== null && Number.isFinite(top)) tops.push(top);
  }
  return tops;
}

/**
 * A robot welded to the world (an arm, a hand on a stand): where its base's underside
 * is against the surface under it, and whether anything is drawn to hold it there.
 * The robot is the first body under the world, which is where every generated scene
 * and every Menagerie scene puts it. Pure, like measureSupport.
 *
 * Returns null when there is a floating robot (measureSupport covers it) or no robot
 * body. Otherwise { baseBody, baseLowest, support, gap, mounted }, where mounted means
 * a drawn, non-colliding geom outside the robot (a plinth, a riser, a clamp's post)
 * spans the gap within half a metre of the base.
 */
export function measureFixedBase(model, data) {
  if (floatingRoot(model) || !(model?.nbody > 1)) return null;
  const rootOf = model.body_rootid;
  const parent = model.body_parentid;
  if (!rootOf || !parent || parent[1] !== 0) return null;
  const base = 1;
  const gbody = model.geom_bodyid;
  const ggroup = model.geom_group;
  const xpos = data.geom_xpos;
  const xmat = data.geom_xmat;
  const colliding = collidingGeoms(model);
  const ctx = {};
  let baseLowest = Infinity;
  for (let g = 0; g < model.ngeom; g++) {
    if (gbody[g] !== base || model.geom_type[g] === GEOM_PLANE) continue;
    if (!(colliding[g] || ggroup[g] < 3)) continue;
    const box = geomBox(model, xpos, xmat, g, ctx);
    if (Number.isFinite(box[2]) && box[2] < baseLowest) baseLowest = box[2];
  }
  if (!Number.isFinite(baseLowest)) return null;
  const bx = data.xpos[base * 3];
  const by = data.xpos[base * 3 + 1];
  // What is under the base and not above its underside (a little sunk in is allowed).
  let support = null;
  for (const top of surfaceTopsUnder(model, data, colliding, base, bx, by, ctx)) {
    if (top <= baseLowest + 0.02 && (support === null || top > support)) support = top;
  }
  if (support === null) return { baseBody: base, baseLowest, support: null, gap: null, mounted: false };
  const gap = baseLowest - support;
  // Mounted: drawn, non-colliding geoms near the base whose heights, joined, cover the
  // gap. Joined because a plinth stands on a riser: two geoms, neither spanning it alone.
  const spans = [];
  for (let g = 0; g < model.ngeom; g++) {
    if (rootOf[gbody[g]] === base || colliding[g] || !(ggroup[g] < 3) || model.geom_type[g] === GEOM_PLANE) continue;
    const box = geomBox(model, xpos, xmat, g, ctx);
    if (Math.hypot((box[0] + box[3]) / 2 - bx, (box[1] + box[4]) / 2 - by) > 0.5) continue;
    spans.push([box[2], box[5]]);
  }
  spans.sort((a, b) => a[0] - b[0]);
  let reach = support + 0.005;          // covered from the surface up to here
  for (const [lo, hi] of spans) if (lo <= reach && hi > reach) reach = hi;
  const mounted = reach >= baseLowest - 0.005;
  return { baseBody: base, baseLowest, support, gap, mounted };
}

/**
 * Where the robot meets what is under it, in world coordinates, from the live state.
 * Pure: reads the model and data, writes nothing. The browser harness injects this
 * module into the page as-is, so it must work from any page state.
 *
 * Returns null for a scene with no floating robot. Otherwise:
 *   lowest   lowest point of the robot's collision geometry (exact, mesh vertices)
 *   support  top of the highest other colliding geom under the robot's centre of mass
 *            and below it, or null when there is nothing under it at all
 *   gap      lowest - support (positive: hovering; negative: inside the support)
 *   rootZ, rootQuat   the base body's pose
 */
export function measureSupport(model, data) {
  const root = floatingRoot(model);
  if (!root) return null;
  const xpos = data.geom_xpos;
  const xmat = data.geom_xmat;
  const bxpos = data.xpos;
  const bxquat = data.xquat;
  const gbody = model.geom_bodyid;
  const rootOf = model.body_rootid;
  const gtype = model.geom_type;
  const colliding = collidingGeoms(model);
  const ctx = {};

  const rootZ = bxpos[root.body * 3 + 2];
  // "Under the robot" is under its centre of mass, and a support has to be below that
  // too. Not the base frame: pal_tiago's root is base_footprint, which sits at floor
  // level by ROS convention, so "below the base" excluded its own floor.
  const com = data.subtree_com;
  const rx = com ? com[root.body * 3] : bxpos[root.body * 3];
  const ry = com ? com[root.body * 3 + 1] : bxpos[root.body * 3 + 1];
  const ceiling = com ? com[root.body * 3 + 2] : rootZ;
  const rootQuat = [bxquat[root.body * 4], bxquat[root.body * 4 + 1], bxquat[root.body * 4 + 2], bxquat[root.body * 4 + 3]];

  let lowest = Infinity;
  let lowestDrawn = Infinity;
  let highest = -Infinity;
  const ggroup = model.geom_group;
  for (let g = 0; g < model.ngeom; g++) {
    if (rootOf[gbody[g]] !== root.body || gtype[g] === GEOM_PLANE) continue;
    const isColl = colliding[g] === 1;
    const isDrawn = ggroup[g] < 3;
    if (!isColl && !isDrawn) continue;
    const box = geomBox(model, xpos, xmat, g, ctx);
    if (!Number.isFinite(box[2])) continue;
    if (isColl && box[2] < lowest) lowest = box[2];
    if (isDrawn && box[2] < lowestDrawn) lowestDrawn = box[2];
    if (box[5] > highest) highest = box[5];
  }
  // A robot with no colliding geometry at all can only be measured by what is drawn.
  if (!Number.isFinite(lowest)) lowest = lowestDrawn;
  if (!Number.isFinite(lowest)) return null;

  // Candidate support tops under the robot, then the highest one below its centre of
  // mass. A robot buried past its centre of mass (qpos0 can do that) has nothing below
  // it by that rule, so the fallback is the lowest surface under it that is below the
  // robot's top: the floor it is stuck in, rather than a shelf above it.
  const tops = surfaceTopsUnder(model, data, colliding, root.body, rx, ry, ctx);
  let support = null;
  for (const top of tops) if (top < ceiling && (support === null || top > support)) support = top;
  if (support === null) {
    for (const top of tops) if (top < highest && (support === null || top < support)) support = top;
  }

  return {
    rootBody: root.body,
    rootZ,
    rootQuat,
    lowest,
    lowestDrawn: Number.isFinite(lowestDrawn) ? lowestDrawn : null,
    support,
    gap: support === null ? null : lowest - support,
  };
}

/**
 * Moves a floating robot straight up or down so its lowest collision point rests on
 * what is under it. Writes state only; the model file is never touched.
 *
 *   onlyIfPenetrating  true when the robot was posed (home pose or keyframe): a pose
 *                      that hovers may mean it (a drone's hover keyframe carries the
 *                      thrust to hold it there), so only one that starts inside its
 *                      support is lifted out. With no pose, the robot is at qpos0,
 *                      which nobody chose, so it is put down on its support either way.
 *
 * Returns { moved, before, after } or null when there is nothing to do.
 */
export function snapToSupport(model, sim, { onlyIfPenetrating = false } = {}) {
  const m = measureSupport(model, sim);
  if (!m || m.gap === null) return null;
  const root = floatingRoot(model);
  let shift = 0;
  if (m.gap < -SNAP_PENETRATION) shift = -m.gap;
  else if (!onlyIfPenetrating && Math.abs(m.gap) > SNAP_MIN_GAP) shift = -m.gap;
  if (shift === 0) return null;
  const qpos = sim.qpos;
  qpos[root.qadr + 2] = qpos[root.qadr + 2] + shift;
  sim.forward();
  return { moved: shift, before: m.gap, after: m.gap + shift };
}

// ─── recording and restoring the spawn ──────────────────────────────────────

const STATE_FIELDS = ['qpos', 'qvel', 'act', 'ctrl', 'mocap_pos', 'mocap_quat'];

/** A copy of the state a reset should return to. */
export function captureState(sim) {
  const out = {};
  for (const f of STATE_FIELDS) {
    const v = sim[f];
    out[f] = v && typeof v.length === 'number' ? Float64Array.from(v) : new Float64Array(0);
  }
  return out;
}

/** Writes a captured state back. Sizes must match the live model. */
export function writeState(sim, state) {
  for (const f of STATE_FIELDS) {
    const src = state[f];
    if (!src || !src.length) continue;
    const dst = sim[f];
    if (!dst || dst.length !== src.length) throw new Error(`state ${f} has ${src.length} values; the model has ${dst ? dst.length : 0}`);
    dst.set(src);
  }
  sim.forward();
}

/** The body's z axis in the world, from a w-first quaternion. */
function zAxis(q) {
  const [w, x, y, z] = q;
  return [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)];
}

/**
 * How far the body's up axis turned between two orientations. Tilt only: a robot that
 * turns on the spot while settling (a wheeled base drifting in yaw) has not fallen.
 */
function tiltBetween(a, b) {
  const za = zAxis(a), zb = zAxis(b);
  const dot = za[0] * zb[0] + za[1] * zb[1] + za[2] * zb[2];
  return Math.acos(Math.max(-1, Math.min(1, dot)));
}

/**
 * Settles, unless settling means falling over. A humanoid with torque actuators and
 * no controller collapses within a second or two; settling until it is at rest drew
 * it lying on the floor before anyone had pressed anything. So a settle that drops the
 * base by more than FALL_DROP (or FALL_DROP_FRACTION of its height), beyond the gap it
 * started above its support, or tilts it by more than FALL_TILT is undone, and the robot is shown standing in its
 * home pose — and falls when the simulation runs, which is the honest behaviour.
 */
export function settleOrStand(demo, settleOpts) {
  const model = demo.model;
  const sim = demo.simulation;
  const before = floatingRoot(model) ? measureSupport(model, sim) : null;
  const saved = before ? captureState(sim) : null;
  const clockBefore = demo.simClock ? { steps: demo.simClock.steps, time: demo.simClock.time } : null;
  const settled = settle(demo, settleOpts);
  if (!before || !settled.steps) return { ...settled, unstable: false };

  const after = measureSupport(model, sim);
  // A robot posed above its support lands while settling, and coming down by the gap
  // it started with is landing, not falling over. Only what it drops beyond that
  // counts, against its own height (root above its lowest point).
  const hover = before.gap !== null && before.gap > 0 ? before.gap : 0;
  const height = before.rootZ - before.lowest;
  const drop = before.rootZ - after.rootZ - hover;
  const tilt = tiltBetween(before.rootQuat, after.rootQuat);
  const fell = drop > Math.max(FALL_DROP, FALL_DROP_FRACTION * Math.max(height, 0)) || tilt > FALL_TILT;
  if (!fell) return { ...settled, unstable: false, drop, tilt };

  writeState(sim, saved);
  if (clockBefore && demo.simClock) {
    demo.simClock.steps = clockBefore.steps;
    demo.simClock.time = clockBefore.time;
  }
  return { steps: 0, seconds: 0, atRest: false, unstable: true, drop, tilt };
}

/**
 * A cheap identity for a compiled model. Two robots can be loaded from the same scene
 * path (Python's default scene, the two alternating room folders), so a record kept
 * per path is only trusted for the model it was made with.
 */
export function modelFingerprint(model) {
  if (!model) return '';
  return [model.nq, model.nv, model.nu, model.nbody, model.njnt, model.ngeom].join('/');
}

/**
 * How the last explicit load of `scene` was finished, if it was finished for this same
 * model: what a reload by a route that does not know the robot (E, Reload Env,
 * re-picking a downloaded robot) should repeat. null when there is no such record.
 */
export function recipeFor(demo, scene) {
  const r = demo.homePoses?.get?.(scene);
  if (!r || typeof r !== 'object' || !('fingerprint' in r)) return null;
  return r.fingerprint === modelFingerprint(demo.model) ? r : null;
}

/**
 * The one way a load ends. In order:
 *   1. drop any recording made against the previous model (it would replay into this one)
 *   2. pose: the home pose if one is given (a keyframe was already applied by
 *      _onSceneLoaded when the model has one)
 *   3. snap a floating robot onto its support (see snapToSupport)
 *   4. settle, unless that would mean falling over (see settleOrStand)
 *   5. record the result as demo.spawnState, which Reset returns to, with the clock at
 *      zero: the spawn is the start of the user's time, as it is after a Reset
 *   6. lift a pause that a fault imposed; a pause the user chose stays
 *
 * Snapping and settling are for scenes a library robot leads. A scene someone wrote
 * (uploads, load_scene without a robot) passes snap: false, settle: 0 and starts as
 * written: its first free body may be a ball, and a drop or a pendulum release must
 * start where its author put it (main.js _finishOptions decides).
 *
 * Works on the browser demo and on the Node stand-ins in test/ and tools/, which have
 * only model, simulation and (sometimes) simClock.
 *
 * @param {object} demo
 * @param {object} [opts]
 * @param {object|null} [opts.homePose]   { qpos, ctrl } for the leading slots
 * @param {boolean} [opts.recordHomePose] remember how this load was finished (pose,
 *                                        snap, settle) for this scene path and model,
 *                                        so a reload by another route repeats it
 * @param {object|number} [opts.settle]   settle() options; 0 skips settling
 * @param {boolean} [opts.snap=true]      false where placement already decided the
 *                                        height (rooms are fitted to the robot)
 */
export function finishSceneLoad(demo, opts = {}) {
  const model = demo.model;
  const sim = demo.simulation;
  if (!model || !sim) return null;
  demo.playback = null;

  const homePose = opts.homePose || null;
  if (opts.recordHomePose && demo.homePoses && demo.params?.scene) {
    demo.homePoses.set(demo.params.scene, {
      homePose,
      snap: opts.snap !== false,
      settle: opts.settle === 0 ? 0 : (opts.settle || {}),
      fingerprint: modelFingerprint(model),
    });
  }
  const posed = applyHomePose(demo, homePose) || model.nkey > 0;

  let snapped = null;
  if (opts.snap !== false) {
    try { snapped = snapToSupport(model, sim, { onlyIfPenetrating: posed }); } catch (e) {
      console.warn('[spawnState] could not measure the robot against its support:', e);
    }
  }

  const settled = opts.settle === 0 ? { steps: 0, seconds: 0, atRest: false, unstable: false }
    : settleOrStand(demo, opts.settle);

  let gap = null;
  try { gap = measureSupport(model, sim)?.gap ?? null; } catch (_) { /* reported by sceneHealth */ }
  // Settling advanced the clock; the spawn is time zero, as it is after a Reset.
  demo.simClock?.reset?.(0);
  demo.spawnState = {
    model,
    scene: demo.params?.scene ?? null,
    state: captureState(sim),
    posed,
    snapped,
    settled,
    gap,          // m between the robot and its support at spawn; null for a fixed base
  };

  if (demo.pausedBy === 'fault' && typeof demo.setPaused === 'function') demo.setPaused(false);
  return demo.spawnState;
}

/**
 * Back to the spawn state recorded by the last finishSceneLoad, with the clock at
 * zero. Returns false (and changes nothing) when there is no record for the live model,
 * so the caller can fall back to MuJoCo's own reset.
 */
export function restoreSpawnState(demo) {
  const sim = demo.simulation;
  const spawn = demo.spawnState;
  if (!sim || !spawn || spawn.model !== demo.model) return false;
  try {
    // resetData first, so everything the record does not carry (applied forces,
    // warm-start, plugin state) is cleared rather than inherited.
    demo.simulation.resetData();
    demo.simClock?.reset(0);
    writeState(sim, spawn.state);
    return true;
  } catch (e) {
    console.warn('[spawnState] could not restore the spawn state:', e);
    return false;
  }
}
