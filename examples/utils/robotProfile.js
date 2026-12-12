// examples/utils/robotProfile.js
//
// Measures a robot from its compiled model so it can be placed in an environment
// without anyone having to describe it. This is what makes "any robot, including
// uploads" possible: a hand-written spawn table covers the robots someone thought
// of, and nothing else.
//
// Everything is measured in the robot's own model frame, at its home pose, from
// collision geometry (contype|conaffinity != 0) — that is what will touch the room.
// The frame is the one the composed scene keeps as world (the room is moved around
// the robot, never the robot), so these numbers stay true after composition.
//
//   baseType     'fixed'    no world-attached body has a joint (arms, hands)
//                'floating' a world-attached body has a free joint (Stretch, quadrupeds)
//                'planar'   a world-attached body slides horizontally on joints
//                           (mobile bases built from slide+hinge, e.g. tidybot)
//   boxes        world AABB of every collision geom: [xmin,ymin,zmin,xmax,ymax,zmax]
//   rootZMin     lowest point of the base (bodies welded to the root). For a fixed
//                robot this is what rests on a table.
//   zMin         lowest collision point overall. For a floating robot this is what
//                rests on the floor.
//   baseRadius   horizontal radius of the base about baseCenter
//   reach        farthest horizontal distance any leaf body gets from baseCenter over
//                256 seeded random joint configurations
//   manipDir     heading (radians, model frame) the robot works toward: the side its
//                reach is longest on when that is lopsided (Stretch's arm), else the
//                direction of its end effector at home (arms), else +x.
//
// Needs geom_aabb and mj_kinematics, which the official @mujoco/mujoco build has and
// the vendored 3.3.2 build does not (measured: both undefined there), so profiling —
// and therefore environments — is unavailable on ?mj=legacy.

// 3: the probe carries the scene wrapper's compiler and options
// 4: geoms that collide only through the scene's <pair>s count as collision geometry
// 5: a pack's home pose can come from a file its entry includes (aloha, measured at
//    qpos0 until then)
export const PROFILE_VERSION = 5;

const JNT_FREE = 0;
const JNT_SLIDE = 2;
const JNT_HINGE = 3;
const GEOM_PLANE = 0;

export class ProfileUnsupportedError extends Error {
  constructor(message) {
    super(message);
    this.code = 'ENVIRONMENTS_UNSUPPORTED';
  }
}

/** Small seeded PRNG so a profile is reproducible run to run (tests, parity fixtures). */
function mulberry32(seed) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const round = (v, d = 5) => Math.round(v * 10 ** d) / 10 ** d;

const GEOM_SPHERE = 2;
const GEOM_CAPSULE = 3;
const GEOM_ELLIPSOID = 4;
const GEOM_CYLINDER = 5;
const GEOM_BOX = 6;
const GEOM_MESH = 7;

/**
 * Exact world AABB of geom g: from the primitive's own shape, or from every vertex
 * of a mesh. The box from geom_aabb is the mesh's box in its own (principal-axis)
 * frame, and rotating that into the world inflates it — measured on Panda's link0,
 * whose base it put 7.7 cm below the real one, so the arm floated above the table.
 *
 * `ctx` caches the model arrays across calls: on the official build every field
 * read is a fresh view, and mesh_vert is ~1.2 M floats for Panda.
 */
export function geomBox(model, xpos, xmat, g, ctx = {}) {
  const type = (ctx.type ??= model.geom_type)[g];
  const size = (ctx.size ??= model.geom_size);
  const p0 = xpos[g * 3], p1 = xpos[g * 3 + 1], p2 = xpos[g * 3 + 2];
  const R = (i, j) => xmat[g * 9 + i * 3 + j];
  const s = [size[g * 3], size[g * 3 + 1], size[g * 3 + 2]];
  let ext = null;
  switch (type) {
    case GEOM_SPHERE: ext = [s[0], s[0], s[0]]; break;
    case GEOM_CAPSULE: ext = [0, 1, 2].map((i) => Math.abs(R(i, 2)) * s[1] + s[0]); break;
    case GEOM_CYLINDER:
      ext = [0, 1, 2].map((i) => Math.abs(R(i, 2)) * s[1] + s[0] * Math.sqrt(Math.max(0, 1 - R(i, 2) ** 2)));
      break;
    case GEOM_ELLIPSOID:
      ext = [0, 1, 2].map((i) => Math.hypot(R(i, 0) * s[0], R(i, 1) * s[1], R(i, 2) * s[2]));
      break;
    case GEOM_BOX:
      ext = [0, 1, 2].map((i) => Math.abs(R(i, 0)) * s[0] + Math.abs(R(i, 1)) * s[1] + Math.abs(R(i, 2)) * s[2]);
      break;
    case GEOM_MESH: {
      const mesh = (ctx.dataid ??= model.geom_dataid)[g];
      const verts = (ctx.vert ??= model.mesh_vert);
      if (mesh < 0 || !verts) break;
      const adr = (ctx.vertadr ??= model.mesh_vertadr)[mesh];
      const num = (ctx.vertnum ??= model.mesh_vertnum)[mesh];
      if (!(num > 0)) break;
      const out = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
      for (let k = adr; k < adr + num; k++) {
        const v0 = verts[k * 3], v1 = verts[k * 3 + 1], v2 = verts[k * 3 + 2];
        const w0 = p0 + R(0, 0) * v0 + R(0, 1) * v1 + R(0, 2) * v2;
        const w1 = p1 + R(1, 0) * v0 + R(1, 1) * v1 + R(1, 2) * v2;
        const w2 = p2 + R(2, 0) * v0 + R(2, 1) * v1 + R(2, 2) * v2;
        if (w0 < out[0]) out[0] = w0; if (w0 > out[3]) out[3] = w0;
        if (w1 < out[1]) out[1] = w1; if (w1 > out[4]) out[4] = w1;
        if (w2 < out[2]) out[2] = w2; if (w2 > out[5]) out[5] = w2;
      }
      return out;
    }
    default: break;
  }
  if (!ext) return geomWorldBox((ctx.aabb ??= model.geom_aabb), xpos, xmat, g);
  return [p0 - ext[0], p1 - ext[1], p2 - ext[2], p0 + ext[0], p1 + ext[1], p2 + ext[2]];
}

/** World AABB of geom g from its local AABB, xpos and row-major xmat (conservative). */
export function geomWorldBox(aabb, xpos, xmat, g) {
  const c = [aabb[g * 6], aabb[g * 6 + 1], aabb[g * 6 + 2]];
  const h = [aabb[g * 6 + 3], aabb[g * 6 + 4], aabb[g * 6 + 5]];
  const out = new Array(6);
  for (let i = 0; i < 3; i++) {
    let center = xpos[g * 3 + i];
    let half = 0;
    for (let j = 0; j < 3; j++) {
      const r = xmat[g * 9 + i * 3 + j];
      center += r * c[j];
      half += Math.abs(r) * h[j];
    }
    out[i] = center - half;
    out[i + 3] = center + half;
  }
  return out;
}

export function boxRadiusAbout(box, cx, cy) {
  let r = 0;
  for (const x of [box[0], box[3]]) {
    for (const y of [box[1], box[4]]) r = Math.max(r, Math.hypot(x - cx, y - cy));
  }
  return r;
}

/**
 * @param {object} model   Compiled (shim-decorated) model of the robot alone.
 * @param {object} sim     Simulation for that model, home pose already applied and
 *                         forward()ed. Its qpos is restored before returning.
 * @param {object} [opts]  { samples = 256, seed = 1 }
 */
export function measureRobotProfile(model, sim, opts = {}) {
  // contactGeoms: geom ids that collide only through <pair>s the probe does not carry.
  const { samples = 256, seed = 1, contactGeoms = null } = opts;
  if (!model || !model.geom_aabb || typeof sim?.kinematics !== 'function') {
    throw new ProfileUnsupportedError(
      'Environments need the default physics build: this one does not expose the geometry '
      + 'bounds and kinematics used to place a robot. Remove ?mj=legacy from the address.');
  }

  const nbody = model.nbody;
  const parent = model.body_parentid;
  const jntnum = model.body_jntnum;
  const jntadr = model.body_jntadr;
  const jntType = model.jnt_type;
  const jntAxis = model.jnt_axis;
  const weld = model.body_weldid;

  // ── base type ────────────────────────────────────────────────────────────
  const roots = [];
  for (let b = 1; b < nbody; b++) if (parent[b] === 0) roots.push(b);
  const rootJointTypes = (b) => {
    const out = [];
    for (let k = 0; k < jntnum[b]; k++) out.push(jntadr[b] + k);
    return out;
  };
  let baseType = 'fixed';
  let floatingRoot = -1;
  for (const b of roots) {
    for (const j of rootJointTypes(b)) {
      if (jntType[j] === JNT_FREE) { baseType = 'floating'; floatingRoot = b; }
    }
  }
  if (baseType === 'fixed') {
    for (const b of roots) {
      for (const j of rootJointTypes(b)) {
        // A slide along a horizontal axis is a base that drives. A hinge or a vertical
        // slide on the root is an arm whose first joint is in its base link.
        if (jntType[j] === JNT_SLIDE && Math.abs(jntAxis[j * 3 + 2]) < 0.5) baseType = 'planar';
      }
    }
  }

  // ── geometry at home ─────────────────────────────────────────────────────
  sim.forward();
  const gxpos = sim.geom_xpos;
  const gxmat = sim.geom_xmat;
  const gbody = model.geom_bodyid;
  const gtype = model.geom_type;
  const ggroup = model.geom_group;
  const contype = model.geom_contype;
  const conaff = model.geom_conaffinity;
  const ctx = {};

  const baseWeld = new Set();
  if (baseType === 'fixed') baseWeld.add(0);          // fixed bases are welded to the world
  else for (const b of roots) baseWeld.add(weld[b]);

  const boxes = [];          // collision geometry: what can touch the room
  const baseColl = [];       // collision geometry of the base
  const baseVis = [];        // drawn geometry of the base
  const allBoxes = [];
  for (let g = 0; g < model.ngeom; g++) {
    if (gtype[g] === GEOM_PLANE) continue;            // a floor in the robot file is not the robot
    const collides = (contype[g] | conaff[g]) !== 0 || !!(contactGeoms && contactGeoms.has(g));
    const drawn = !ggroup || ggroup[g] < 3;
    if (!collides && !drawn) continue;
    const box = geomBox(model, gxpos, gxmat, g, ctx);
    if (!box.every(Number.isFinite)) continue;
    allBoxes.push(box);
    if (collides) boxes.push(box);
    if (baseWeld.has(weld[gbody[g]])) (collides ? baseColl : baseVis).push(box);
  }
  // The base is what stands on a table. UR5e and SO-101 give theirs no collision
  // geometry at all (measured), and falling back to the whole robot made their
  // "base" the entire arm — wider than any desk. So: collision geometry of the
  // base, else its drawn geometry, else a small stub at the origin.
  let baseBoxes = baseColl.length ? baseColl : baseVis;
  // Some models (cameras, purely visual uploads) collide with nothing; use what is
  // drawn rather than profiling an empty robot.
  if (!boxes.length) boxes.push(...allBoxes);
  if (!boxes.length) boxes.push([-0.02, -0.02, 0, 0.02, 0.02, 0.04]);
  if (!baseBoxes.length) baseBoxes = [[-0.03, -0.03, 0, 0.03, 0.03, 0.02]];

  const bounds = [Infinity, Infinity, Infinity, -Infinity, -Infinity, -Infinity];
  for (const b of boxes) for (let i = 0; i < 3; i++) {
    bounds[i] = Math.min(bounds[i], b[i]);
    bounds[i + 3] = Math.max(bounds[i + 3], b[i + 3]);
  }
  const zMin = bounds[2];
  const rootZMin = Math.min(...baseBoxes.map((b) => b[2]));

  const xpos = sim.xpos;
  const baseCenter = floatingRoot > 0 || baseType === 'planar'
    ? [xpos[(floatingRoot > 0 ? floatingRoot : roots[0]) * 3], xpos[(floatingRoot > 0 ? floatingRoot : roots[0]) * 3 + 1]]
    : [0, 0];
  const baseRadius = Math.max(0.02, ...baseBoxes.map((b) => boxRadiusAbout(b, baseCenter[0], baseCenter[1])));
  const footprintRadius = Math.max(baseRadius, ...boxes.map((b) => boxRadiusAbout(b, baseCenter[0], baseCenter[1])));

  // ── reach ────────────────────────────────────────────────────────────────
  const hasChild = new Uint8Array(nbody);
  const depth = new Int32Array(nbody);
  for (let b = 1; b < nbody; b++) {
    hasChild[parent[b]] = 1;
    depth[b] = depth[parent[b]] + 1;
  }
  const leaves = [];
  for (let b = 1; b < nbody; b++) if (!hasChild[b]) leaves.push(b);

  const rootSet = new Set(roots);
  const limited = model.jnt_limited;
  const range = model.jnt_range;
  const qposadr = model.jnt_qposadr;
  const jntBody = model.jnt_bodyid;
  const sampled = [];
  for (let j = 0; j < model.njnt; j++) {
    const t = jntType[j];
    if (t !== JNT_HINGE && t !== JNT_SLIDE) continue;
    if (rootSet.has(jntBody[j]) && baseType !== 'fixed') continue;   // base motion is not reach
    const lim = limited && limited[j];
    let lo = lim ? range[j * 2] : (t === JNT_HINGE ? -Math.PI : -0.2);
    let hi = lim ? range[j * 2 + 1] : (t === JNT_HINGE ? Math.PI : 0.2);
    if (!(hi > lo)) { lo = hi = range[j * 2] || 0; }
    sampled.push({ adr: qposadr[j], lo, hi });
  }

  const home = Float64Array.from(sim.qpos);
  const rand = mulberry32(seed);
  const BINS = 8;
  const binReach = new Array(BINS).fill(0);
  const binBest = new Array(BINS).fill(null);
  let reach = 0;
  let reachHeight = -Infinity;
  const measure = () => {
    for (const b of leaves) {
      const dx = xpos[b * 3] - baseCenter[0];
      const dy = xpos[b * 3 + 1] - baseCenter[1];
      const d = Math.hypot(dx, dy);
      const ang = Math.atan2(dy, dx);
      const k = ((Math.floor(((ang + Math.PI) / (2 * Math.PI)) * BINS) % BINS) + BINS) % BINS;
      if (d > binReach[k]) { binReach[k] = d; binBest[k] = ang; }
      if (d > reach) reach = d;
      if (xpos[b * 3 + 2] > reachHeight) reachHeight = xpos[b * 3 + 2];
    }
  };
  try {
    sim.kinematics();
    measure();                                         // home counts as a sample
    for (let s = 0; s < samples && sampled.length; s++) {
      const q = sim.qpos;
      for (const { adr, lo, hi } of sampled) q[adr] = lo + (hi - lo) * rand();
      sim.kinematics();
      measure();
    }
  } finally {
    sim.qpos.set(home);
    sim.forward();
  }

  // ── which way it works ───────────────────────────────────────────────────
  const sortedBins = binReach.slice().sort((a, b) => a - b);
  const median = (sortedBins[BINS / 2 - 1] + sortedBins[BINS / 2]) / 2;
  const maxBin = binReach.indexOf(Math.max(...binReach));
  const asymmetric = reach > 0.05 && binReach[maxBin] > 1.25 * Math.max(median, 1e-6);

  // The deepest leaf at home is the end effector for any serial arm.
  let tip = -1;
  for (const b of leaves) {
    if (tip < 0 || depth[b] > depth[tip]
      || (depth[b] === depth[tip]
        && Math.hypot(xpos[b * 3] - baseCenter[0], xpos[b * 3 + 1] - baseCenter[1])
         > Math.hypot(xpos[tip * 3] - baseCenter[0], xpos[tip * 3 + 1] - baseCenter[1]))) tip = b;
  }
  let manipDir = 0;
  let manipSource = 'default +x';
  if (asymmetric) {
    manipDir = binBest[maxBin];
    manipSource = 'longest reach';
  } else if (baseType === 'fixed' && tip > 0) {
    const dx = xpos[tip * 3] - baseCenter[0];
    const dy = xpos[tip * 3 + 1] - baseCenter[1];
    if (Math.hypot(dx, dy) >= 0.05) { manipDir = Math.atan2(dy, dx); manipSource = 'end effector at home'; }
  }

  return {
    version: PROFILE_VERSION,
    baseType,
    nq: model.nq,
    nu: model.nu,
    nbody,
    boxes: boxes.map((b) => b.map((v) => round(v))),
    baseBoxes: baseBoxes.map((b) => b.map((v) => round(v))),
    bounds: bounds.map((v) => round(v)),
    zMin: round(zMin),
    rootZMin: round(rootZMin),
    height: round(bounds[5]),
    baseCenter: baseCenter.map((v) => round(v)),
    baseRadius: round(baseRadius),
    footprintRadius: round(footprintRadius),
    reach: round(Math.max(reach, baseRadius)),
    reachHeight: round(Number.isFinite(reachHeight) ? reachHeight : bounds[5]),
    asymmetric,
    manipDir: round(manipDir),
    manipSource,
  };
}
