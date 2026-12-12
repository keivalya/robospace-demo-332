// examples/utils/visualizers.js
//
// Teaching overlays drawn from MjData, and the reads behind Python's contacts() and
// energy():
//   contacts    every contact the solver uses, as a dot, with an arrow for the force
//   com         each moving body tree's centre of mass; for one that stands on its own
//               (a free joint), a line down to the point under it on whatever it stands
//               on (balance is that point inside the feet). A bolted arm gets no line.
//   joint_axes  every hinge and slide joint's axis, at its anchor
//   frames      each robot body's frame, x red, y green, z blue
//
// Screen only. Every overlay object is on three.js layer OVERLAY_LAYER, which the main
// camera enables. CameraViewer's camera, which draws the picture-in-picture and every
// capture a policy sees (camera_image(), the VLA loop), keeps three's default layer 0
// alone, so a capture is the same bytes with the overlays on or off (docs/rendering.md,
// "Policy captures"). Raycasts default to layer 0 as well, so dragging never grabs an
// arrow.
//
// The reads return MuJoCo's own Z-up metres, like body_pos, and newtons. Drawing
// swizzles to three.js Y-up the way mujocoUtils.getPosition does.
//
// Room and prop bodies (environments) are told apart by name: a room's bodies are
// named rs_env_*, and a prop's geom uses an rs_env_prop_* material (environmentComposer
// enforces both). Centres of mass and frames are drawn for the robot alone; contacts and
// joint axes for everything, so the kitchen drawer's slide shows too.

import { readNames } from '../mujocoUtils.js';

export const OVERLAY_LAYER = 1;
export const VISUALIZERS = Object.freeze(['contacts', 'com', 'joint_axes', 'frames']);

const MJ_JNT_FREE = 0;
const MJ_JNT_SLIDE = 2;
const MJ_JNT_HINGE = 3;
const ENV_PREFIX = 'rs_env_';
const RAY_HOPS = 12;           // own geoms a centre-of-mass ray may pass through

function contactAt(sim, i) {
  const list = sim.contact;
  if (!list) return null;
  return typeof list.get === 'function' ? list.get(i) : list[i];
}

function rawData(sim) {
  return typeof sim?.state === 'function' ? sim.state() : sim;
}

/**
 * 1 for each body that belongs to a room or a prop, 0 for the robot (and for the world,
 * which is neither and is never drawn).
 */
export function environmentBodies(model) {
  const nb = model.nbody | 0;
  const env = new Uint8Array(nb);
  if (nb === 0) return env;
  const names = readNames(model, model.name_bodyadr, nb, 'body');
  for (let b = 1; b < nb; b++) if (names[b].startsWith(ENV_PREFIX)) env[b] = 1;
  if (model.nmat > 0 && model.geom_matid) {
    const mats = readNames(model, model.name_matadr, model.nmat, 'material');
    for (let g = 0; g < model.ngeom; g++) {
      const m = model.geom_matid[g];
      const b = model.geom_bodyid[g];
      if (b > 0 && m >= 0 && mats[m].startsWith(ENV_PREFIX)) env[b] = 1;
    }
  }
  // A body inside a room body is part of the room. Parents come before children.
  for (let b = 1; b < nb; b++) {
    const p = model.body_parentid[b];
    if (p > 0 && env[p]) env[b] = 1;
  }
  return env;
}

/** The robot's bodies: everything except the world and the room. */
export function robotBodyList(model, env = environmentBodies(model)) {
  const out = [];
  for (let b = 1; b < model.nbody; b++) if (!env[b]) out.push(b);
  return out;
}

/**
 * The contacts the solver is using this step (MuJoCo lists near misses inside a margin
 * too; those carry no force and are left out).
 *
 * Each: geom1, geom2, body1, body2 (ids; -1 for a flex), pos, normal (from geom1 towards
 * geom2), dist (negative when overlapping), and, when this build can say (the default
 * engine), normal_force and force: the force geom1 exerts on geom2, in world axes,
 * normal and friction together. force is null on a build without mj_contactForce.
 */
export function readContacts(mujoco, model, sim, { max = 1000 } = {}) {
  const out = [];
  const ncon = sim?.ncon | 0;
  if (!(ncon > 0)) return out;
  const raw = rawData(sim);
  const canForce = typeof mujoco?.mj_contactForce === 'function' && typeof mujoco?.DoubleBuffer === 'function';
  const buf = canForce ? new mujoco.DoubleBuffer(6) : null;
  try {
    for (let i = 0; i < ncon && out.length < max; i++) {
      const c = contactAt(sim, i);
      if (!c || !(c.efc_address >= 0)) continue;
      const p = c.pos, fr = c.frame;
      let local = null;
      if (buf) {
        mujoco.mj_contactForce(model, raw, i, buf);
        const v = buf.GetView();
        local = [v[0], v[1], v[2]];
      }
      const g1 = c.geom1, g2 = c.geom2;
      out.push({
        geom1: g1, geom2: g2,
        body1: g1 >= 0 ? model.geom_bodyid[g1] : -1,
        body2: g2 >= 0 ? model.geom_bodyid[g2] : -1,
        pos: [p[0], p[1], p[2]],
        normal: [fr[0], fr[1], fr[2]],
        dist: c.dist,
        normal_force: local ? local[0] : null,
        // The contact frame's rows are the normal and the two tangents.
        force: local ? [0, 1, 2].map((k) => local[0] * fr[k] + local[1] * fr[3 + k] + local[2] * fr[6 + k]) : null,
      });
    }
  } finally {
    try { buf?.delete?.(); } catch (_) { /* freed */ }
  }
  return out;
}

/**
 * Casts straight down from `from`, passing through any geom of the tree rooted at
 * `root` (a robot's centre of mass is usually inside the robot). Returns the first
 * point on anything else, or null when nothing is below or this build has no mj_ray.
 */
export function pointBelow(mujoco, model, sim, from, root) {
  if (typeof mujoco?.mj_ray !== 'function' || typeof mujoco?.IntBuffer !== 'function') return null;
  const raw = rawData(sim);
  const gid = new mujoco.IntBuffer(1);
  const nrm = new mujoco.DoubleBuffer(3);
  try {
    let z = from[2];
    for (let hop = 0; hop < RAY_HOPS; hop++) {
      const dist = mujoco.mj_ray(model, raw, [from[0], from[1], z], [0, 0, -1], null, true, -1, gid, nrm);
      const g = gid.GetView()[0];
      if (g < 0 || !(dist >= 0)) return null;
      const hitZ = z - dist;
      if (model.body_rootid[model.geom_bodyid[g]] !== root || model.geom_bodyid[g] === 0) return [from[0], from[1], hitZ];
      z = hitZ - 1e-6;        // through the robot's own geom and on down
    }
    return null;
  } finally {
    try { gid.delete(); nrm.delete(); } catch (_) { /* freed */ }
  }
}

/**
 * The centre of mass of each moving body tree that is not room or prop: a free robot,
 * or a fixed arm with its base. Each: body (the tree's top body), name, mass (kg), com,
 * free (whether the tree stands on its own, by a free joint at its top), and below, the
 * point straight under the centre of mass on what it stands on. below is null for a
 * tree that is bolted down, where balance means nothing, and when nothing is under it.
 */
export function readCenters(mujoco, model, sim, env = environmentBodies(model), { below = true } = {}) {
  const nb = model.nbody | 0;
  const root = model.body_rootid;
  const moving = new Uint8Array(nb);
  for (let b = 1; b < nb; b++) if (model.body_dofnum[b] > 0) moving[root[b]] = 1;
  const free = new Uint8Array(nb);
  for (let j = 0; j < model.njnt; j++) if (model.jnt_type[j] === MJ_JNT_FREE) free[model.jnt_bodyid[j]] = 1;
  const names = readNames(model, model.name_bodyadr, nb, 'body');
  const com = sim.subtree_com;
  const out = [];
  for (let r = 1; r < nb; r++) {
    if (root[r] !== r || !moving[r] || env[r]) continue;
    const mass = model.body_subtreemass[r];
    if (!(mass > 0)) continue;
    const c = [com[3 * r], com[3 * r + 1], com[3 * r + 2]];
    const isFree = free[r] === 1;
    out.push({ body: r, name: names[r], mass, com: c, free: isFree, below: below && isFree ? pointBelow(mujoco, model, sim, c, r) : null });
  }
  return out;
}

/** Each hinge and slide joint: joint id, name, type, anchor and unit axis, world frame. */
export function readJointAxes(model, sim) {
  const out = [];
  const names = readNames(model, model.name_jntadr, model.njnt, 'joint');
  const a = sim.xanchor, x = sim.xaxis;
  for (let j = 0; j < model.njnt; j++) {
    const t = model.jnt_type[j];
    if (t !== MJ_JNT_HINGE && t !== MJ_JNT_SLIDE) continue;
    out.push({
      joint: j, name: names[j], type: t === MJ_JNT_HINGE ? 'hinge' : 'slide',
      anchor: [a[3 * j], a[3 * j + 1], a[3 * j + 2]],
      axis: [x[3 * j], x[3 * j + 1], x[3 * j + 2]],
    });
  }
  return out;
}

/** Each robot body's frame: body id, position and its rotation matrix, row-major. */
export function readFrames(model, sim, env = environmentBodies(model)) {
  const out = [];
  const p = sim.xpos, m = sim.xmat;
  for (const b of robotBodyList(model, env)) {
    out.push({ body: b, pos: [p[3 * b], p[3 * b + 1], p[3 * b + 2]], xmat: Array.from(m.subarray ? m.subarray(9 * b, 9 * b + 9) : m.slice(9 * b, 9 * b + 9)) });
  }
  return out;
}

/**
 * Mechanical energy now, in joules: potential (gravity, and springs) and kinetic.
 * Runs mj_forward first, so both terms describe the current qpos and qvel. That writes
 * only derived quantities: measured on 2026-12-12, 1500 steps with mj_forward and the
 * energy calls interleaved every 7th step end bit-identical to the same steps without
 * them, under both friction cones (test/visualizers.test.mjs repeats it).
 */
export function readEnergy(mujoco, model, sim) {
  if (typeof mujoco?.mj_energyPos !== 'function' || typeof mujoco?.mj_energyVel !== 'function') return null;
  const raw = rawData(sim);
  mujoco.mj_forward(model, raw);
  mujoco.mj_energyPos(model, raw);
  mujoco.mj_energyVel(model, raw);
  const e = sim.energy;
  return { potential: e[0], kinetic: e[1], total: e[0] + e[1] };
}

/**
 * Sizes for drawing: `size`, the robot's extent in metres (body origins and geom bounding
 * spheres, clamped to 0.1..3), and `weight`, the robot's weight in newtons, so a force
 * equal to the robot's weight draws as an arrow half the robot's size.
 */
export function overlayScale(model, sim, env = environmentBodies(model)) {
  const bodies = robotBodyList(model, env);
  const isRobot = new Uint8Array(model.nbody);
  for (const b of bodies) isRobot[b] = 1;
  const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
  const grow = (x, y, z, r) => {
    const v = [x, y, z];
    for (let k = 0; k < 3; k++) { lo[k] = Math.min(lo[k], v[k] - r); hi[k] = Math.max(hi[k], v[k] + r); }
  };
  for (const b of bodies) grow(sim.xpos[3 * b], sim.xpos[3 * b + 1], sim.xpos[3 * b + 2], 0);
  for (let g = 0; g < model.ngeom; g++) {
    if (!isRobot[model.geom_bodyid[g]]) continue;
    const r = Math.min(model.geom_rbound[g] || 0, 1);
    grow(sim.geom_xpos[3 * g], sim.geom_xpos[3 * g + 1], sim.geom_xpos[3 * g + 2], r);
  }
  const diag = Number.isFinite(lo[0]) ? Math.hypot(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) : 0.5;
  let mass = 0;
  for (const b of bodies) mass += model.body_mass[b] || 0;
  const gv = model.opt?.gravity;
  const g = gv ? Math.hypot(gv[0], gv[1], gv[2]) : 9.81;
  return { size: Math.min(3, Math.max(0.1, diag)), weight: Math.max(1e-6, mass * (g || 9.81)), mass };
}

/** Validates a change of overlays: known names, booleans only. Returns the new state. */
export function mergeVisualizerFlags(current, changes) {
  const next = { ...current };
  for (const [k, v] of Object.entries(changes || {})) {
    if (!VISUALIZERS.includes(k)) throw new Error(`Unknown visualizer "${k}". Use ${VISUALIZERS.join(', ')}.`);
    if (v === null || v === undefined) continue;
    if (typeof v !== 'boolean') throw new Error(`${k} must be True or False (got ${JSON.stringify(v)}).`);
    next[k] = v;
  }
  return next;
}

// ─── drawing ────────────────────────────────────────────────────────────────────

const COLORS = {
  contact: 0xff3b30, force: 0xff9f0a, com: 0xffd60a, comLine: 0xffd60a,
  hinge: 0x30d158, slide: 0x64d2ff,
};

/** A growable InstancedMesh: its capacity doubles when a frame needs more. */
class InstancePool {
  constructor(THREE, group, geometry, material, name) {
    Object.assign(this, { THREE, group, geometry, material, name });
    this.mesh = null;
    this.capacity = 0;
    this.ensure(16);
  }

  ensure(n) {
    if (n <= this.capacity) return;
    const cap = Math.max(16, 2 ** Math.ceil(Math.log2(n)));
    if (this.mesh) { this.group.remove(this.mesh); this.mesh.dispose?.(); }
    const mesh = new this.THREE.InstancedMesh(this.geometry, this.material, cap);
    mesh.name = this.name;
    prepare(mesh);
    mesh.count = 0;
    this.group.add(mesh);
    this.mesh = mesh;
    this.capacity = cap;
  }

  dispose() {
    if (this.mesh) { this.group.remove(this.mesh); this.mesh.dispose?.(); }
    this.mesh = null;
  }
}

/** Overlay-only: its own layer, never culled, never picked, drawn over the scene. */
function prepare(obj) {
  obj.layers.set(OVERLAY_LAYER);
  obj.frustumCulled = false;
  obj.renderOrder = 1000;
  obj.castShadow = false;
  obj.receiveShadow = false;
  obj.raycast = () => {};
  obj.userData.rsOverlay = true;
  return obj;
}

function overlayMaterial(THREE, color, opts = {}) {
  return new THREE.MeshBasicMaterial({
    color, depthTest: false, depthWrite: false, transparent: true, opacity: 0.92,
    toneMapped: false, fog: false, ...opts,
  });
}

/** MuJoCo Z-up to three.js Y-up, as mujocoUtils.getPosition does. */
function toThree(v, target) { return target.set(v[0], v[2], -v[1]); }

export class Visualizers {
  /**
   * @param THREE   the three.js module (injected, so tests can pass the real one)
   * @param scene   the scene the overlay group joins
   * @param camera  the screen camera: it alone is given the overlay layer
   */
  constructor(THREE, scene, camera, { mujoco = null } = {}) {
    this.THREE = THREE;
    this.mujoco = mujoco;
    this.flags = Object.fromEntries(VISUALIZERS.map((k) => [k, false]));
    this.listeners = new Set();
    this.env = null;
    this.scale = { size: 0.5, weight: 1, mass: 0 };
    this.last = { contacts: 0, centers: 0, axes: 0, frames: 0 };

    const group = new THREE.Group();
    group.name = 'RoboSpace Overlays';
    prepare(group);
    group.visible = false;
    this.group = group;
    scene.add(group);
    camera?.layers?.enable(OVERLAY_LAYER);

    const sphere = new THREE.SphereGeometry(1, 12, 8);
    const shaft = new THREE.CylinderGeometry(1, 1, 1, 10);
    shaft.translate(0, 0.5, 0);           // base at the origin, pointing +Y
    const head = new THREE.ConeGeometry(1, 1, 12);
    head.translate(0, 0.5, 0);
    const disc = new THREE.CylinderGeometry(1, 1, 0.04, 24);
    this._geometries = [sphere, shaft, head, disc];

    const m = (c) => overlayMaterial(THREE, c);
    this._materials = {
      contact: m(COLORS.contact), force: m(COLORS.force), com: m(COLORS.com),
      hinge: m(COLORS.hinge), slide: m(COLORS.slide),
    };
    const pool = (geo, mat, name) => new InstancePool(THREE, group, geo, mat, name);
    this.pools = {
      contactDots: pool(sphere, this._materials.contact, 'overlay contacts'),
      forceShafts: pool(shaft, this._materials.force, 'overlay force shafts'),
      forceHeads: pool(head, this._materials.force, 'overlay force heads'),
      comDots: pool(sphere, this._materials.com, 'overlay com'),
      comFeet: pool(disc, this._materials.com, 'overlay com below'),
      hingeShafts: pool(shaft, this._materials.hinge, 'overlay hinge shafts'),
      hingeHeads: pool(head, this._materials.hinge, 'overlay hinge heads'),
      slideShafts: pool(shaft, this._materials.slide, 'overlay slide shafts'),
      slideHeads: pool(head, this._materials.slide, 'overlay slide heads'),
    };

    // Lines: body frames (three per body, coloured per vertex) and the drop from each
    // centre of mass to the point under it.
    const lineMat = new THREE.LineBasicMaterial({ vertexColors: true, depthTest: false, depthWrite: false, transparent: true, toneMapped: false, fog: false });
    this._lineMat = lineMat;
    this.frameLines = prepare(new THREE.LineSegments(new THREE.BufferGeometry(), lineMat));
    this.frameLines.name = 'overlay frames';
    this.comLines = prepare(new THREE.LineSegments(new THREE.BufferGeometry(), lineMat));
    this.comLines.name = 'overlay com lines';
    group.add(this.frameLines, this.comLines);

    this._m4 = new THREE.Matrix4();
    this._q = new THREE.Quaternion();
    this._v = new THREE.Vector3();
    this._w = new THREE.Vector3();
    this._s = new THREE.Vector3();
    this._up = new THREE.Vector3(0, 1, 0);
  }

  get state() { return { ...this.flags }; }

  /** Turns overlays on or off by name; validated first, so a mistake changes nothing. */
  set(changes) {
    this.flags = mergeVisualizerFlags(this.flags, changes);
    this.group.visible = VISUALIZERS.some((k) => this.flags[k]);
    for (const fn of this.listeners) { try { fn(this.state); } catch (_) { /* a UI listener */ } }
    return this.state;
  }

  onChange(fn) { this.listeners.add(fn); return () => this.listeners.delete(fn); }

  /** A new model: which bodies are the room, and how big to draw. */
  onSceneLoaded(model, sim) {
    if (!model || !sim) { this.env = null; return; }
    this.env = environmentBodies(model);
    this.scale = overlayScale(model, sim, this.env);
  }

  /** Redraws from the simulation's current state. Cheap when every overlay is off. */
  update(model, sim) {
    if (!this.group.visible || !model || !sim) return;
    if (!this.env || this.env.length !== model.nbody) this.onSceneLoaded(model, sim);
    const size = this.scale.size;
    const f = this.flags;

    // Contacts: a dot at each point, and an arrow for the force on geom2.
    const contacts = f.contacts ? readContacts(this.mujoco, model, sim) : [];
    const dot = size * 0.012;
    this._fill(this.pools.contactDots, contacts.length, (i) => this._sphereAt(contacts[i].pos, dot));
    const arrows = contacts.filter((c) => c.force && Math.hypot(...c.force) > 1e-9);
    const perNewton = (0.5 * size) / this.scale.weight;
    this._arrows(this.pools.forceShafts, this.pools.forceHeads, arrows.map((c) => {
      const mag = Math.hypot(...c.force);
      return { from: c.pos, dir: c.force.map((v) => v / mag), length: Math.min(1.5 * size, Math.max(dot * 3, mag * perNewton)), radius: size * 0.005 };
    }));

    // Centres of mass.
    const centers = f.com ? readCenters(this.mujoco, model, sim, this.env) : [];
    const comR = size * 0.025;
    this._fill(this.pools.comDots, centers.length, (i) => this._sphereAt(centers[i].com, comR));
    const feet = centers.filter((c) => c.below);
    this._fill(this.pools.comFeet, feet.length, (i) => {
      toThree(feet[i].below, this._v);
      this._v.y += 0.001;
      return this._m4.compose(this._v, this._q.identity(), this._s.set(comR * 1.4, 1, comR * 1.4));
    });
    this._lines(this.comLines, feet.map((c) => [c.com, c.below, COLORS.comLine]));

    // Joint axes, centred on the anchor so the axis reads as a line through the joint.
    const axes = f.joint_axes ? readJointAxes(model, sim) : [];
    const len = size * 0.14;
    const make = (a) => ({ from: a.anchor.map((v, k) => v - a.axis[k] * len * 0.5), dir: a.axis, length: len, radius: size * 0.004 });
    this._arrows(this.pools.hingeShafts, this.pools.hingeHeads, axes.filter((a) => a.type === 'hinge').map(make));
    this._arrows(this.pools.slideShafts, this.pools.slideHeads, axes.filter((a) => a.type === 'slide').map(make));

    // Body frames.
    const frames = f.frames ? readFrames(model, sim, this.env) : [];
    const tri = size * 0.07;
    const segs = [];
    for (const fr of frames) {
      const m = fr.xmat;     // columns are the body's x, y and z axes in world
      for (let k = 0; k < 3; k++) {
        const end = [fr.pos[0] + m[k] * tri, fr.pos[1] + m[3 + k] * tri, fr.pos[2] + m[6 + k] * tri];
        segs.push([fr.pos, end, [0xff453a, 0x32d74b, 0x0a84ff][k]]);
      }
    }
    this._lines(this.frameLines, segs);

    this.last = { contacts: contacts.length, centers: centers.length, axes: axes.length, frames: frames.length };
  }

  _fill(pool, n, matrixFor) {
    pool.ensure(n);
    const mesh = pool.mesh;
    for (let i = 0; i < n; i++) mesh.setMatrixAt(i, matrixFor(i));
    mesh.count = n;
    mesh.instanceMatrix.needsUpdate = true;
  }

  _sphereAt(p, r) {
    toThree(p, this._v);
    return this._m4.compose(this._v, this._q.identity(), this._s.set(r, r, r));
  }

  _arrows(shafts, heads, list) {
    const n = list.length;
    const headLen = (a) => Math.min(a.length * 0.35, a.radius * 6);
    this._fill(shafts, n, (i) => {
      const a = list[i];
      toThree(a.from, this._v);
      toThree(a.dir, this._w).normalize();
      this._q.setFromUnitVectors(this._up, this._w);
      return this._m4.compose(this._v, this._q, this._s.set(a.radius, a.length - headLen(a), a.radius));
    });
    this._fill(heads, n, (i) => {
      const a = list[i];
      toThree(a.dir, this._w).normalize();
      toThree(a.from, this._v).addScaledVector(this._w, a.length - headLen(a));
      this._q.setFromUnitVectors(this._up, this._w);
      return this._m4.compose(this._v, this._q, this._s.set(a.radius * 2.4, headLen(a), a.radius * 2.4));
    });
  }

  // Writes line segments into the geometry's own buffers, which grow by doubling; a new
  // attribute every frame would leave the old GPU buffers to the garbage collector.
  _lines(lines, segs) {
    const THREE = this.THREE;
    const cap = lines.userData.capacity || 0;
    if (segs.length > cap) {
      const next = Math.max(32, 2 ** Math.ceil(Math.log2(segs.length)));
      lines.geometry.dispose();
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(next * 6), 3).setUsage(THREE.DynamicDrawUsage));
      g.setAttribute('color', new THREE.BufferAttribute(new Float32Array(next * 6), 3).setUsage(THREE.DynamicDrawUsage));
      lines.geometry = g;
      lines.userData.capacity = next;
    }
    const pos = lines.geometry.getAttribute('position');
    const col = lines.geometry.getAttribute('color');
    if (pos && col) {
      const c = this._color || (this._color = new THREE.Color());
      segs.forEach(([a, b, hex], i) => {
        pos.array.set([a[0], a[2], -a[1], b[0], b[2], -b[1]], i * 6);
        c.setHex(hex);
        col.array.set([c.r, c.g, c.b, c.r, c.g, c.b], i * 6);
      });
      pos.needsUpdate = true;
      col.needsUpdate = true;
    }
    lines.geometry.setDrawRange(0, segs.length * 2);
  }

  dispose() {
    for (const p of Object.values(this.pools)) p.dispose();
    for (const g of this._geometries) g.dispose();
    for (const m of Object.values(this._materials)) m.dispose();
    this._lineMat.dispose();
    this.frameLines.geometry.dispose();
    this.comLines.geometry.dispose();
    this.group.clear();
    this.group.parent?.remove(this.group);
    this.listeners.clear();
  }
}
