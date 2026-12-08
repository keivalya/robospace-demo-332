// tools/physics/parityCase.mjs
//
// One physics-parity case: a robot in a room, composed by the product's own
// applyEnvironment(), started from a recorded state and driven by a recorded
// control schedule. export-case.mjs writes it out for native MuJoCo
// (native_reference.py); test/physics-parity.test.mjs rebuilds it in WASM and
// compares. Both sides read the same numbers from here, never recompute them.
//
// Three things make "the same run" actually the same:
//   1. The full integration state is recorded right before the first step — qpos,
//      qvel, act, ctrl, time, AND qacc_warmstart. The constraint solver warm-starts
//      from the last forward pass, and the WASM side has run two (scene load, home
//      pose) while a fresh native MjData has run none. Without the warm start the
//      runs differ at solver tolerance on step one and contact chaos does the rest.
//   2. The control schedule is a table of doubles, not a formula. Math.sin and
//      libm's sin may differ in the last bit; a 1-ulp control difference is a
//      perturbation like any other.
//   3. WASM's compiled inertial properties go with the case. Native and WASM can
//      compile a mesh's mass properties differently (measured: Stretch's
//      link_SG3_gripper_body, COM 0.12 mm apart, from an ill-conditioned 14k-vertex
//      mesh). That is a COMPILE difference, gated on its own; the native reference
//      steps with WASM's inertials so step parity measures stepping alone. With them
//      injected, Stretch agrees with native to 1.2e-15 after 2 s; without, 3.3e-6.
//   4. The composed XML and the robot's entry file are hashed. If composition or a
//      pack changes, the fixture no longer describes this scene and the test says
//      so instead of comparing two different models.
//
// Each case starts from the scene as a user first sees it: composed, then settled
// by the product's own settle(). Starting at the raw home pose measured mostly the
// startup transient (Stretch's wrist pitch hits ~24 rad/s on step two), which no
// user ever sees and which amplifies any difference violently.
//
// The robot's dofs and everything else (props, room objects) are reported
// separately: a resting prop's contact chatter is chaotic, and folding it into one
// max let a 1% timestep change hide inside the props' tolerance.

import crypto from 'node:crypto';

import { applyEnvironment, ENV_ENTRY } from '../../examples/utils/environmentLoader.js';

export const CASES = [
  // Offline: the uploaded-robot fixture needs no pack. Runs in every environment.
  { id: 'kitchen__upload_arm', envId: 'kitchen', robot: { kind: 'upload', dir: 'custom_scenes/upload_arm', entry: 'scene.xml', label: 'fixture arm' } },
  { id: 'kitchen__franka_panda', envId: 'kitchen', robot: { kind: 'pack', id: 'franka_panda' } },
  { id: 'living_room__robotstudio_so101', envId: 'living_room', robot: { kind: 'pack', id: 'robotstudio_so101' } },
  { id: 'warehouse__stretch_3', envId: 'warehouse', robot: { kind: 'pack', id: 'stretch_3' } },
];

export const DURATION = 2.0;          // seconds of simulated time
export const SAMPLES = 40;            // evenly spaced over the run
export const CONTROL_UPDATES = 50;    // the schedule changes ctrl this many times

const sha256 = (text) => crypto.createHash('sha256').update(text).digest('hex');
const dec = (b) => new TextDecoder().decode(b);

/**
 * Composes the case in `demo` (WASM) and returns everything the native side needs.
 * Leaves the composed scene loaded and at its recorded start state.
 */
export async function buildCase(demo, spec, { readRoomXml, cache } = {}) {
  const res = await applyEnvironment(demo, {
    envId: spec.envId, robot: spec.robot, readRoomXml, cache,
  });
  const FS = demo.mujoco.FS;
  const root = `/working/${res.sceneDir}`;
  const composed = dec(FS.readFile(`${root}/${ENV_ENTRY}`));
  const robotFile = res.meta.robotFile;
  const robotXml = dec(FS.readFile(`${root}/${robotFile}`));

  const m = demo.model;
  const s = demo.simulation;
  const timestep = m.opt.timestep;
  const steps = Math.round(DURATION / timestep);
  const stride = Math.max(1, Math.floor(steps / SAMPLES));
  const ctrlEvery = Math.max(1, Math.floor(steps / CONTROL_UPDATES));

  // A per-actuator sinusoid about the home control, inside ctrlrange: enough motion
  // to make contacts and joints work, never a command the model would clamp away.
  const ctrl0 = Array.from(s.ctrl);
  const limited = m.actuator_ctrllimited;
  const range = m.actuator_ctrlrange;
  const schedule = [];
  for (let k = 0; k * ctrlEvery < steps; k++) {
    const t = k * ctrlEvery * timestep;
    const row = ctrl0.map((c0, a) => {
      const lo = limited && limited[a] ? range[a * 2] : -Infinity;
      const hi = limited && limited[a] ? range[a * 2 + 1] : Infinity;
      const span = Number.isFinite(hi - lo) ? hi - lo : 0.4;
      const v = c0 + 0.1 * span * Math.sin(2 * Math.PI * (0.4 + 0.07 * a) * t + a);
      return Math.min(hi, Math.max(lo, v));
    });
    schedule.push(row);
  }

  // Robot dofs lead (the include comes first); the first joint on a non-robot body
  // marks where the props begin.
  const rbc = res.profile.robotBodyCount;
  let nqRobot = m.nq, nvRobot = m.nv;
  for (let j = 0; j < m.njnt; j++) {
    if (m.jnt_bodyid[j] >= rbc) { nqRobot = m.jnt_qposadr[j]; nvRobot = m.jnt_dofadr[j]; break; }
  }

  const state = {
    time: s.time,
    qpos: Array.from(s.qpos),
    qvel: Array.from(s.qvel),
    act: Array.from(s.act || []),
    ctrl: ctrl0,
    qacc_warmstart: Array.from(s.qacc_warmstart),
  };

  return {
    res,
    sceneDir: res.sceneDir,
    entry: ENV_ENTRY,
    caseJson: {
      schema: 1,
      id: spec.id,
      envId: spec.envId,
      envVersion: res.envVersion,
      robot: spec.robot,
      robotFile,
      hashes: { composed: sha256(composed), robot: sha256(robotXml) },
      wasmVersion: typeof demo.mujoco.mj_versionString === 'function' ? demo.mujoco.mj_versionString() : null,
      timestep, steps, stride, ctrlEvery,
      nq: m.nq, nv: m.nv, nu: m.nu, na: m.na,
      split: { nqRobot, nvRobot },
      wasmCompiled: inertials(m),
      state,
      schedule,
    },
  };
}

/** The compiled inertial arrays native_reference.py injects before stepping. */
export function inertials(m) {
  const pick = (f) => Array.from(m[f]);
  return {
    body_mass: pick('body_mass'),
    body_ipos: pick('body_ipos'),
    body_iquat: pick('body_iquat'),
    body_inertia: pick('body_inertia'),
    body_invweight0: pick('body_invweight0'),
    dof_invweight0: pick('dof_invweight0'),
  };
}

/** Per body: mass, centre of mass and the full inertia tensor about it, in the body
 *  frame. Frame-independent, unlike body_inertia + body_iquat: a near-symmetric mesh
 *  can get a differently rotated principal frame for the same physical body. */
export function massProperties(m) {
  const out = [];
  for (let b = 0; b < m.nbody; b++) {
    const [w, x, y, z] = Array.from(m.body_iquat.subarray(b * 4, b * 4 + 4));
    const R = [
      1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
      2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
      2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
    ];
    const d = Array.from(m.body_inertia.subarray(b * 3, b * 3 + 3));
    const I = [];
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
      let v = 0;
      for (let k = 0; k < 3; k++) v += R[i * 3 + k] * d[k] * R[j * 3 + k];
      I.push(v);
    }
    out.push({ mass: m.body_mass[b], com: Array.from(m.body_ipos.subarray(b * 3, b * 3 + 3)), tensor: I });
  }
  return out;
}

/** Puts a recorded start state into a simulation, exactly. */
export function setState(sim, state) {
  sim.time = state.time;
  sim.qpos.set(state.qpos);
  sim.qvel.set(state.qvel);
  if (state.act.length) sim.act.set(state.act);
  sim.ctrl.set(state.ctrl);
  sim.qacc_warmstart.set(state.qacc_warmstart);
}

/** Runs the schedule in WASM and samples qpos/qvel the way native_reference.py does. */
export function runWasm(sim, c) {
  const samples = [];
  for (let i = 0; i < c.steps; i++) {
    if (i % c.ctrlEvery === 0) sim.ctrl.set(c.schedule[i / c.ctrlEvery]);
    sim.step();
    if ((i + 1) % c.stride === 0) {
      samples.push({ step: i + 1, qpos: Array.from(sim.qpos), qvel: Array.from(sim.qvel) });
    }
  }
  return samples;
}
