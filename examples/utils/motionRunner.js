// examples/utils/motionRunner.js
//
// run() and move_joints() from Python: step the physics synchronously to the end of the
// motion, recording a qpos frame about every 16 ms of simulated time, and leave the
// recording in demo.playback for the render loop to replay at wall-clock speed
// (realTime.advanceReplay). Stepping is 100-1000x faster than real time, which is why the
// motion API needs no await.
//
// Pure apart from demo: no DOM, so test/physics-options.test.mjs (part 5) runs it against
// a real model in Node.
//
// Who owns the live state while a recording replays. The script's physics has already
// run to its end, but the replay writes recorded poses into qpos (and zeroes qvel) each
// frame, so the live simulation holds a picture, not the state. The rule:
//   - the replay records the true state the moment before it first overwrites it
//     (showReplayFrame), and marks the playback `replaying`;
//   - anything that needs the true state back calls syncPlayback, which restores it only
//     if a replay frame is in the simulation: the next motion, every Python state
//     writer, and the start of each script;
//   - otherwise the live state is the true one, including whatever a script wrote since
//     its last motion (set_qvel, set_qpos, step), and is used as it is.
// Until 2026-12-11 runMotion restored the recorded end state unconditionally, which threw
// away anything written between two motions of the same script: run(); set_qvel(...);
// run() ran the second motion from the old velocity.

// One call steps at most this many times. At the default 2 ms timestep that is 400 s of
// simulation; at 1e-5 s, which set_physics() allows, it is 2 s. A longer motion is
// refused with the numbers rather than cut short: a run() that silently stopped early
// reads as physics that did not do what was asked.
export const MAX_MOTION_STEPS = 200000;

/**
 * @param {object} demo   needs simulation, model, and optionally playback and simClock
 * @param {{start?: number[], goal?: number[], seconds?: number}} spec
 *   ctrl is interpolated from start to goal over `seconds` (start defaults to the
 *   current ctrl, goal to start).
 * @param {{shouldStop?: () => boolean, now?: () => number}} [opts]
 * @returns {{steps: number, recorded: number, ms: number}}
 */
export function runMotion(demo, spec, {
  shouldStop = () => false,
  now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now()),
} = {}) {
  const sim = demo.simulation;
  const model = demo.model;
  if (!sim || !model) throw new Error('No model is loaded.');

  const { start = null, goal = null, seconds = 0 } = spec;
  const timestep = model.getOptions().timestep;
  if (!(timestep > 0)) throw new Error(`Cannot step: timestep is ${timestep}.`);

  const wanted = Math.round(seconds / timestep);
  if (wanted > MAX_MOTION_STEPS) {
    throw new Error(`${Number(seconds)} s at a timestep of ${timestep} s is ${wanted} steps; one call `
      + `takes at most ${MAX_MOTION_STEPS} (${+(MAX_MOTION_STEPS * timestep).toPrecision(3)} s at this timestep). `
      + 'Split the motion into shorter calls, or use a larger timestep with set_physics(timestep=...).');
  }
  const steps = Math.max(1, wanted);
  // About one recorded frame per 60 Hz frame. Each carries its simulated time, which the
  // render loop replays by, so playback keeps real time at any display rate and across
  // a timestep change between motions.
  const recordEvery = Math.max(1, Math.round((1 / 60) / timestep));

  // A motion appended while the last one is still replaying must start where that one
  // really ended. The replay writes its recorded poses into qpos and zeroes qvel each
  // frame, so without this the new motion stepped from wherever the replay had got to,
  // at rest: a thrown ball's second motion began from mid-flight with no velocity, and
  // the replay then jumped back up to it.
  const prev = demo.playback && demo.playback.finalState
    && demo.playback.finalState.qpos.length === sim.qpos.length ? demo.playback : null;
  if (prev) syncPlayback(demo);

  const ctrl = sim.ctrl;
  const nu = ctrl.length;
  const from = start ? start.slice(0, nu) : Array.from(ctrl);
  const to = goal ? goal.slice(0, nu) : from;

  const frames = prev ? prev.frames : [];
  const frameTimes = prev && Array.isArray(prev.frameTimes) && prev.frameTimes.length === frames.length
    ? prev.frameTimes : null;
  const times = frameTimes || (frames.length ? null : []);
  const tBase = times && times.length ? times[times.length - 1] : 0;
  const t0 = now();

  let completedSteps = 0;
  for (let s = 1; s <= steps; s++) {
    const a = s / steps;
    for (let i = 0; i < nu; i++) ctrl[i] = from[i] + a * (to[i] - from[i]);
    sim.step();
    completedSteps = s;
    if (s % recordEvery === 0 || s === steps) {
      frames.push(Float64Array.from(sim.qpos));
      if (times) times.push(tBase + s * timestep * 1000);
    }
    // Bail out rather than finish a long motion the user has cancelled.
    if (s % 500 === 0 && shouldStop()) break;
  }
  if (demo.simClock) demo.simClock.advance(completedSteps, timestep);

  // Keep the true dynamic state so it can be restored when playback ends: replaying
  // frames writes qpos only, and stopping mid-frame would otherwise leave the model in a
  // pose the script never actually computed.
  demo.playback = {
    frames,
    // Absent only when appending to a recording that had none; the replay then falls
    // back to 60 frames a second.
    ...(times ? { frameTimes: times } : {}),
    index: prev ? prev.index : 0,
    elapsedMs: prev ? prev.elapsedMs || 0 : 0,
    lastMS: prev ? prev.lastMS : null,
    finalState: { qpos: Float64Array.from(sim.qpos), qvel: Float64Array.from(sim.qvel) },
    replaying: false,     // the live state is the true one until the replay draws a frame
  };

  return { steps: completedSteps, recorded: frames.length, ms: now() - t0 };
}

/**
 * Puts the true state back if the replay has a recorded frame in the simulation.
 * Returns whether it did. Safe to call at any time; a no-op with no playback.
 */
export function syncPlayback(demo) {
  const pb = demo.playback;
  const sim = demo.simulation;
  if (!pb || !pb.replaying || !sim) return false;
  const f = pb.finalState;
  if (f && f.qpos.length === sim.qpos.length && f.qvel.length === sim.qvel.length) {
    sim.qpos.set(f.qpos);
    sim.qvel.set(f.qvel);
    sim.forward();
  }
  pb.replaying = false;
  return true;
}

/** The render loop's replay write: one recorded pose, at rest (kinematic, not re-simulated). */
export function showReplayFrame(demo, q) {
  const pb = demo.playback;
  const sim = demo.simulation;
  if (!pb || !sim || !q) return;
  if (!pb.replaying) {
    // The live state is about to become a picture: keep what it really is first. It is
    // the end of the last motion, plus anything a script has written since.
    pb.finalState = { qpos: Float64Array.from(sim.qpos), qvel: Float64Array.from(sim.qvel) };
    pb.replaying = true;
  }
  sim.qpos.set(q);
  sim.qvel.fill(0);
  sim.forward();
}

/** Ends a playback (its last frame, or skip_playback()) and leaves the true state live. */
export function endPlayback(demo) {
  if (!demo.playback) return false;
  syncPlayback(demo);
  demo.playback = null;
  return true;
}

/**
 * The true {qpos, qvel}, as copies, without touching the simulation: what an export or a
 * READ_SCENE should report. Copies, because a caller may go on to write sim.qpos (the
 * bridge samples the recording through it) and a live view would change under it.
 */
export function trueState(demo) {
  const sim = demo.simulation;
  if (!sim) return null;
  const pb = demo.playback;
  const src = pb && pb.replaying && pb.finalState && pb.finalState.qpos.length === sim.qpos.length
    ? pb.finalState : sim;
  const copy = (a) => (a && typeof a.length === 'number' ? Float64Array.from(a) : null);
  return { qpos: copy(src.qpos), qvel: copy(src.qvel) };
}
