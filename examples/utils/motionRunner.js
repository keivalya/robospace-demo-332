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
// Who owns the live state while a recording replays (since 2026-12-12). MjData holds the
// true state at all times, except inside one call of the render loop: to draw a recorded
// pose, the loop borrows the simulation (showReplayFrame writes the pose, zeroes qvel and
// runs forward), draws, and gives it back (releaseReplayFrame puts the true qpos and qvel
// back and runs forward) before the call returns. So everything that runs between frames
// (Python, the bridge, a save, a drag, a key press) reads and writes the true state, with
// nothing to remember.
//
// The rule it replaced (2026-12-11) left the recorded pose in the simulation between
// frames and asked each reader and writer to call syncPlayback first. An independent
// review found the call missing at a save (an autosave about 4 s after Run stored a
// mid-motion pose with every velocity zero), after any await other than yield_control(),
// in the Meta-World and object-pose helpers, and at three sites that dropped a playback.
// Until 2026-12-11 runMotion restored the recorded end state unconditionally, which threw
// away anything written between two motions of the same script.
//
// forward() between steps does not change a trajectory: 1500 steps with it interleaved end
// bit-identical, under both friction cones (test/visualizers.test.mjs).

import { advanceReplay } from './realTime.js';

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

  // A motion appended while the last one is still replaying continues its recording. It
  // starts from the live state, which is the true one (the replay only borrows it while
  // a frame is drawn), so it starts where the last motion really ended, plus anything a
  // script wrote since. Releasing first is defence in depth: no frame is borrowed here.
  releaseReplayFrame(demo);
  const prev = demo.playback && Array.isArray(demo.playback.frames)
    && (!demo.playback.frames.length || demo.playback.frames[0].length === sim.qpos.length) ? demo.playback : null;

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

  demo.playback = {
    frames,
    // Absent only when appending to a recording that had none; the replay then falls
    // back to 60 frames a second.
    ...(times ? { frameTimes: times } : {}),
    index: prev ? prev.index : 0,
    elapsedMs: prev ? prev.elapsedMs || 0 : 0,
    lastMS: prev ? prev.lastMS : null,
    borrowed: null,       // the true state, only while the render loop draws a frame
  };

  return { steps: completedSteps, recorded: frames.length, ms: now() - t0 };
}

/**
 * The render loop's replay write: one recorded pose, at rest (kinematic, not
 * re-simulated). Keeps the true state aside first; releaseReplayFrame must follow before
 * the render call returns (main.js calls it in a finally).
 */
export function showReplayFrame(demo, q) {
  const pb = demo.playback;
  const sim = demo.simulation;
  if (!pb || !sim || !q || q.length !== sim.qpos.length) return false;
  if (!pb.borrowed) pb.borrowed = { qpos: Float64Array.from(sim.qpos), qvel: Float64Array.from(sim.qvel) };
  sim.qpos.set(q);
  sim.qvel.fill(0);
  sim.forward();
  return true;
}

/** Gives the simulation back after a replay frame is drawn. Returns whether it had one. */
export function releaseReplayFrame(demo) {
  const pb = demo.playback;
  const sim = demo.simulation;
  const b = pb && pb.borrowed;
  if (!b) return false;
  pb.borrowed = null;
  if (sim && b.qpos.length === sim.qpos.length && b.qvel.length === sim.qvel.length) {
    sim.qpos.set(b.qpos);
    sim.qvel.set(b.qvel);
    sim.forward();
  }
  return true;
}

/**
 * Kept for the call sites written against the earlier rule (each Python state writer,
 * the start of a script, yield_control). Outside a render call nothing is borrowed, so
 * this is a no-op; it returns whether it had to give anything back.
 */
export function syncPlayback(demo) {
  return releaseReplayFrame(demo);
}

/** Ends a playback (its last frame, skip_playback(), a new scene) with the true state live. */
export function endPlayback(demo) {
  if (!demo.playback) return false;
  releaseReplayFrame(demo);
  demo.playback = null;
  return true;
}

/**
 * The render loop's replay step: advances the playback to `timeMS` (by simulated time,
 * realTime.advanceReplay) and returns the pose to draw. Before the first frame is due it
 * is the first frame, not the motion's end. When the last frame has been shown the
 * playback ends and this returns null: the true state, which the script left behind, is
 * what is drawn from then on.
 */
export function nextReplayPose(demo, timeMS) {
  const pb = demo.playback;
  if (!pb) return null;
  const { frame, done } = advanceReplay(pb, timeMS);
  if (done) { endPlayback(demo); return null; }
  return frame || heldReplayFrame(pb);
}

/**
 * Draws with `pose` in the simulation, if one is given, and gives the true state back
 * whatever `draw` does, including throwing. Returns what draw returns.
 */
export function withReplayPose(demo, pose, draw) {
  try {
    if (pose) showReplayFrame(demo, pose);
    return draw();
  } finally {
    releaseReplayFrame(demo);
  }
}

/** The pose a paused replay holds on screen: the last frame shown, or the first. */
export function heldReplayFrame(playback) {
  const frames = playback && playback.frames;
  if (!frames || !frames.length) return null;
  return frames[Math.min(Math.max((playback.index || 0) - 1, 0), frames.length - 1)];
}

/**
 * The true {qpos, qvel}, as copies, without touching the simulation: what an export, a
 * save or RUN_COMPLETE should report. Copies, because a caller may go on to write
 * sim.qpos (the bridge samples the recording through it).
 */
export function trueState(demo) {
  const sim = demo.simulation;
  if (!sim) return null;
  const b = demo.playback && demo.playback.borrowed;
  const src = b && b.qpos.length === sim.qpos.length ? b : sim;
  const copy = (a) => (a && typeof a.length === 'number' ? Float64Array.from(a) : null);
  return { qpos: copy(src.qpos), qvel: copy(src.qvel) };
}
