// examples/utils/realTime.js
//
// Wall clock against simulated time: how far the render loop may catch up, where a
// recorded motion's replay should be, and how fast the simulation actually runs.
//
// Why it exists. The render loop used to resync whenever a frame arrived more than 35 ms
// after the last, and a resync set the step loop's start to now, so that frame took no
// steps at all. Below about 28 frames a second every frame resynced and the physics
// stopped: measured 2026-12-11 in headless Chrome at 9 fps, 0.12 simulated seconds in 3
// wall seconds, and exactly 0 under 4x and 10x CPU throttling. Nothing said so; the robot
// simply stayed wherever it was placed. Replay had the matching fault the other way: one
// recorded frame (about 16 ms) per rendered frame, so 2x speed on a 120 Hz display and
// 0.15x at 9 fps.
//
// Pure: no DOM. The caller passes the frame's timestamp; stepFrame alone reads a clock,
// performance.now() by default, to bound the wall time a frame spends stepping.

// No rendered frame advances simulated time by more than this. A slower device runs
// slower than real time, by a factor the readout shows, instead of not at all; and a
// hidden tab coming back does not simulate everything it missed in one frame.
export const MAX_FRAME_DEBT_MS = 100;

// Hard stop on steps in one frame, for pathological models (a 0.01 ms timestep). At the
// default 2 ms timestep MAX_FRAME_DEBT_MS is 50 steps, so this is 20x headroom.
export const MAX_STEPS_PER_FRAME = 1000;

// Wall time one frame may spend stepping. Capping the debt in simulated time alone
// left the cost of a step unbounded: on a device where a step costs more than the time
// it simulates, every frame stepped the whole 100 ms debt and the page fell below
// 10 fps, and set_physics() can make one step cost 75 ms. With this the page keeps
// drawing at roughly 1000 / (30 + render) fps and the simulation runs slower than real
// time, which the readout says. At least one step is always taken, so the physics never
// stops. test:physics-options models both cases.
export const FRAME_STEP_BUDGET_MS = 30;

// Replay costs nothing to catch up (it shows a later recorded frame), so it may jump
// further per frame and keeps real time down to 4 fps; a hidden tab still does not
// skip the rest of a motion.
export const MAX_REPLAY_GAP_MS = 250;

/**
 * Where this frame's step loop starts; it steps from the returned value up to `timeMS`.
 * `mujocoTime` 0 asks for a resync (after a load, or at the end of a replay): start
 * from now with nothing to catch up. Otherwise the debt is capped, never dropped.
 */
export function catchUpFrom(mujocoTime, timeMS, maxDebtMs = MAX_FRAME_DEBT_MS) {
  if (!(mujocoTime > 0) || !Number.isFinite(mujocoTime)) return timeMS;
  return timeMS - mujocoTime > maxDebtMs ? timeMS - maxDebtMs : mujocoTime;
}

/**
 * One frame of the render loop's stepping: from catchUpFrom(mujocoTime) up to timeMS,
 * one `step()` per `timestepMs`, stopping early at `maxSteps` steps or once `budgetMs`
 * of wall time (by `now()`) has gone. Returns { mujocoTime, steps }: the caller keeps
 * mujocoTime for the next frame, so time not stepped becomes debt, capped next frame.
 */
export function stepFrame(mujocoTime, timeMS, timestepMs, step, {
  maxSteps = MAX_STEPS_PER_FRAME,
  budgetMs = FRAME_STEP_BUDGET_MS,
  now = () => performance.now(),
} = {}) {
  if (!(timestepMs > 0)) throw new Error(`Refusing to step: model timestep is ${timestepMs / 1000}.`);
  let t = catchUpFrom(mujocoTime, timeMS);
  const start = now();
  let steps = 0;
  while (t < timeMS && steps < maxSteps) {
    step();
    steps++;
    t += timestepMs;
    if (now() - start >= budgetMs) break;
  }
  return { mujocoTime: t, steps };
}

/**
 * Moves a replay on by the wall time since its last rendered frame and returns the
 * frame to show. `playback.frameTimes[i]` is frame i's simulated time in ms, recorded
 * with it (pythonIntegration robospaceRunMotion), so the replay keeps simulated time
 * whatever the display rate, and motions recorded at different timesteps stay right.
 * Without frameTimes it falls back to 60 frames a second, the old behaviour.
 *
 * Mutates playback: `index` is the number of frames already shown, `elapsedMs` the
 * replay's own clock, `lastMS` the previous frame's timestamp. Set `lastMS = null`
 * while paused, so a pause does not count as replay time.
 * Returns {frame, done}: done means the last frame is shown and the replay is over.
 */
export function advanceReplay(playback, timeMS, maxGapMs = MAX_REPLAY_GAP_MS) {
  const { frames } = playback;
  const n = frames.length;
  if (Number.isFinite(playback.lastMS) && Number.isFinite(timeMS)) {
    playback.elapsedMs = (playback.elapsedMs || 0) + Math.min(Math.max(0, timeMS - playback.lastMS), maxGapMs);
  } else {
    playback.elapsedMs = playback.elapsedMs || 0;
  }
  playback.lastMS = timeMS;
  const times = Array.isArray(playback.frameTimes) && playback.frameTimes.length === n ? playback.frameTimes : null;
  const t0 = times ? times[0] : 0;
  const due = (i) => (times ? times[i] - t0 : i * (1000 / 60));
  let i = Math.max(0, playback.index || 0);
  if (i === 0 && n > 0) i = 1;                 // the first rendered frame shows frame 0
  while (i < n && due(i) <= playback.elapsedMs) i++;
  playback.index = Math.min(i, n);
  return { frame: n ? frames[playback.index - 1] : null, done: playback.index >= n };
}

/** Called for each paused frame: a pause is not replay time. */
export function holdReplay(playback) {
  if (playback) playback.lastMS = null;
}

export const SLOW_FACTOR = 0.9;     // below this the readout warns

// Two samples further apart than this are a stall (a compile, a pack download, a long
// synchronous script, a hidden tab), not slow stepping: that window is dropped rather
// than read as, say, 0.1x. Kept well above a slow device's frame time (SwiftShader
// draws at ~9 fps, 4 fps under throttling), which is exactly when the readout matters.
export const STALL_MS = 1000;

export class RealTimeMeter {
  constructor(windowMs = 1000) {
    this.windowMs = windowMs;
    this.factor = null;            // last full window's sim seconds per wall second
    this._wall0 = null;
    this._sim0 = null;
    this._last = null;
  }

  /** A new model: the old reading says nothing about how fast this one steps. */
  reset() {
    this.factor = null;
    this._wall0 = null;
    this._sim0 = null;
    this._last = null;
  }

  /**
   * Once per rendered frame. `running` is false while paused or replaying a recorded
   * motion: those windows say nothing about stepping speed, so they are dropped and
   * the reading goes back to "unknown".
   * Returns true when a window completed (the factor changed).
   */
  sample(wallMs, simSeconds, running) {
    const last = this._last;
    this._last = running && Number.isFinite(wallMs) ? wallMs : null;
    if (!running || !Number.isFinite(wallMs) || !Number.isFinite(simSeconds)) {
      this._wall0 = null;
      this._sim0 = null;
      if (!running) this.factor = null;
      return false;
    }
    if (this._wall0 === null || simSeconds < this._sim0 || (last !== null && wallMs - last > STALL_MS)) {
      // First frame, the count went back, or the page stalled: start a new window.
      // The last reading stands, except after a count that went back, which is a
      // different simulation.
      if (this._wall0 !== null && simSeconds < this._sim0) this.factor = null;
      this._wall0 = wallMs;
      this._sim0 = simSeconds;
      return false;
    }
    const dt = wallMs - this._wall0;
    if (dt < this.windowMs) return false;
    this.factor = (simSeconds - this._sim0) / (dt / 1000);
    this._wall0 = wallMs;
    this._sim0 = simSeconds;
    return true;
  }

  get slow() {
    return this.factor !== null && this.factor < SLOW_FACTOR;
  }
}

/**
 * What the status bar's real-time chip should say: "0.50\u00d7" while the meter reads slow,
 * null (hidden) otherwise, including right after reset(). Two decimals: one rounded
 * 0.85-0.89 up to "0.9x", which does not read as slow.
 */
export function readoutText(meter) {
  return meter && meter.slow ? `${meter.factor.toFixed(2)}\u00d7` : null;
}
