// examples/utils/plotSources.js
//
// What the live plot can show. "joints" is sampled every physics step by the render
// loop, as it always was. "energy" and "contact_force" cost a little more to compute
// (energy runs mj_forward), so they are sampled once per drawn frame instead, and only
// while the simulation is stepping live: a replay shows recorded poses with the
// velocity zeroed, which has no meaningful energy or force.
//
// energy:        potential, kinetic and their total, in joules. Undamped and
//                unactuated, the total stays flat (how flat depends on the integrator:
//                set_physics(integrator='RK4') against 'Euler' is the lesson).
// contact_force: the summed normal force the robot gets from everything that is not
//                the robot, in newtons. For a robot that stands on its own (one with a
//                free joint: mobile, legged, a humanoid), its weight is drawn beside it,
//                and standing still the two are equal. A fixed arm is held by its mount,
//                which is not a contact, so its weight would mean nothing there.

import { readContacts, readEnergy, environmentBodies, overlayScale } from './visualizers.js';

export const PLOT_SOURCES = Object.freeze({
  joints: 'Joints',
  energy: 'Energy (J)',
  contact_force: 'Contact force (N)',
});

export function checkPlotSource(name) {
  if (!Object.prototype.hasOwnProperty.call(PLOT_SOURCES, name)) {
    throw new Error(`Unknown plot "${name}". Use ${Object.keys(PLOT_SOURCES).join(', ')}.`);
  }
  return name;
}

/**
 * Legend labels for a source. Joint names come from the caller (main.js has them).
 * ctx, from plotContext, says whether the robot stands on its own; without it the
 * weight is assumed to be drawn, and the labels are corrected on the first sample.
 */
export function plotLabels(source, jointLabels = [], ctx = null) {
  if (source === 'energy') return ['potential', 'kinetic', 'total'];
  if (source === 'contact_force') return ctx && !ctx.floating ? ['on the robot'] : ['on the robot', 'its weight'];
  return jointLabels;
}

const MJ_JNT_FREE = 0;

/** Whether a robot body (not the room, not a prop) carries a free joint. */
export function robotFloats(model, env) {
  for (let j = 0; j < model.njnt; j++) {
    const b = model.jnt_bodyid[j];
    if (model.jnt_type[j] === MJ_JNT_FREE && b > 0 && !env[b]) return true;
  }
  return false;
}

/**
 * Per-scene facts the frame samplers need: which bodies are the room, the robot's
 * weight, and whether it stands on its own. Recomputed when the model changes.
 */
export function plotContext(model, sim) {
  const env = environmentBodies(model);
  return { model, env, weight: overlayScale(model, sim, env).weight, floating: robotFloats(model, env) };
}

/** The total normal force on robot bodies from anything that is not the robot. */
export function robotContactForce(mujoco, model, sim, env) {
  let total = 0;
  const isRobot = (b) => b > 0 && !env[b];
  for (const c of readContacts(mujoco, model, sim)) {
    if (c.normal_force == null) return null;
    if (isRobot(c.body1) !== isRobot(c.body2)) total += c.normal_force;
  }
  return total;
}

/** One frame's values for a per-frame source, or null when there is nothing to plot. */
export function framePlotValues(source, mujoco, model, sim, ctx) {
  if (source === 'energy') {
    const e = readEnergy(mujoco, model, sim);
    return e ? [e.potential, e.kinetic, e.total] : null;
  }
  if (source === 'contact_force') {
    const f = robotContactForce(mujoco, model, sim, ctx.env);
    if (f == null) return null;
    return ctx.floating ? [f, ctx.weight] : [f];
  }
  return null;
}
