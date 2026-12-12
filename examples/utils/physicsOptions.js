// examples/utils/physicsOptions.js
//
// MuJoCo's solver settings (mjOption, model.opt), read and written by name.
//
// Python's physics_options() and set_physics() go through here, so a lesson or an
// experiment can say which integrator, timestep and friction cone it ran with, and
// change them. Changes are written to the live model and last until the scene is
// loaded again (E, Reload Env, a robot or room switch): the scene's own settings are
// the default, because a robot's file is tuned for them.
//
// Measured on the official 3.14 build (2026-12-11): every field below reads and writes
// through the embind handle, and gravity and wind are live views, written in place.

const ENUMS = {
  integrator: ['Euler', 'RK4', 'implicit', 'implicitfast'],   // mjtIntegrator
  cone: ['pyramidal', 'elliptic'],                              // mjtCone
  solver: ['PGS', 'CG', 'Newton'],                              // mjtSolver
  jacobian: ['dense', 'sparse', 'auto'],                        // mjtJacobian
};

// [min, max, integer?] for the numbers a caller may set.
const RANGES = {
  timestep: [1e-5, 0.05, false],
  iterations: [1, 1000, true],
  ls_iterations: [1, 1000, true],
  noslip_iterations: [0, 1000, true],
  tolerance: [0, 1, false],
  impratio: [1e-4, 1e4, false],
  density: [0, 1e4, false],
  viscosity: [0, 1e4, false],
};
const VECTORS = { gravity: 3, wind: 3 };

/** Plain values, enums by name. Never throws on a model that lacks a field. */
function optionsOf(model) {
  if (!model) throw new Error('No scene is loaded.');
  const o = model.opt;
  // The legacy 3.3.2 binding (?mj=legacy) has only getOptions(), a copy, which cannot be written.
  if (!o) throw new Error('Physics options need the default engine build, not ?mj=legacy.');
  return o;
}

export function readPhysicsOptions(model) {
  const o = optionsOf(model);
  const out = {};
  for (const k of Object.keys(RANGES)) {
    const v = o[k];
    if (v !== undefined) out[k] = v;
  }
  for (const [k, names] of Object.entries(ENUMS)) {
    const v = o[k];
    if (v !== undefined) out[k] = names[v] ?? v;
  }
  for (const k of Object.keys(VECTORS)) {
    const v = o[k];
    if (v && typeof v.length === 'number') out[k] = Array.from(v);
  }
  return out;
}

/**
 * Validates every requested change first, then writes them all: a bad value leaves the
 * model untouched. Returns the options as they are afterwards.
 */
export function writePhysicsOptions(model, changes) {
  const o = optionsOf(model);
  if (!changes || typeof changes !== 'object') throw new Error('set_physics needs at least one setting.');
  const plan = [];
  for (const [k, raw] of Object.entries(changes)) {
    // A known setting with no value is a mistake, not a request to leave it alone:
    // set_physics(timestep=None) used to change nothing and report success.
    if ((raw === undefined || raw === null) && (ENUMS[k] || RANGES[k] || VECTORS[k])) {
      throw new Error(`${k} needs a value (got ${raw === null ? 'None' : 'nothing'}).`);
    }
    // Types are checked, not coerced: Number() turned "", [] and Python's True into 0
    // or 1, and Array.from("123") into a gravity of [1, 2, 3], all accepted silently.
    if (ENUMS[k]) {
      const names = ENUMS[k];
      const i = typeof raw === 'number' ? raw
        : typeof raw === 'string' ? names.findIndex((n) => n.toLowerCase() === raw.toLowerCase())
          : -1;
      if (!(i >= 0 && i < names.length && Number.isInteger(i))) {
        throw new Error(`${k} must be one of ${names.join(', ')} (got ${JSON.stringify(raw)}).`);
      }
      plan.push(() => { o[k] = i; });
    } else if (RANGES[k]) {
      const [lo, hi, int] = RANGES[k];
      const v = raw;
      if (typeof v !== 'number' || !Number.isFinite(v) || v < lo || v > hi || (int && !Number.isInteger(v))) {
        throw new Error(`${k} must be ${int ? 'a whole number' : 'a number'} from ${lo} to ${hi} (got ${JSON.stringify(raw)}).`);
      }
      plan.push(() => { o[k] = v; });
    } else if (VECTORS[k]) {
      const v = Array.isArray(raw) ? raw : [];
      if (!Array.isArray(raw) || v.length !== VECTORS[k] || !v.every((x) => typeof x === 'number' && Number.isFinite(x))) {
        throw new Error(`${k} must be ${VECTORS[k]} numbers (got ${JSON.stringify(raw)}).`);
      }
      plan.push(() => { const view = o[k]; for (let i = 0; i < v.length; i++) view[i] = v[i]; });
    } else {
      const known = [...Object.keys(RANGES), ...Object.keys(ENUMS), ...Object.keys(VECTORS)].sort();
      throw new Error(`Unknown physics setting "${k}". Settable: ${known.join(', ')}.`);
    }
  }
  for (const f of plan) f();
  return readPhysicsOptions(model);
}

export const PHYSICS_ENUMS = ENUMS;
