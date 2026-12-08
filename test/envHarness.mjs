// test/envHarness.mjs
//
// What the environment gate, the sweep and the parity exporter share: a MuJoCo
// module with /working mounted, a headless stand-in for the browser's demo object,
// and room XML read from disk. The stand-in reloads scenes exactly the way
// tools/check-scene.mjs does; everything else goes through the product's own
// applyEnvironment(), so what these tools measure is what the browser does.

import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

import { loadMujocoModule } from '../examples/utils/mujocoModule.js';
import { mujocoLogHooks } from '../examples/utils/mujocoLog.js';
import { compileModel, readNames } from '../examples/mujocoUtils.js';

export const ENV_DIR = fileURLToPath(new URL('../examples/environments/', import.meta.url));

export async function loadMujocoForTests() {
  const mujoco = await loadMujocoModule(mujocoLogHooks);
  mujoco.FS.mkdir('/working');
  mujoco.FS.mount(mujoco.MEMFS, { root: '.' }, '/working');
  return mujoco;
}

export function createNodeDemo(mujoco) {
  return {
    mujoco,
    params: { scene: null },
    model: null,
    state: null,
    simulation: null,
    mujoco_time: 0,
    reloads: 0,
    async reloadScene(sceneOverride) {
      // Same contract as main.js: an explicit scene wins, params.scene only changes
      // on success, and a failed compile keeps the old model (loadSceneFromURL
      // compiles before tearing down).
      const scene = sceneOverride ?? this.params.scene;
      const model = compileModel(mujoco, `/working/${scene}`);
      if (this.simulation) { try { this.simulation.free(); } catch (_) { /* gone */ } }
      this.model = model;
      this.state = new mujoco.State(model);
      this.simulation = new mujoco.Simulation(model, this.state);
      this.simulation.forward();
      this.params.scene = scene;
      this.reloads += 1;
    },
  };
}

export const readRoomXmlFromDisk = async (env) => fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8');

/** Every free body the room or composer added (props), with its addresses. */
export function freeBodies(model, robotBodyCount) {
  const names = readNames(model, model.name_bodyadr, model.nbody, 'body');
  const out = [];
  for (let b = robotBodyCount; b < model.nbody; b++) {
    if (model.body_jntnum[b] < 1) continue;
    const j = model.body_jntadr[b];
    if (model.jnt_type[j] !== 0) continue;
    out.push({
      body: b, name: names[b], qadr: model.jnt_qposadr[j], vadr: model.jnt_dofadr[j],
      mass: model.body_mass[b],
      inertia: [model.body_inertia[b * 3], model.body_inertia[b * 3 + 1], model.body_inertia[b * 3 + 2]],
    });
  }
  return out;
}

/** The deepest body of the robot: the end of a serial arm. */
export function tipBody(model, robotBodyCount) {
  const depth = new Int32Array(model.nbody);
  let tip = 1;
  for (let b = 1; b < robotBodyCount; b++) {
    depth[b] = depth[model.body_parentid[b]] + 1;
    if (depth[b] > depth[tip]) tip = b;
  }
  return tip;
}
