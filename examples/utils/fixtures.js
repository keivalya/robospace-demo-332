// examples/utils/fixtures.js
//
// A room's moving parts: slide joints named rs_env_* (the kitchen drawer), each with how
// far it is open and where to hold it. Python's fixtures() and drawer_open_fraction()
// read this. Pure: a compiled model and its data in, plain values out.
//
// Rooms may only add slide joints (environmentComposer.parseRoomXml), so a fixture's
// position is metres from its closed end, and its range is the same in every robot's
// scene whatever that robot's compiler says about angles.

import { readNames } from '../mujocoUtils.js';

const SLIDE = 2;    // mjtJoint mjJNT_SLIDE

export function readFixtures(model, data) {
  if (!model || !data || !(model.njnt > 0)) return [];
  const joints = readNames(model, model.name_jntadr, model.njnt, 'joint');
  const bodies = readNames(model, model.name_bodyadr, model.nbody, 'body');
  const sites = model.nsite > 0 ? readNames(model, model.name_siteadr, model.nsite, 'site') : [];
  const out = [];
  for (let j = 0; j < model.njnt; j++) {
    const joint = joints[j];
    if (!joint || !joint.startsWith('rs_env_') || model.jnt_type[j] !== SLIDE) continue;
    const position = data.qpos[model.jnt_qposadr[j]];
    const lo = model.jnt_range[2 * j];
    const hi = model.jnt_range[2 * j + 1];
    const name = bodies[model.jnt_bodyid[j]];
    const s = sites.indexOf(`${name}_grip`);
    out.push({
      name,
      label: name.replace(/^rs_env_/, '').replace(/_/g, ' '),
      joint,
      position,
      range: [lo, hi],
      open_fraction: hi > lo ? Math.min(1, Math.max(0, (position - lo) / (hi - lo))) : 0,
      grip: s >= 0 ? Array.from(data.site_xpos.slice(3 * s, 3 * s + 3)) : null,
    });
  }
  return out;
}
