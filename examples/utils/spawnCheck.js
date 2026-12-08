// examples/utils/spawnCheck.js
//
// MuJoCo's own verdict on a composed scene: after the home pose is applied and
// mj_forward has run, does anything start inside anything else? placement.js filters
// candidates with boxes, which are coarse; this reads the actual contacts.
//
// Robot bodies are identified by position, not by name: the robot <include> comes
// first in every composed scene, so the robot's bodies are exactly bodies
// 1..robotBodyCount-1 (body 0 is the world, and the robot's own static geoms land on
// it too). Everything after is room or props. A robot welded to the world (a fixed
// arm) never reports contact with the static room it stands on — MuJoCo skips pairs
// that are both welded to the world — so "base on the counter" is never a false alarm.

import { readNames } from '../mujocoUtils.js';

export const PENETRATION_LIMIT = 0.001;   // metres

function contactAt(sim, i) {
  const list = sim.contact;
  if (!list) return null;
  return typeof list.get === 'function' ? list.get(i) : list[i];
}

/**
 * @param {object} model
 * @param {object} sim             Simulation with mj_forward already run.
 * @param {number} robotBodyCount  nbody of the robot compiled alone (includes world).
 * @returns {{robot: object[], room: object[], self: number, available: boolean}}
 *   robot: robot-vs-room/prop penetrations deeper than the limit
 *   room:  room/prop-vs-room/prop penetrations (an authoring error in the room)
 *   self:  count of robot-vs-robot penetrations. Not a placement problem: Stretch 3
 *          has 13 of them at 48 mm in every room (measured), and would have them
 *          standing alone. Counted so a test can see them, never reported as a clash.
 */
export function findPenetrations(model, sim, robotBodyCount, limit = PENETRATION_LIMIT) {
  const ncon = sim.ncon;
  if (typeof ncon !== 'number') return { robot: [], room: [], self: 0, available: false };
  const names = readNames(model, model.name_geomadr, model.ngeom, 'geom');
  const bodyNames = readNames(model, model.name_bodyadr, model.nbody, 'body');
  const gbody = model.geom_bodyid;
  const isRobot = (g) => gbody[g] > 0 && gbody[g] < robotBodyCount;
  const robot = [];
  const room = [];
  let self = 0;
  for (let i = 0; i < ncon; i++) {
    const c = contactAt(sim, i);
    if (!c || !(c.dist < -limit)) continue;
    const g1 = c.geom1, g2 = c.geom2;
    const r1 = isRobot(g1), r2 = isRobot(g2);
    if (r1 && r2) { self += 1; continue; }
    const label = (g) => names[g] || bodyNames[gbody[g]] || `geom ${g}`;
    // Robot geom first, so a message reads "the robot's X into the room's Y".
    const [a, b] = r2 && !r1 ? [g2, g1] : [g1, g2];
    const entry = { geom1: label(a), geom2: label(b), depth: -c.dist };
    if (r1 || r2) robot.push(entry);
    else room.push(entry);
  }
  robot.sort((a, b) => b.depth - a.depth);
  room.sort((a, b) => b.depth - a.depth);
  return { robot, room, self, available: true };
}

export function describePenetrations(list, max = 3) {
  return list.slice(0, max)
    .map((p) => `${p.geom1} into ${p.geom2} by ${(p.depth * 1000).toFixed(1)} mm`)
    .join('; ');
}
