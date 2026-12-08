// examples/utils/placement.js
//
// Picks where a robot goes in a room, and where its task props go, from a measured
// robot profile (robotProfile.js) and the room's slots (environments/environments.js).
// Pure maths, no MuJoCo: the browser and the Node tests run exactly this.
//
// Conventions. A pose is the robot model origin's position in ROOM coordinates plus a
// heading `yaw` (radians): a point p in the robot's frame is at R(yaw)·p + origin in
// the room. The composed scene keeps the robot's frame as world and moves the room,
// so everything handed to the composer and to Python is in the robot's frame.
//
// Clearance is checked with axis-aligned boxes: the robot's collision boxes at home
// rotated into the room (which can only grow them, so the test errs toward "blocked")
// against the room's collision boxes. Two boxes count as touching, not overlapping,
// when they interpenetrate by less than TOUCH in any axis — a base sitting on a
// counter top meets it exactly. Boxes only RANK candidates. They are too coarse to
// accuse a placement — an arm reaching over a bench overlaps the bench's box without
// touching it — so MuJoCo's own contact check (spawnCheck.js) decides, after
// compiling, and is the only thing that warns the user.

import { surfacesOf } from '../environments/environments.js';

const TOUCH = 0.005;
const EDGE_GAP = 0.02;        // base edge to the surface edge, when standing on it
const PEDESTAL_GAP = 0.04;    // base edge to the surface edge, when standing beside it
const PEDESTAL_MARGIN = 0.03; // pedestal radius beyond the base radius
const FLOOR_GAP = 0.10;       // mobile base edge to the surface it works at
const RISER_MIN = 0.005;      // a gap under the base worth filling with a visual riser
// A fixed-base robot this tall above its support stands on the floor, not on a desk:
// measured over Menagerie, google_robot is 1.78 m and the next tallest fixed robot
// (flexiv_rizon4) 0.89 m, so the threshold sits in a wide empty gap.
export const FLOOR_STANDING_HEIGHT = 1.2;

const EDGES = {
  // edge the robot stands at → inward normal (the way the robot faces)
  south: { normal: [0, 1], point: (r, f) => [r[0] + f * (r[2] - r[0]), r[1]] },
  north: { normal: [0, -1], point: (r, f) => [r[0] + f * (r[2] - r[0]), r[3]] },
  west: { normal: [1, 0], point: (r, f) => [r[0], r[1] + f * (r[3] - r[1])] },
  east: { normal: [-1, 0], point: (r, f) => [r[2], r[1] + f * (r[3] - r[1])] },
};

const deg = (d) => (d * Math.PI) / 180;
export const wrapAngle = (a) => Math.atan2(Math.sin(a), Math.cos(a));

/** Robot-frame point → room. */
export function toRoom(pose, p) {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  return [pose.x + c * p[0] - s * p[1], pose.y + s * p[0] + c * p[1], pose.z + (p[2] ?? 0)];
}

/** Room point → robot frame. */
export function toRobot(pose, r) {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  const dx = r[0] - pose.x, dy = r[1] - pose.y;
  return [c * dx + s * dy, -s * dx + c * dy, (r[2] ?? 0) - pose.z];
}

/** A robot-frame AABB rotated by the pose into a room AABB (conservative). */
export function boxToRoom(pose, b) {
  const xs = [], ys = [];
  for (const x of [b[0], b[3]]) for (const y of [b[1], b[4]]) {
    const p = toRoom(pose, [x, y, 0]);
    xs.push(p[0]); ys.push(p[1]);
  }
  return [Math.min(...xs), Math.min(...ys), b[2] + pose.z, Math.max(...xs), Math.max(...ys), b[5] + pose.z];
}

/** Interpenetration volume of two boxes, ignoring contact shallower than TOUCH. */
export function overlapVolume(a, b, touch = TOUCH) {
  let v = 1;
  for (let i = 0; i < 3; i++) {
    const d = Math.min(a[i + 3], b[i + 3]) - Math.max(a[i], b[i]);
    if (d <= touch) return 0;
    v *= d;
  }
  return v;
}

function clashes(robotBoxes, envBoxes) {
  const hits = [];
  let volume = 0;
  for (const rb of robotBoxes) {
    for (const eb of envBoxes) {
      const v = overlapVolume(rb, eb.box);
      if (v > 0) { volume += v; if (!hits.includes(eb.name)) hits.push(eb.name); }
    }
  }
  return { volume, hits };
}

/** Where a fixed robot's base would sit, ignoring the rest of the robot (robot frame). */
export function baseSupportHeight(profile) {
  // The base's lowest point when the base reaches below the model origin, and the
  // model origin otherwise. The second case is a robot whose base floats above its own
  // origin (a hand, a camera): it hovers rather than being pushed down into the table.
  return Math.min(0, profile.rootZMin);
}

/**
 * Height (robot frame) at which a fixed robot's support surface must sit: under the
 * base, and under anything else that reaches lower at home. UR10e's shoulder capsule
 * dips 27 mm below its mounting face; a hand's fingertips hang below its palm. Under
 * the base alone, those started 13-27 mm inside the table.
 */
export function supportHeight(profile) {
  return Math.min(baseSupportHeight(profile), profile.zMin);
}

/** A fixed robot too tall to stand on a desk (see FLOOR_STANDING_HEIGHT). */
export function isFloorStanding(profile) {
  return profile.baseType === 'fixed' && profile.height - supportHeight(profile) > FLOOR_STANDING_HEIGHT;
}

/**
 * The visual-only riser that fills the gap between the support and a base lifted by
 * geometry reaching below it, or null. Visual only: the robot is welded to the world
 * and needs no support, and a collision riser would meet the very geometry that
 * caused the lift.
 */
export function riserFor(profile) {
  const top = baseSupportHeight(profile);
  const bottom = supportHeight(profile);
  if (top - bottom < RISER_MIN) return null;
  return {
    type: 'cylinder',
    pos: [profile.baseCenter[0], profile.baseCenter[1], (top + bottom) / 2],
    size: [profile.baseRadius, (top - bottom) / 2],
  };
}

/**
 * Every candidate pose for this robot in this room, best first, each with its clash
 * report. The caller takes the first clear one (choosePlacement) or walks the list
 * when MuJoCo's contact check rejects one.
 */
export function placementCandidates(profile, env, envBoxes) {
  const out = [];
  const onSurface = profile.baseType === 'fixed' && !isFloorStanding(profile);

  if (onSurface) {
    const zSupport = supportHeight(profile);
    // With no measured working direction (profile.manipSource "default +x": a
    // symmetric bimanual rig like aloha, whose arms face each other across its own
    // middle), every quarter turn is equally plausible, so all four are candidates and
    // the fit ranking picks. Facing +x alone put aloha's 1.33 m frame across a 0.8 m
    // desk and 93 mm into the wall behind it.
    const turns = String(profile.manipSource || '').startsWith('default') ? [0, 90, 180, 270] : [0];
    for (const ws of env.workstations) {
      const edge = EDGES[ws.approach];
      if (!edge) continue;
      const facing = Math.atan2(edge.normal[1], edge.normal[0]);
      for (const turn of turns) {
        const yaw = wrapAngle(facing - profile.manipDir + deg(turn));
        const pedestal = ws.mount === 'pedestal';
        const setback = pedestal
          ? -(profile.baseRadius + PEDESTAL_GAP)
          : profile.baseRadius + EDGE_GAP;
        for (const f of ws.along || [0.5]) {
          const e = edge.point(ws.rect, f);
          // Place the base centre (not the model origin) at the mount point.
          const bx = e[0] + edge.normal[0] * setback;
          const by = e[1] + edge.normal[1] * setback;
          const c = Math.cos(yaw), s = Math.sin(yaw);
          const ox = bx - (c * profile.baseCenter[0] - s * profile.baseCenter[1]);
          const oy = by - (s * profile.baseCenter[0] + c * profile.baseCenter[1]);
          const pose = { x: ox, y: oy, z: ws.top - zSupport, yaw };
          const robotBoxes = profile.boxes.map((b) => boxToRoom(pose, b));
          const ped = pedestal ? pedestalFor(profile, pose, ws) : null;
          const all = ped ? [...robotBoxes, ped.roomBox] : robotBoxes;
          const report = clashes(all, envBoxes);
          // A base hanging off the edge of the table it stands on is not a placement.
          let offSurface = 0;
          if (!pedestal) {
            for (const b of profile.baseBoxes.map((bb) => boxToRoom(pose, bb))) {
              offSurface += Math.max(0, ws.rect[0] - b[0] - 0.01) + Math.max(0, b[3] - ws.rect[2] - 0.01)
                + Math.max(0, ws.rect[1] - b[1] - 0.01) + Math.max(0, b[4] - ws.rect[3] - 0.01);
            }
          }
          out.push({
            kind: 'workstation', slotId: ws.id, slotLabel: ws.label, mount: ws.mount || 'surface',
            surfaceId: ws.id, pose, along: f, turn, camera: ws.camera, pedestal: ped, riser: riserFor(profile),
            clash: report.volume, clashWith: report.hits, offSurface,
          });
        }
      }
    }
  } else {
    const surfaces = surfacesOf(env);
    for (const area of env.floorAreas) {
      const facing = deg(area.facing ?? 90);
      const yaw = wrapAngle(facing - profile.manipDir);
      const ux = Math.cos(facing), uy = Math.sin(facing);
      // Offsets along the facing direction, from the area's centre. A robot that works
      // at a surface steps up to it first — base edge FLOOR_GAP from the surface edge,
      // as far as the area allows — then back; anything else starts at the centre.
      const offsets = [];
      const served = area.serves ? surfaces.find((sf) => sf.id === area.serves) : null;
      const entry = served ? rayEntry(served.rect, area.center, [ux, uy]) : null;
      if (entry !== null) {
        const ahead = Math.min(area.radius, Math.max(0, entry - profile.baseRadius - FLOOR_GAP));
        for (let d = ahead; d > 1e-9; d -= 0.1) offsets.push(Math.round(d * 100) / 100);
      }
      offsets.push(0);
      for (let d = 0.1; d <= area.radius + 1e-9; d += 0.1) offsets.push(-Math.round(d * 100) / 100);
      for (const off of offsets) {
        const bx = area.center[0] + ux * off;
        const by = area.center[1] + uy * off;
        const c = Math.cos(yaw), s = Math.sin(yaw);
        const ox = bx - (c * profile.baseCenter[0] - s * profile.baseCenter[1]);
        const oy = by - (s * profile.baseCenter[0] + c * profile.baseCenter[1]);
        // The floor (room z = 0) meets the robot's lowest point.
        const pose = { x: ox, y: oy, z: -profile.zMin, yaw };
        const report = clashes(profile.boxes.map((b) => boxToRoom(pose, b)), envBoxes);
        out.push({
          kind: 'floor', slotId: area.id, slotLabel: area.label, mount: 'floor',
          surfaceId: area.serves || null, pose, offset: off, camera: area.camera,
          clash: report.volume, clashWith: report.hits, offSurface: 0,
        });
      }
    }
  }
  return out;
}

function pedestalFor(profile, pose, ws) {
  // A cylinder, so its room footprint is the same at any yaw and the clearance box
  // is exact rather than a rotated square's bounding box.
  const radius = profile.baseRadius + PEDESTAL_MARGIN;
  const zTop = supportHeight(profile);                 // robot frame
  const height = ws.top;                               // from the floor to the surface height
  const c = toRoom(pose, [profile.baseCenter[0], profile.baseCenter[1], 0]);
  return {
    // robot frame, for the composer
    type: 'cylinder',
    pos: [profile.baseCenter[0], profile.baseCenter[1], zTop - height / 2],
    size: [radius, height / 2],
    // room frame, for clearance
    roomBox: [c[0] - radius, c[1] - radius, 0, c[0] + radius, c[1] + radius, ws.top - TOUCH * 2],
  };
}

/**
 * Candidates in the order to try them: box-clear ones in slot order, then the rest
 * by how much they overlap. The loader compiles the first and walks this list while
 * MuJoCo reports the robot starting inside the room.
 */
export function rankCandidates(candidates) {
  const fits = (c) => c.offSurface < 0.02;
  const clear = candidates.filter((c) => c.clash === 0 && fits(c));
  const rest = candidates.filter((c) => !(c.clash === 0 && fits(c)))
    .sort((a, b) => (fits(b) - fits(a)) || (a.clash - b.clash) || (a.offSurface - b.offSurface));
  return [...clear, ...rest];
}

/** The best candidate, the ranked list, and any warning boxes can state with certainty. */
export function choosePlacement(profile, env, envBoxes) {
  const candidates = rankCandidates(placementCandidates(profile, env, envBoxes));
  if (!candidates.length) {
    throw new Error(`${env.label} has no slot for a ${profile.baseType} robot.`);
  }
  const chosen = candidates[0];
  const warnings = [];
  // Overhang is geometry, not contact: MuJoCo will never report it, so say it here.
  if (chosen.offSurface >= 0.02) {
    warnings.push(`This robot's base is wider than the ${chosen.slotLabel}; it overhangs the edge.`);
  }
  return { chosen, candidates, warnings };
}

// ─── task props ─────────────────────────────────────────────────────────────

function insideRect(rect, p, margin) {
  return p[0] >= rect[0] + margin && p[0] <= rect[2] - margin && p[1] >= rect[1] + margin && p[1] <= rect[3] - margin;
}

const propRadius = (prop) => (prop.type === 'cylinder' || prop.type === 'sphere' ? prop.size[0] : Math.hypot(prop.size[0], prop.size[1]));
const propHalfHeight = (prop) => (prop.type === 'box' ? prop.size[2] : prop.type === 'sphere' ? prop.size[0] : prop.size[1]);

/** Distance along a room ray from p in direction u until it enters rect, or null. */
function rayEntry(rect, p, u) {
  let t0 = 0, t1 = Infinity;
  for (let i = 0; i < 2; i++) {
    const lo = rect[i], hi = rect[i + 2];
    if (Math.abs(u[i]) < 1e-9) {
      if (p[i] < lo || p[i] > hi) return null;
    } else {
      let a = (lo - p[i]) / u[i], b = (hi - p[i]) / u[i];
      if (a > b) [a, b] = [b, a];
      t0 = Math.max(t0, a); t1 = Math.min(t1, b);
    }
  }
  return t0 <= t1 ? t0 : null;
}

/**
 * Task props on the robot's work surface, within its reach, in the robot's frame.
 * Sized for an ~0.85 m arm and scaled down (never up) for smaller robots, so an
 * SO-101 gets objects it could plausibly grasp.
 */
export function planProps(profile, env, chosen, envBoxes, takenNames = new Set()) {
  const notes = [];
  if (!chosen.surfaceId) return { props: [], notes, surface: null };
  const surface = surfacesOf(env).find((s) => s.id === chosen.surfaceId);
  if (!surface) return { props: [], notes, surface: null };

  const pose = chosen.pose;
  const scale = Math.max(0.5, Math.min(1, profile.reach / 0.85));
  const heading = pose.yaw + profile.manipDir;                  // room heading of the work direction
  const u = [Math.cos(heading), Math.sin(heading)];
  const v = [-u[1], u[0]];
  const base = toRoom(pose, [profile.baseCenter[0], profile.baseCenter[1], 0]);

  let start;
  if (chosen.kind === 'workstation') {
    start = Math.max(profile.baseRadius + 0.10, Math.min(0.55 * profile.reach, 0.8 * profile.reach));
  } else {
    const entry = rayEntry(surface.rect, [base[0], base[1]], u);
    if (entry === null) {
      notes.push(`The ${surface.label} is not in front of the robot, so no task objects were placed.`);
      return { props: [], notes, surface };
    }
    start = entry + 0.12 * scale + 0.04;
    if (start > profile.reach * 1.05) {
      notes.push(`The ${surface.label} is beyond this robot's reach (${profile.reach.toFixed(2)} m); task objects were placed at its edge anyway.`);
    }
  }

  const lateral = [0, 0.14 * scale, -0.14 * scale];
  const robotRoomBoxes = profile.boxes.map((b) => boxToRoom(pose, b));
  const placed = [];
  const props = [];
  env.props.forEach((tpl, i) => {
    const prop = {
      ...tpl,
      size: tpl.size.map((s) => Math.round(s * scale * 10000) / 10000),
      mass: Math.round(tpl.mass * scale ** 3 * 1000) / 1000,
    };
    const r = propRadius(prop);
    const hh = propHalfHeight(prop);
    // Distances to try along the work direction: for a mounted arm, from the preferred
    // radius inward toward the base and then outward; for a robot on the floor, from
    // the surface edge deeper into the surface.
    const tries = [];
    if (chosen.kind === 'workstation') {
      const inner = profile.baseRadius + r + 0.03;
      for (let d = start; d >= inner - 1e-9; d -= 0.04) tries.push(d);
      for (let d = start + 0.04; d <= Math.max(start, 0.95 * profile.reach); d += 0.04) tries.push(d);
    } else {
      // Deeper into the surface, but never past the arm's reach: an object it cannot
      // touch is a broken task, not a hard one.
      const far = Math.max(start, Math.min(start + 0.4, 0.95 * profile.reach));
      for (let d = start; d <= far + 1e-9; d += 0.04) tries.push(d);
    }
    let at = null;
    for (const d of tries) {
      const p = [base[0] + u[0] * d + v[0] * lateral[i % lateral.length], base[1] + u[1] * d + v[1] * lateral[i % lateral.length]];
      if (!insideRect(surface.rect, p, r + 0.02)) continue;
      const box = [p[0] - r, p[1] - r, surface.top + 0.001, p[0] + r, p[1] + r, surface.top + 2 * hh];
      const hitsEnv = envBoxes.some((eb) => overlapVolume(box, eb.box, 0.001) > 0);
      const hitsRobot = robotRoomBoxes.some((rb) => overlapVolume(box, rb, 0.001) > 0);
      const hitsProp = placed.some((pb) => overlapVolume(box, pb, 0.0) > 0);
      if (hitsEnv || hitsRobot || hitsProp) continue;
      at = p; placed.push(box);
      break;
    }
    if (!at) { notes.push(`No room for the ${prop.name} on the ${surface.label} within reach.`); return; }
    let name = prop.name;
    for (let k = 2; takenNames.has(name); k++) name = `${prop.name}_${k}`;
    takenNames.add(name);
    // Flush with the surface. Even 0.5 mm of air is a fall: every prop then started
    // at 0.099 m/s, sqrt(2 g h), and failed the gate's at-rest check (measured).
    const local = toRobot(pose, [at[0], at[1], surface.top + hh]);
    props.push({ ...prop, name, pos: local, yaw: wrapAngle(profile.manipDir) });
  });
  return { props, notes, surface };
}

/**
 * Camera in the robot frame: looks from the slot's chosen side at the work area.
 * Returns MuJoCo coordinates; the caller swizzles for three.js.
 */
export function planCamera(profile, chosen, props, surface) {
  const pose = chosen.pose;
  let target;
  if (props.length) {
    const c = props.reduce((acc, p) => [acc[0] + p.pos[0], acc[1] + p.pos[1], acc[2] + p.pos[2]], [0, 0, 0]);
    target = c.map((v) => v / props.length);
  } else if (chosen.kind === 'workstation') {
    const d = 0.4 * profile.reach;
    target = [Math.cos(profile.manipDir) * d, Math.sin(profile.manipDir) * d, supportHeight(profile) + 0.15];
  } else {
    target = [profile.baseCenter[0], profile.baseCenter[1], profile.zMin + Math.max(0.3, 0.5 * (profile.height - profile.zMin))];
  }
  const size = Math.max(profile.reach, profile.footprintRadius, profile.height - profile.zMin, 0.5);
  const dist = Math.max(1.4, Math.min(4.5, 2.3 * size));
  const az = deg(chosen.camera?.azimuth ?? -60) - pose.yaw;    // room azimuth → robot frame
  const el = deg(chosen.camera?.elevation ?? 30);
  const position = [
    target[0] + dist * Math.cos(el) * Math.cos(az),
    target[1] + dist * Math.cos(el) * Math.sin(az),
    target[2] + dist * Math.sin(el),
  ];
  return { position, target, surface: surface ? surface.id : null };
}
