// Offline tests for environment composition: room-file rules, the frame maths,
// placement against synthetic robot profiles, task props, and a full apply of an
// uploaded robot (the one robot source that needs no network).
//
//   npm run test:env
//
// The network-backed health gate over the real robot packs is test:env:gate.

import fs from 'node:fs';
import { fileURLToPath } from 'node:url';

import { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk, ENV_DIR, freeBodies } from './envHarness.mjs';
import { readFixtures } from '../examples/utils/fixtures.js';
import { ENVIRONMENTS, ENVIRONMENT_IDS, getEnvironment, surfacesOf } from '../examples/environments/environments.js';
import {
  parseRoomXml, composeEnvironmentXml, cleanRobotXml, robotProbeXml, primitiveInertia, sceneSettingsXml,
} from '../examples/utils/environmentComposer.js';
import {
  toRoom, toRobot, placementCandidates, choosePlacement, planProps, planCamera, supportHeight, rankCandidates,
  riserFor, isFloorStanding, standFor, standBoxes, boxToRoom,
} from '../examples/utils/placement.js';
import { measureRobotProfile, ProfileUnsupportedError, geomBox, geomWorldBox } from '../examples/utils/robotProfile.js';
import {
  applyEnvironment, readEnvironmentMeta, clearUploadEnvironment, ENV_ENTRY, ENV_META, ENV_ROBOT_COPY,
  explainMemoryError,
} from '../examples/utils/environmentLoader.js';
import { readNames, compileModel } from '../examples/mujocoUtils.js';
import { extractAndStripKeyframes, getRobotManifest } from '../examples/utils/robotPacks.js';

let failures = 0;
let passes = 0;
const ok = (m) => { passes++; console.log(`  ok    ${m}`); };
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const near = (a, b, tol = 1e-9) => Math.abs(a - b) <= tol;
const throws = (fn, pattern) => {
  try { fn(); return false; } catch (e) { return pattern ? pattern.test(e.message) : true; }
};

// ── room files ───────────────────────────────────────────────────────────────
console.log('room files');
for (const id of ENVIRONMENT_IDS) {
  const env = ENVIRONMENTS[id];
  const xml = fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8');
  let parsed = null;
  try { parsed = parseRoomXml(xml, env.file); } catch (e) { bad(`${env.file} breaks a room rule: ${e.message}`); }
  if (parsed) ok(`${env.file} follows the room rules`);
  // Every slot's surface must exist in the room file as something to stand on.
  for (const s of surfacesOf(env)) {
    check(s.rect[0] < s.rect[2] && s.rect[1] < s.rect[3] && s.top > 0, `${id}/${s.id}: rect and top are well formed`);
  }
  check(env.props.length >= 2, `${id}: has task props`);
  check(env.workstations.length >= 1 && env.floorAreas.length >= 1, `${id}: has slots for fixed and mobile robots`);
}
// Positive controls: each rule must reject the file that breaks it.
const FLOOR = '<geom name="rs_env_floor" type="plane" size="1 1 .1"/>';
const goodRoom = `<mujoco><worldbody>${FLOOR}<geom name="rs_env_a" type="box" size="1 1 1"/></worldbody></mujoco>`;
check(!throws(() => parseRoomXml(goodRoom)), 'a minimal rule-following room parses (must happen)');
for (const [label, xml, re] of [
  ['an unprefixed name', '<mujoco><worldbody><geom name="table" type="box" size="1 1 1"/></worldbody></mujoco>', /rs_env_/],
  ['euler angles', '<mujoco><worldbody><geom name="rs_env_a" euler="0 0 90" type="box" size="1 1 1"/></worldbody></mujoco>', /quat/],
  ['a <compiler>', '<mujoco><compiler angle="radian"/><worldbody/></mujoco>', /compiler/],
  ['an <option>', '<mujoco><option timestep="0.01"/><worldbody/></mujoco>', /option/],
  ['a <default>', '<mujoco><default><geom rgba="1 0 0 1"/></default><worldbody/></mujoco>', /default/],
  ['an <include>', '<mujoco><include file="x.xml"/><worldbody/></mujoco>', /include/],
  ['a texture file', '<mujoco><asset><texture name="rs_env_t" file="wood.png"/></asset><worldbody/></mujoco>', /file/],
  ['a moving body with no <inertial>', '<mujoco><worldbody><body name="rs_env_b"><freejoint/><geom type="box" size=".1 .1 .1" mass="1"/></body></worldbody></mujoco>', /inertial/],
  ['a hinged body with no <inertial>', '<mujoco><worldbody><body name="rs_env_b"><joint type="hinge"/><geom type="box" size=".1 .1 .1"/><body name="rs_env_c"><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body></body></worldbody></mujoco>', /rs_env_b/],
  ['no floor', '<mujoco><worldbody><geom name="rs_env_a" type="box" size="1 1 1"/></worldbody></mujoco>', /rs_env_floor/],
  ['a floor under another name', '<mujoco><worldbody><geom name="rs_env_ground" type="plane" size="1 1 .1"/></worldbody></mujoco>', /rs_env_floor/],
  ['two planes', `<mujoco><worldbody>${FLOOR}<geom name="rs_env_wall" type="plane" size="1 1 .1"/></worldbody></mujoco>`, /exactly one plane/],
]) {
  check(throws(() => parseRoomXml(xml), re), `a room with ${label} is rejected`);
}
check(!throws(() => parseRoomXml(`<mujoco><worldbody>${FLOOR}<body name="rs_env_b"><freejoint/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="box" size=".1 .1 .1"/></body></worldbody></mujoco>`)),
  'a moving body with its own <inertial> parses (must happen)');
check(!throws(() => parseRoomXml(`<mujoco><!-- euler="0 0 1" name="x" --><worldbody>${FLOOR}</worldbody></mujoco>`)),
  'rules ignore text inside comments');
// Moving parts: a slide joint with limits and damping, and excludes between room bodies.
const drawerRoom = (joint, contact = '<contact><exclude body1="world" body2="rs_env_d"/></contact>') => `<mujoco><worldbody>${FLOOR}
  <body name="rs_env_d"><joint name="rs_env_d_slide" ${joint}/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/><geom type="box" size=".1 .1 .1"/></body>
  </worldbody>${contact}</mujoco>`;
const goodJoint = 'type="slide" axis="0 -1 0" limited="true" range="0 0.4" damping="10"';
let drawerParsed = null;
check(!throws(() => { drawerParsed = parseRoomXml(drawerRoom(goodJoint)); }) && drawerParsed.excludes.length === 1,
  'a limited, damped slide joint and an exclude against the world parse (must happen)');
for (const [label, xml, re] of [
  ['a hinge', drawerRoom('type="hinge" limited="true" range="0 90" damping="1"'), /slide/],
  ['a joint with no type (MuJoCo would make it a hinge)', drawerRoom('limited="true" range="0 1" damping="1"'), /slide/],
  ['a slide without limited="true"', drawerRoom('type="slide" range="0 0.4" damping="10"'), /limited/],
  ['a slide with a backwards range', drawerRoom('type="slide" limited="true" range="0.4 0" damping="10"'), /range/],
  ['a slide with no damping', drawerRoom('type="slide" limited="true" range="0 0.4"'), /damping/],
  ['an exclude naming a robot body', drawerRoom(goodJoint, '<contact><exclude body1="link7" body2="rs_env_d"/></contact>'), /rs_env_ bodies or world/],
  ['a contact pair', drawerRoom(goodJoint, '<contact><pair geom1="rs_env_floor" geom2="rs_env_floor"/></contact>'), /only hold <exclude>/],
]) {
  check(throws(() => parseRoomXml(xml), re), `a room with ${label} is rejected`);
}

// ── frame maths ──────────────────────────────────────────────────────────────
console.log('frame maths');
{
  const pose = { x: 1.3, y: -0.7, z: 0.9, yaw: 2.1 };
  const p = [0.4, -0.2, 0.15];
  const back = toRobot(pose, toRoom(pose, p));
  check(back.every((v, i) => near(v, p[i], 1e-12)), 'toRobot inverts toRoom');
  const origin = toRoom(pose, [0, 0, 0]);
  check(near(origin[0], 1.3) && near(origin[1], -0.7) && near(origin[2], 0.9), 'the robot origin lands at the pose');

  // The composed <frame> must map a room point to exactly toRobot(point).
  const env = getEnvironment('kitchen');
  const xml = composeEnvironmentXml({
    robotFile: 'robot.xml', robotLabel: 'test', env,
    roomXml: fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8'),
    chosen: { kind: 'workstation', slotLabel: 'island', pose, pedestal: null }, props: [],
  });
  const fm = /<frame name="rs_env" childclass="rs_env" pos="([^"]+)" quat="([^"]+)"/.exec(xml);
  check(!!fm, 'the room is wrapped in the rs_env frame');
  const fpos = fm[1].split(' ').map(Number);
  const [w, , , qz] = fm[2].split(' ').map(Number);
  const ang = 2 * Math.atan2(qz, w);
  const room = [-1.2, 0.8, 0.9];
  const viaFrame = [
    fpos[0] + Math.cos(ang) * room[0] - Math.sin(ang) * room[1],
    fpos[1] + Math.sin(ang) * room[0] + Math.cos(ang) * room[1],
    fpos[2] + room[2],
  ];
  const expected = toRobot(pose, room);
  check(viaFrame.every((v, i) => near(v, expected[i], 2e-6)), 'the frame maps a room point to toRobot(point)');

  const firstElement = /<mujoco[^>]*>\s*<(\w+)[^>]*>/.exec(xml);
  check(firstElement && firstElement[1] === 'include' && /<include file="robot.xml"\/>/.test(xml),
    'the robot <include> is the first element (applyHomePose writes the leading slots)');
  const bare = xml.replace(/<!--[\s\S]*?-->/g, '');
  check(!/<option\b|<compiler\b/.test(bare), 'the composed scene sets no option/compiler: the robot keeps its own');
  // Its one <default> holds only the room's class; nothing at the main level, which
  // would change the robot's own geoms.
  const defaults = /<default>\s*<default class="rs_env">[\s\S]*?<\/default>\s*<\/default>/.exec(bare);
  check(defaults && (bare.match(/<default\b/g) || []).length === 2,
    'the composed scene\'s only default is the room\'s own rs_env class, nothing at the main level');
  check(/<frame name="rs_env" childclass="rs_env"/.test(bare), 'the room frame uses the rs_env class');
  const again = composeEnvironmentXml({
    robotFile: 'robot.xml', robotLabel: 'test', env,
    roomXml: fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8'),
    chosen: { kind: 'workstation', slotLabel: 'island', pose, pedestal: null }, props: [],
  });
  check(again === xml, 'composition is deterministic (the parity fixtures hash it)');
  check(!/--/.test(xml.slice(xml.indexOf('<!--') + 4, xml.indexOf('-->'))), 'the header comment has no double hyphen');
  const odd = composeEnvironmentXml({
    robotFile: 'robot.xml', robotLabel: 'my--robot "x"', env,
    roomXml: fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8'),
    chosen: { kind: 'workstation', slotLabel: 'island', pose, pedestal: null }, props: [],
  });
  check(!/--/.test(odd.slice(odd.indexOf('<!--') + 4, odd.indexOf('-->'))) && /model="[^"]*&quot;x&quot;"/.test(odd),
    'an upload label with "--" and quotes cannot break the comment or the model attribute');
}

// ── placement with synthetic profiles ────────────────────────────────────────
console.log('placement');
const box = (x0, y0, z0, x1, y1, z1) => [x0, y0, z0, x1, y1, z1];
const armProfile = (over = {}) => ({
  version: 2, baseType: 'fixed', nq: 6, nu: 6, nbody: 8,
  boxes: [box(-0.08, -0.08, 0, 0.08, 0.08, 0.1), box(0.05, -0.05, 0.3, 0.45, 0.05, 0.5)],
  baseBoxes: [box(-0.08, -0.08, 0, 0.08, 0.08, 0.1)],
  bounds: box(-0.08, -0.08, 0, 0.45, 0.08, 0.5),
  zMin: 0, rootZMin: 0, height: 0.5, baseCenter: [0, 0], baseRadius: 0.113, footprintRadius: 0.46,
  reach: 0.85, reachHeight: 0.9, asymmetric: false, manipDir: 0, manipSource: 'test',
  ...over,
});
const mobileProfile = (over = {}) => ({
  ...armProfile(), baseType: 'floating', zMin: -0.05, rootZMin: -0.05,
  boxes: [box(-0.17, -0.17, -0.05, 0.17, 0.17, 1.1)], baseBoxes: [box(-0.17, -0.17, -0.05, 0.17, 0.17, 0.3)],
  baseRadius: 0.24, footprintRadius: 0.24, reach: 0.8, manipDir: -Math.PI / 2,
  ...over,
});
{
  const env = getEnvironment('kitchen');
  const roomBoxes = [];      // geometry clearance is the gate's job; these test the maths
  const { chosen } = choosePlacement(armProfile(), env, roomBoxes);
  const ws = env.workstations.find((w) => w.id === chosen.slotId);
  check(chosen.kind === 'workstation' && chosen.mount === 'surface', 'a fixed arm goes to a workstation surface');
  check(near(chosen.pose.z, ws.top), 'its base sits at the surface height');
  const base = toRoom(chosen.pose, [0, 0, 0]);
  check(base[0] > ws.rect[0] && base[0] < ws.rect[2] && base[1] > ws.rect[1] && base[1] < ws.rect[3],
    'its base is on the surface');
  check(near(base[1] - ws.rect[1], 0.113 + 0.02, 1e-9), 'inset from the approach edge by base radius + 2 cm');
  const heading = chosen.pose.yaw + 0;
  check(near(Math.sin(heading), 1, 1e-9), 'its working direction faces across the surface (+y from the south edge)');

  const sunk = armProfile({ rootZMin: -0.03, baseBoxes: [box(-0.08, -0.08, -0.03, 0.08, 0.08, 0.1)] });
  check(near(supportHeight(sunk), -0.03) && near(choosePlacement(sunk, env, roomBoxes).chosen.pose.z, ws.top + 0.03),
    'a base reaching below its origin is raised so its lowest point meets the surface');
  const hovering = armProfile({ rootZMin: 0.04 });
  check(near(supportHeight(hovering), 0), 'a base above its own origin is not pushed into the table');
  check(riserFor(armProfile()) === null && riserFor(sunk) === null, 'no riser when the base is the lowest thing (control)');

  // Geometry below the base (UR10e's shoulder capsule, a hand's fingertips) sets the
  // surface height, and a visual riser fills the gap under the base.
  const dipping = armProfile({ zMin: -0.027 });
  const dip = choosePlacement(dipping, env, roomBoxes).chosen;
  check(near(supportHeight(dipping), -0.027) && near(dip.pose.z, ws.top + 0.027),
    'geometry reaching below the base lifts the robot so its lowest point meets the surface');
  check(dip.riser && near(dip.riser.size[1] * 2, 0.027) && near(dip.riser.pos[2], -0.0135) && near(dip.riser.size[0], 0.113),
    'a riser the width of the base fills the 27 mm gap under it');
  const dipXml = composeEnvironmentXml({ robotFile: 'r.xml', robotLabel: 'r', env, roomXml: fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8'), chosen: dip, props: [] });
  check(/<geom name="rs_env_riser"[^>]*contype="0" conaffinity="0"/.test(dipXml) && /<material name="rs_env_pedestal"/.test(dipXml),
    'the riser is composed visual-only, with its material');
  const hand = armProfile({ rootZMin: -0.03, zMin: -0.044, baseBoxes: [box(-0.08, -0.08, -0.03, 0.08, 0.08, 0.1)] });
  check(near(supportHeight(hand), -0.044) && near(riserFor(hand).size[1] * 2, 0.014),
    'a hand whose fingers hang below its palm hovers with its fingertips on the surface');

  // A base that starts above its own origin hovers over the surface (xarm7's link_base
  // is at z = 0.12). It gets a visual stand; a base at the origin does not (control).
  check(standFor(armProfile()) === null && standFor(sunk) === null, 'no stand when the base rests on the surface (control)');
  const lifted = armProfile({
    rootZMin: 0.12, zMin: 0.12,
    boxes: [box(-0.08, -0.08, 0.12, 0.08, 0.08, 0.25), box(0.05, -0.05, 0.4, 0.45, 0.05, 0.6)],
    baseBoxes: [box(-0.08, -0.08, 0.12, 0.08, 0.08, 0.25)],
  });
  const plinth = standFor(lifted);
  check(plinth?.kind === 'plinth' && near(plinth.geoms[0].pos[2], 0.06) && near(plinth.geoms[0].size[2], 0.06)
    && near(plinth.geoms[0].size[0], 0.08) && near(plinth.geoms[0].size[1], 0.08),
    'a base 120 mm above the surface stands on a plinth of its own footprint, from the surface up to it');
  const liftedChoice = choosePlacement(lifted, env, roomBoxes).chosen;
  check(near(liftedChoice.pose.z, ws.top) && liftedChoice.stand?.kind === 'plinth',
    'the robot is not moved for it: its origin is still at the surface, and the stand is in the candidate');
  // A stand counts as clash with the room. Put a board (a cutting board on a counter)
  // where the chosen plinth stands, below the base: only the stand hits it.
  {
    const pr = boxToRoom(liftedChoice.pose, standBoxes(liftedChoice.stand)[0]);
    const board = { name: 'board', box: [pr[0] + 0.01, pr[1] + 0.01, liftedChoice.pose.z + 0.02, pr[3] - 0.01, pr[4] - 0.01, liftedChoice.pose.z + 0.08] };
    const same = (c) => c.slotId === liftedChoice.slotId && c.along === liftedChoice.along && c.turn === liftedChoice.turn;
    const was = placementCandidates(lifted, env, roomBoxes).find(same);
    const now = placementCandidates(lifted, env, [board]).find(same);
    check(was.clash === 0 && now.standClash > 0 && now.clash === now.standClash && now.clashWith.includes('board'),
      `a plinth through a board on the table is a clash (${(now.standClash * 1e6).toFixed(0)} cm^3), the robot itself clear of it`);
    const moved = choosePlacement(lifted, env, [board]).chosen;
    check(!same(moved) && moved.clash === 0, `and the robot goes to the next clear slot (${moved.slotId} at ${moved.along}, turn ${moved.turn})`);
  }
  const liftedXml = composeEnvironmentXml({ robotFile: 'r.xml', robotLabel: 'r', env, roomXml: fs.readFileSync(`${ENV_DIR}${env.file}`, 'utf8'), chosen: liftedChoice, props: [] });
  check(/<geom name="rs_env_stand"[^>]*contype="0" conaffinity="0" material="rs_env_pedestal"/.test(liftedXml) && /<material name="rs_env_pedestal"/.test(liftedXml),
    'the stand is composed visual-only, with its material');
  // Links hanging below the base (dynamixel_2r): a plinth would run through them, so a
  // post beside the robot with an arm into the base, clear of every robot box.
  const hangingArm = armProfile({
    rootZMin: 0.5, zMin: 0.1, manipDir: 0,
    boxes: [box(-0.05, -0.05, 0.5, 0.05, 0.05, 0.55), box(-0.03, -0.03, 0.1, 0.03, 0.03, 0.5), box(0, -0.03, 0.1, 0.2, 0.03, 0.16)],
    baseBoxes: [box(-0.05, -0.05, 0.5, 0.05, 0.05, 0.55)],
  });
  const clamp = standFor(hangingArm);
  const post = clamp?.geoms[1];
  check(clamp?.kind === 'clamp' && post.pos[0] < -0.05 && near(post.pos[2] - post.size[1], 0) && near(post.pos[2] + post.size[1], 0.53),
    'links hanging under the base get a clamp: a post behind the robot from the surface to just above the base underside');
  check(hangingArm.boxes.every((b) => post.pos[0] + post.size[0] <= b[0] || post.pos[0] - post.size[0] >= b[3]),
    'the post clears every part of the robot');
  const armBox = standBoxes(clamp)[2];
  check(armBox[3] <= -0.04 && armBox[3] >= -0.05, `the arm meets the base's side (ends at x ${armBox[3].toFixed(3)}), not its centre through the hanging links`);
  check(hangingArm.boxes.slice(1).every((b) => !(armBox[0] < b[3] && armBox[3] > b[0] && armBox[2] < b[5] - 5e-4 && armBox[5] > b[2] + 5e-4)),
    'and passes through none of them');
  // Something of the robot behind the base at the arm's height: the post moves to a side
  // where the arm meets only the base. Control: the profile without it is clamped behind.
  const tail = armProfile({
    ...hangingArm,
    boxes: [...hangingArm.boxes, box(-0.2, -0.02, 0.49, -0.05, 0.02, 0.56)],
  });
  const tailStand = standFor(tail);
  const tailArm = standBoxes(tailStand)[2];
  check(tailStand?.kind === 'clamp' && Math.abs(tailStand.geoms[1].pos[1]) > 0.05 && tailArm[0] > -0.06,
    `a part sticking out behind at the arm's height moves the post to a side (post at y ${tailStand?.geoms[1].pos[1].toFixed(3)})`);
  check(clamp.geoms[1].pos[0] < -0.05 && Math.abs(clamp.geoms[1].pos[1]) < 1e-9, 'control: without that part the post is behind');
  check(standFor(hangingArm, () => false) === null, 'with nowhere on the surface for the post, no stand (the robot is left as it is)');
  const sideways = standFor(hangingArm, (p) => p[1] > 0.05);
  check(sideways?.kind === 'clamp' && sideways.geoms[1].pos[1] > 0.05, 'when behind is off the surface, the post goes to a side that is on it');
  // On a pedestal (warehouse) the disk has no room for the post: it stands on the floor
  // beside the pedestal, foot plate clear of it, when the room is clear there.
  const floor = { z: -0.8, clearRadius: 0.08, ok: () => true };
  const onFloor = standFor(hangingArm, () => false, floor);
  const [fFoot, fPost] = onFloor?.geoms || [];
  check(onFloor?.kind === 'clamp' && near(fFoot.pos[2] - fFoot.size[1], -0.8) && near(fPost.pos[2] - fPost.size[1], -0.8)
    && near(fPost.pos[2] + fPost.size[1], 0.53) && Math.hypot(fFoot.pos[0], fFoot.pos[1]) - fFoot.size[0] >= 0.08,
    'beside a pedestal the post stands on the floor, its foot clear of the pedestal, up to just above the base');
  const blocked = [];
  check(standFor(hangingArm, () => false, { ...floor, ok: (p) => { blocked.push(p); return false; } }) === null && blocked.length === 4,
    'control: with the room in the way on every side, no stand (each side was tried)');
  check(standFor(hangingArm, () => true, floor)?.geoms[0].pos[2] === standFor(hangingArm)?.geoms[0].pos[2],
    'a post that fits on the surface stays there even when a floor is offered');
  // A base above its origin with a part reaching below the origin: the surface is at
  // supportHeight (-0.03 here), and the stand must start there, not at the origin.
  const dangling = armProfile({
    rootZMin: 0.3, zMin: -0.03, manipDir: 0,
    boxes: [box(-0.05, -0.05, 0.3, 0.05, 0.05, 0.35), box(-0.02, -0.02, -0.03, 0.02, 0.02, 0.3)],
    baseBoxes: [box(-0.05, -0.05, 0.3, 0.05, 0.05, 0.35)],
  });
  const dStand = standFor(dangling);
  const dFoot = dStand?.geoms[0];
  check(near(supportHeight(dangling), -0.03) && dStand?.kind === 'clamp' && near(dFoot.pos[2] - dFoot.size[1], -0.03),
    'a stand starts on the surface (supportHeight), not at the model origin above it');
  const dChoice = choosePlacement(dangling, env, roomBoxes).chosen;
  check(dChoice.stand?.kind === 'clamp' && dChoice.riser === null, 'with a clamp there is no riser stub under the base as well');

  // A symmetric bimanual rig (aloha: 1.33 m along x, arms facing each other) has no
  // measured working direction; its long axis must be allowed to run along the desk.
  const rig = armProfile({
    manipSource: 'default +x', manipDir: 0, baseRadius: 0.68, footprintRadius: 0.68,
    boxes: [box(-0.666, -0.12, 0.02, 0.666, 0.083, 0.56)], baseBoxes: [box(-0.666, -0.12, 0.02, 0.666, 0.083, 0.1)],
  });
  const lr = getEnvironment('living_room');
  const rigCands = placementCandidates(rig, lr, []);
  const rigChoice = choosePlacement(rig, lr, []).chosen;
  check(new Set(rigCands.map((c) => c.turn)).size === 4, 'a robot with no measured working direction gets all four quarter turns as candidates');
  check(rigChoice.offSurface < 0.02 && Math.abs(Math.sin(rigChoice.pose.yaw)) > 0.99,
    `the rig is turned so its long axis runs along the ${rigChoice.slotLabel} and its base fits on it`);
  const armCands = placementCandidates(armProfile(), lr, []);
  check(armCands.every((c) => c.turned === (c.turn !== 0)) && choosePlacement(armProfile(), lr, []).chosen.turn === 0,
    'an arm with a measured working direction faces the surface; its quarter turns are only a fallback (control)');
  check(rigCands.every((c) => !c.turned), 'with no measured direction, no turn is a fallback');
  // The same rig with a measured direction across it (trossen_wxai: two bases 0.92 m
  // apart, arms facing each other) fits no surface facing it, so the fallback is used.
  const measuredRig = { ...rig, manipSource: 'end effector at home' };
  const mChoice = choosePlacement(measuredRig, lr, []).chosen;
  const facingOnly = rankCandidates(placementCandidates(measuredRig, lr, []).filter((c) => !c.turned));
  check(facingOnly[0].offSurface >= 0.02 && mChoice.turned && mChoice.offSurface < 0.02,
    `a rig that overhangs every surface facing it is turned to fit (${mChoice.slotLabel}, turn ${mChoice.turn}; facing overhangs ${Math.round(facingOnly[0].offSurface * 1000)} mm)`);

  // A fixed robot far taller than a desk stands on the floor instead (google_robot).
  const tall = armProfile({ height: 1.78, boxes: [box(-0.4, -0.4, 0, 0.4, 0.4, 1.78)], baseRadius: 0.44 });
  check(isFloorStanding(tall) && !isFloorStanding(armProfile({ height: 0.9 })), 'a 1.78 m fixed robot is floor-standing; a 0.9 m arm is not');
  const tallChoice = choosePlacement(tall, env, roomBoxes).chosen;
  check(tallChoice.kind === 'floor' && near(tallChoice.pose.z, 0), 'a floor-standing fixed robot is placed in a floor area, on the floor');

  const turned = choosePlacement(armProfile({ manipDir: Math.PI / 2 }), env, roomBoxes).chosen;
  check(near(Math.sin(turned.pose.yaw + Math.PI / 2), 1, 1e-9), 'an arm that works toward +y is turned to face across too');

  const huge = choosePlacement(armProfile({ baseRadius: 1.2, baseBoxes: [box(-1.2, -1.2, 0, 1.2, 1.2, 0.1)] }), getEnvironment('living_room'), roomBoxes);
  check(huge.warnings.some((w) => /overhangs/.test(w)), 'a base wider than every surface is warned about');

  const mob = choosePlacement(mobileProfile(), env, roomBoxes).chosen;
  check(mob.kind === 'floor' && near(mob.pose.z, 0.05), 'a mobile robot stands on the floor at its lowest point');
  check(near(Math.sin(mob.pose.yaw - Math.PI / 2), 1, 1e-9),
    'a mobile robot turns its arm side toward the surface it serves');
  const served = surfacesOf(env).find((s) => s.id === mob.surfaceId);
  const mbase = toRoom(mob.pose, [0, 0, 0]);
  const area = env.floorAreas.find((a) => a.id === mob.slotId);
  check(Math.hypot(mbase[0] - area.center[0], mbase[1] - area.center[1]) <= area.radius + 1e-9,
    'it stays inside its floor area');
  check(served && served.rect[1] - mbase[1] >= 0.24 + 0.1 - 1e-9 && served.rect[1] - mbase[1] < 0.24 + 0.1 + 0.1 + 1e-9,
    'it steps up to the served surface, base edge 10 cm from it');

  // Ranking: clear before clashing, overhanging last.
  const ranked = rankCandidates([
    { id: 'a', clash: 0.2, offSurface: 0 }, { id: 'b', clash: 0, offSurface: 0.5 },
    { id: 'c', clash: 0.01, offSurface: 0 }, { id: 'd', clash: 0, offSurface: 0 },
  ]);
  check(ranked.map((c) => c.id).join('') === 'dcab', 'candidates rank clear, then least clash, then overhanging');

  // A box in the way of the first slot must push the choice elsewhere (must happen).
  const first = placementCandidates(armProfile(), env, [])[0];
  const blocker = { name: 'rs_env_blocker', box: [first.pose.x - 0.3, first.pose.y - 0.3, 0, first.pose.x + 0.3, first.pose.y + 0.3, 2] };
  const moved = choosePlacement(armProfile(), env, [blocker]).chosen;
  check(moved !== first && (moved.slotId !== first.slotId || moved.along !== first.along),
    'a blocked slot is skipped for a clear one');
}

// ── task props ───────────────────────────────────────────────────────────────
console.log('task props');
for (const id of ENVIRONMENT_IDS) {
  const env = getEnvironment(id);
  for (const [label, profile] of [['0.85 m arm', armProfile()], ['0.38 m arm', armProfile({ reach: 0.38, baseRadius: 0.085 })]]) {
    const { chosen } = choosePlacement(profile, env, []);
    const { props, surface, notes } = planProps(profile, env, chosen, [], new Set(['mug']));
    check(props.length >= 2, `${id}, ${label}: ${props.length} prop(s) placed${notes.length ? ` (${notes.join('; ')})` : ''}`);
    let allIn = true, allReach = true, flush = true, apart = true;
    for (const p of props) {
      const r = toRoom(chosen.pose, p.pos);
      if (!(r[0] > surface.rect[0] && r[0] < surface.rect[2] && r[1] > surface.rect[1] && r[1] < surface.rect[3])) allIn = false;
      if (Math.hypot(p.pos[0], p.pos[1]) > profile.reach) allReach = false;
      const hh = p.type === 'box' ? p.size[2] : p.type === 'sphere' ? p.size[0] : p.size[1];
      if (!near(r[2] - hh, surface.top, 1e-6)) flush = false;
    }
    for (let i = 0; i < props.length; i++) for (let j = i + 1; j < props.length; j++) {
      if (Math.hypot(props[i].pos[0] - props[j].pos[0], props[i].pos[1] - props[j].pos[1]) < 0.02) apart = false;
    }
    check(allIn, `${id}, ${label}: every prop is on the surface`);
    check(allReach, `${id}, ${label}: every prop is within reach`);
    check(flush, `${id}, ${label}: every prop rests flush (no air: the gate showed 0.5 mm is a fall)`);
    check(apart, `${id}, ${label}: props do not overlap`);
    check(!props.some((p) => p.name === 'mug'), `${id}, ${label}: a name the robot already uses is not reused`);
    if (label === '0.38 m arm') {
      const tpl = env.props[0];
      const p = props.find((x) => x.name.startsWith(tpl.name)) || props[0];
      check(p.size[0] < tpl.size[0] || p.name !== tpl.name, `${id}: props shrink for a small arm`);
    }
    const cam = planCamera(profile, chosen, props, surface);
    check(cam.position.every(Number.isFinite) && cam.target.every(Number.isFinite)
      && Math.hypot(...cam.position.map((v, i) => v - cam.target[i])) > 1.0, `${id}, ${label}: camera is finite and stands back`);
  }
}

// ── robot file clean-up ──────────────────────────────────────────────────────
console.log('robot clean-up');
check(cleanRobotXml('<mujoco><worldbody><body/></worldbody></mujoco>') === null, 'a robot with no floor is left untouched');
const cleaned = cleanRobotXml('<mujoco><worldbody><geom name="floor" type="plane" size="1 1 .1"/><geom type="plane" size="1 1 .1"></geom><body/></worldbody></mujoco>');
check(cleaned && !/type="plane"/.test(cleaned), 'both forms of ground plane are removed');
check(/<include file="robot.xml"\/>/.test(robotProbeXml('robot.xml')), 'the probe scene includes the robot');

// ── a full apply, with an uploaded robot ─────────────────────────────────────
console.log('apply (upload)');
const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
const FIXTURE = fileURLToPath(new URL('./fixtures/upload_arm/scene.xml', import.meta.url));
for (const d of ['/working/custom_scenes', '/working/custom_scenes/upload_arm']) {
  try { mujoco.FS.mkdir(d); } catch (_) { /* exists */ }
}
mujoco.FS.writeFile('/working/custom_scenes/upload_arm/scene.xml', fs.readFileSync(FIXTURE, 'utf8'));
const memCache = new Map();
const cache = { async get(k) { return memCache.get(k) || null; }, async set(k, v) { memCache.set(k, v); } };
const upload = { kind: 'upload', dir: 'custom_scenes/upload_arm', entry: 'scene.xml', label: 'uploaded arm' };

for (const envId of ENVIRONMENT_IDS) {
  const res = await applyEnvironment(demo, { envId, robot: upload, readRoomXml: readRoomXmlFromDisk, cache });
  check(res.entryXmlPath === `custom_scenes/upload_arm/${ENV_ENTRY}` && demo.params.scene === res.entryXmlPath,
    `${envId}: composed in place beside the upload`);
  check(res.penetrations.available && !res.penetrations.robot.length && !res.penetrations.room.length,
    `${envId}: MuJoCo reports no penetration at spawn`);
  const names = readNames(demo.model, demo.model.name_bodyadr, demo.model.nbody, 'body');
  check(names[1] === 'base', `${envId}: the robot's bodies come first (body 1 is its base)`);
  check(near(demo.simulation.qpos[1], -0.35, 0.05) && near(demo.simulation.ctrl[1], -0.35, 1e-12),
    `${envId}: the upload's keyframe pose was applied as state`);
  check(res.settled.atRest, `${envId}: settled`);
}
{
  const FS = mujoco.FS;
  const copy = new TextDecoder().decode(FS.readFile(`/working/custom_scenes/upload_arm/${ENV_ROBOT_COPY}`))
    .replace(/<!--[\s\S]*?-->/g, '');     // the strip leaves an explanatory comment naming <keyframe>
  check(!/<keyframe/.test(copy) && !/type="plane"/.test(copy), 'the cleaned robot copy has no keyframe and no floor');
  const original = new TextDecoder().decode(FS.readFile('/working/custom_scenes/upload_arm/scene.xml'));
  check(/<keyframe/.test(original), "the user's own file is untouched");
  const meta = readEnvironmentMeta(FS, `custom_scenes/upload_arm/${ENV_ENTRY}`);
  check(meta && meta.envId === ENVIRONMENT_IDS[ENVIRONMENT_IDS.length - 1] && meta.robot.kind === 'upload',
    'robospace_env.json records the room and the robot source');
  check(meta && meta.surface && near(meta.surface.height, 0, 0.003) && meta.surface.corners.length === 4,
    'the work surface is reported in the robot frame, at the base');
  check(meta && meta.props.length >= 1 && meta.props.every((p) => p.pos.length === 3), 'props are reported with robot-frame positions');
  check(readEnvironmentMeta(FS, 'custom_scenes/upload_arm/scene.xml') === null, 'a plain scene has no environment metadata');
  clearUploadEnvironment(FS, 'custom_scenes/upload_arm');
  check(!FS.analyzePath(`/working/custom_scenes/upload_arm/${ENV_META}`).exists
    && FS.analyzePath('/working/custom_scenes/upload_arm/scene.xml').exists, 'choosing None removes only the environment files');
  check(memCache.size === 1, 'the upload profile was measured once and cached (one entry)');
}
// The kitchen drawer: closed at spawn, opens when pulled against its damping, stops at
// its 0.40 m limit, slides through the solid counter (contact excluded) and still
// carries what is put in it (contact with anything else kept).
console.log('kitchen drawer');
{
  await applyEnvironment(demo, { envId: 'kitchen', robot: upload, readRoomXml: readRoomXmlFromDisk, cache });
  const m = demo.model;
  const d = demo.simulation;
  let fx = readFixtures(m, d);
  check(fx.length === 1 && fx[0].name === 'rs_env_drawer' && fx[0].label === 'drawer' && near(fx[0].open_fraction, 0, 1e-6)
    && fx[0].range[0] === 0 && near(fx[0].range[1], 0.4, 1e-12), `one fixture, the drawer, closed at spawn (${JSON.stringify(fx.map((f) => [f.name, f.open_fraction]))})`);
  check(fx[0].grip && fx[0].grip.length === 3, 'with a grip point to hold it by');
  const bodies = readNames(m, m.name_bodyadr, m.nbody, 'body');
  const drawerBody = bodies.indexOf('rs_env_drawer');
  const jq = m.jnt_qposadr[readNames(m, m.name_jntadr, m.njnt, 'joint').indexOf('rs_env_drawer_slide')];
  // Pull along the drawer's own axis (out of the counter) with 40 N for 0.3 s.
  const axisWorld = [0, 0, 0];
  const R = d.xmat.slice(9 * drawerBody, 9 * drawerBody + 9);
  for (let i = 0; i < 3; i++) axisWorld[i] = R[3 * i + 1] * -1;     // body axis (0,-1,0) in world
  const pull = (N, seconds) => {
    for (let i = 0, n = Math.round(seconds / m.opt.timestep); i < n; i++) {
      d.qfrc_applied.fill(0);
      const p = d.xipos.slice(3 * drawerBody, 3 * drawerBody + 3);
      d.applyForce(N * axisWorld[0], N * axisWorld[1], N * axisWorld[2], 0, 0, 0, p[0], p[1], p[2], drawerBody);
      d.step();
    }
    d.qfrc_applied.fill(0);
  };
  pull(15, 0.3);
  const opened = d.qpos[jq];
  const v0 = d.qvel[m.jnt_dofadr[readNames(m, m.name_jntadr, m.njnt, 'joint').indexOf('rs_env_drawer_slide')]];
  check(opened > 0.05 && opened < 0.3 && v0 > 0, `15 N for 0.3 s opens it ${(opened * 100).toFixed(1)} cm, moving at ${v0.toFixed(2)} m/s`);
  for (let i = 0; i < 500; i++) d.step();
  // Let go: damping b and runner friction stop it. Without friction it would coast m v0 / b.
  const coast = d.qpos[jq] - opened;
  const bound = 2.9 * v0 / m.dof_damping[m.jnt_dofadr[readNames(m, m.name_jntadr, m.njnt, 'joint').indexOf('rs_env_drawer_slide')]];
  check(Math.abs(d.qvel[m.jnt_dofadr[readNames(m, m.name_jntadr, m.njnt, 'joint').indexOf('rs_env_drawer_slide')]]) < 1e-3
    && coast > 0.5 * bound && coast < bound,
    `let go, it coasts ${(coast * 100).toFixed(2)} cm and stops: between half and all of m v0 / b = ${(bound * 100).toFixed(2)} cm`);
  pull(200, 1.0);
  fx = readFixtures(m, d);
  check(d.qpos[jq] <= 0.4 + 0.005 && fx[0].open_fraction > 0.97, `pulled hard, it stops at its limit (${(d.qpos[jq] * 100).toFixed(2)} cm, open fraction ${fx[0].open_fraction.toFixed(3)})`);
  const composed = new TextDecoder().decode(mujoco.FS.readFile(`/working/${demo.params.scene}`));
  check(/<contact>\s*<exclude body1="world" body2="rs_env_drawer"\/>\s*<\/contact>/.test(composed), 'the composed scene carries the room\'s exclude');
  check(readFixtures(null, null).length === 0, 'no model: no fixtures');

  // Two variants of the same composed scene, compiled beside it:
  //   no exclude (control): the drawer is held by the counter it sits in;
  //   a 0.3 kg box on the drawer's floor: it rides out with the drawer, so contact with
  //   everything but the room's static geometry is kept.
  const dir = demo.params.scene.replace(/\/[^/]+$/, '');
  const R0 = Array.from(d.xmat.slice(9 * drawerBody, 9 * drawerBody + 9));
  const variant = (file, xml) => {
    mujoco.FS.writeFile(`/working/${dir}/${file}`, xml);
    const vm = compileModel(mujoco, `/working/${dir}/${file}`);
    const vd = new mujoco.Simulation(vm, new mujoco.State(vm));
    vd.forward();
    return [vm, vd];
  };
  const pullIn = (vm, vd, N, seconds) => {
    const b = readNames(vm, vm.name_bodyadr, vm.nbody, 'body').indexOf('rs_env_drawer');
    for (let i = 0, n = Math.round(seconds / vm.opt.timestep); i < n; i++) {
      vd.qfrc_applied.fill(0);
      const p = vd.xipos.slice(3 * b, 3 * b + 3);
      vd.applyForce(N * axisWorld[0], N * axisWorld[1], N * axisWorld[2], 0, 0, 0, p[0], p[1], p[2], b);
      vd.step();
    }
    vd.qfrc_applied.fill(0);
  };
  // Contacts between body b and any other body (the same code must find the box resting
  // on the drawer floor below, or "touches nothing" would pass on a binding that hides contacts).
  const contactsOf = (vm, vd, b) => {
    let n = 0;
    for (let i = 0; i < vd.ncon; i++) {
      const c = vd.contact.get ? vd.contact.get(i) : vd.contact[i];
      if ((vm.geom_bodyid[c.geom1] === b) !== (vm.geom_bodyid[c.geom2] === b)) n++;
    }
    return n;
  };
  const slideOf = (vm, vd) => vd.qpos[vm.jnt_qposadr[readNames(vm, vm.name_jntadr, vm.njnt, 'joint').indexOf('rs_env_drawer_slide')]];
  {
    // Control: the exclude is not what lets the drawer move. Without it, the closed
    // drawer touches no room geometry (the cavity is clean) and the same pull opens it
    // the same distance.
    const [vm, vd] = variant('no_exclude.xml', composed.replace(/<contact>\s*<exclude body1="world" body2="rs_env_drawer"\/>\s*<\/contact>/, ''));
    const touching = contactsOf(vm, vd, readNames(vm, vm.name_bodyadr, vm.nbody, 'body').indexOf('rs_env_drawer'));
    pullIn(vm, vd, 15, 0.3);
    const moved = slideOf(vm, vd);
    check(touching === 0 && Math.abs(moved - opened) < 0.005,
      `without the exclude the closed drawer touches nothing (${touching} contacts) and opens the same (${(moved * 100).toFixed(1)} cm)`);
    try { vd.free(); } catch (_) { /* gone */ }
  }
  {
    // Drawer floor top in its own frame: z = -0.30 + 0.006; the box centre 0.03 above it.
    const local = [0, 0.221, -0.294 + 0.031];
    const p0 = Array.from(d.xpos.slice(3 * drawerBody, 3 * drawerBody + 3));
    for (let i = 0; i < 3; i++) p0[i] = d.xpos[3 * drawerBody + i] - axisWorld[i] * d.qpos[jq];   // closed position
    const at = [0, 1, 2].map((i) => p0[i] + R0[3 * i] * local[0] + R0[3 * i + 1] * local[1] + R0[3 * i + 2] * local[2]);
    const box = `    <body name="rs_test_box" pos="${at.join(' ')}" childclass="rs_env">
      <freejoint/>
      <inertial pos="0 0 0" mass="0.3" diaginertia="0.00018 0.00018 0.00018"/>
      <geom type="box" size="0.03 0.03 0.03" mass="0.3"/>
    </body>
  </worldbody>`;
    const [vm, vd] = variant('with_box.xml', composed.replace(/  <\/worldbody>/, box));
    for (let i = 0; i < 250; i++) vd.step();                       // let the box settle on the drawer floor
    const bb = readNames(vm, vm.name_bodyadr, vm.nbody, 'body').indexOf('rs_test_box');
    const resting = contactsOf(vm, vd, bb);
    check(resting > 0, `control: the contact count sees the box resting on the drawer floor (${resting} contacts)`);
    const b0 = Array.from(vd.xpos.slice(3 * bb, 3 * bb + 3));
    const s0 = slideOf(vm, vd);
    pullIn(vm, vd, 15, 0.3);
    for (let i = 0; i < 500; i++) vd.step();
    const ds = slideOf(vm, vd) - s0;
    const db = [0, 1, 2].map((i) => vd.xpos[3 * bb + i] - b0[i]);
    const along = db[0] * axisWorld[0] + db[1] * axisWorld[1] + db[2] * axisWorld[2];
    check(ds > 0.1 && Math.abs(along - ds) < 0.02 && Math.abs(db[2]) < 0.005,
      `a box in the drawer rides out with it (drawer ${(ds * 100).toFixed(1)} cm, box ${(along * 100).toFixed(1)} cm, dropped ${(db[2] * 1000).toFixed(1)} mm)`);
    try { vd.free(); } catch (_) { /* gone */ }
  }
}

// Unsafe upload locations are refused before any file is touched.
for (const dir of ['custom_scenes/..', 'custom_scenes/a/b', '../custom_scenes/x', 'scenes/x']) {
  let refused = false;
  try { await applyEnvironment(demo, { envId: 'kitchen', robot: { kind: 'upload', dir, entry: 'scene.xml' }, readRoomXml: readRoomXmlFromDisk, cache }); }
  catch (_) { refused = true; }
  check(refused, `an upload dir of "${dir}" is refused`);
}
check(await applyEnvironment(demo, { envId: '__proto__', robot: upload, readRoomXml: readRoomXmlFromDisk, cache }).then(() => false, () => true),
  'an environment id of "__proto__" is refused');

// A robot's <compiler> is global. inertiafromgeom="false" (bitcraze_crazyflie_2) used
// to leave every prop massless and the compile failed; props now carry an explicit
// <inertial>, which must match what MuJoCo would have computed from the geom.
console.log('robot compiler settings reach the room');
{
  const FS = mujoco.FS;
  const dir = 'custom_scenes/no_geom_inertia';
  try { FS.mkdir(`/working/${dir}`); } catch (_) { /* exists */ }
  FS.writeFile(`/working/${dir}/scene.xml`, `<mujoco model="no geom inertia">
  <compiler inertiafromgeom="false" angle="radian"/>
  <worldbody>
    <body name="base" pos="0 0 0.05">
      <inertial pos="0 0 0" mass="2" diaginertia="0.01 0.01 0.01"/>
      <geom type="cylinder" size="0.06 0.05" rgba=".3 .3 .3 1"/>
      <body name="link" pos="0 0 0.05">
        <joint name="j1" type="hinge" axis="0 0 1" range="-3 3"/>
        <inertial pos="0.1 0 0" mass="0.5" diaginertia="0.002 0.002 0.002"/>
        <geom type="capsule" fromto="0 0 0 0.25 0 0" size="0.02"/>
      </body>
    </body>
  </worldbody>
  <actuator><position joint="j1" kp="20"/></actuator>
</mujoco>`);
  let res = null;
  try {
    res = await applyEnvironment(demo, { envId: 'kitchen', robot: { kind: 'upload', dir, entry: 'scene.xml', label: 'no-geom-inertia arm' }, readRoomXml: readRoomXmlFromDisk, cache });
  } catch (e) { bad(`a robot with inertiafromgeom="false" composes and compiles: ${e.message.split('\n')[0]}`); }
  if (res) {
    const m = demo.model;
    const names = readNames(m, m.name_bodyadr, m.nbody, 'body');
    const movers = [];
    for (let b = res.profile.robotBodyCount; b < m.nbody; b++) if (m.body_jntnum[b] > 0) movers.push(b);
    check(movers.length >= 3 && movers.every((b) => m.body_mass[b] > 0.01),
      `a robot with inertiafromgeom="false" composes; all ${movers.length} props and room objects have mass (${movers.map((b) => `${names[b]} ${m.body_mass[b]} kg`).slice(0, 3).join(', ')}, ...)`);
    const kettle = names.indexOf('rs_env_kettle');
    const r = 0.075, h = 0.08, mass = 0.9;
    const want = [mass * (3 * r * r + 4 * h * h) / 12, mass * r * r / 2];
    const got = Array.from(m.body_inertia.subarray(kettle * 3, kettle * 3 + 3)).sort((a, b) => a - b);
    check(kettle > 0 && Math.abs(m.body_mass[kettle] - mass) < 1e-12
      && Math.abs(got[0] - want[1]) / want[1] < 1e-5 && Math.abs(got[2] - want[0]) / want[0] < 1e-5,
      'the kettle\'s explicit inertia is the solid cylinder MuJoCo would compute from its geom');
    for (const p of res.props) {
      const b = names.indexOf(p.name);
      const I = primitiveInertia(p.type, p.size, p.mass);
      const got2 = Array.from(m.body_inertia.subarray(b * 3, b * 3 + 3)).sort((x, y) => x - y);
      const want2 = [...I].sort((x, y) => x - y);
      check(b > 0 && Math.abs(m.body_mass[b] - p.mass) < 1e-9 && got2.every((v, i) => Math.abs(v - want2[i]) <= 1e-5 * want2[i] + 1e-12),
        `prop ${p.name}: mass ${p.mass} kg and inertia as planned`);
    }
  }
  clearUploadEnvironment(FS, dir);
}
// aloha keeps its keyframe in a file of its own (keyframe_ctrl.xml). Stripping it
// left an empty <mujoco>, which MuJoCo will not include; the pack failed to compile
// with or without a room.
console.log('keyframe-only include files');
{
  const FS = mujoco.FS;
  const kfOnly = '<mujoco>\n  <keyframe>\n    <key name="home" qpos="0.3"/>\n  </keyframe>\n</mujoco>\n';
  const res = extractAndStripKeyframes(kfOnly);
  check(res.homePose?.name === 'home' && res.homePose.qpos[0] === 0.3, 'the pose is still captured from a keyframe-only file');
  check(/<custom\/>/.test(res.xml) && !/<key\b/.test(res.xml), 'a keyframe-only file keeps an empty <custom/> so it stays includable');
  const withMore = extractAndStripKeyframes('<mujoco>\n  <keyframe><key qpos="0"/></keyframe>\n  <size memory="1M"/>\n</mujoco>');
  check(!/<custom\/>/.test(withMore.xml), 'a file with other content gets no placeholder (control)');
  check(extractAndStripKeyframes('<mujoco><size/></mujoco>').xml === '<mujoco><size/></mujoco>', 'a file with no keyframe is untouched (control)');
  const dir = '/working/kf_include';
  try { FS.mkdir(dir); } catch (_) { /* exists */ }
  FS.writeFile(`${dir}/k.xml`, res.xml);
  FS.writeFile(`${dir}/m.xml`, '<mujoco><worldbody><body><joint type="slide"/><geom size=".1"/></body></worldbody><include file="k.xml"/></mujoco>');
  let compiled = null;
  try { compiled = compileModel(mujoco, `${dir}/m.xml`); } catch (e) { bad(`a model including the stripped file compiles: ${e.message.split('\n')[0]}`); }
  if (compiled) { check(compiled.nkey === 0, 'a model including the stripped file compiles, with no keyframe left'); try { compiled.delete?.(); } catch (_) { /* gone */ } }
  FS.writeFile(`${dir}/k.xml`, kfOnly.replace(/<keyframe>[\s\S]*<\/keyframe>/, ''));
  check(throws(() => compileModel(mujoco, `${dir}/m.xml`), /Empty include/), 'without the placeholder MuJoCo refuses the empty include (must happen)');
}

// A robot's main <default> applies to the whole model. pal_tiago's sets contype="0"
// type="mesh" mass="0"; the room's floor stopped colliding and every prop fell through
// it. The room's rs_env class must shield it, and the control must show the fall.
console.log('robot defaults do not reach the room');
{
  const FS = mujoco.FS;
  const dir = 'custom_scenes/greedy_defaults';
  try { FS.mkdir(`/working/${dir}`); } catch (_) { /* exists */ }
  FS.writeFile(`/working/${dir}/scene.xml`, `<mujoco model="greedy defaults">
  <default>
    <geom contype="0" conaffinity="0" condim="1" group="3" type="mesh" mass="0" rgba="1 0 0 1" solref="0.005 1" margin="0.0005"/>
    <joint damping="5" armature="1"/>
    <default class="collide"><geom contype="1" conaffinity="1" group="0" type="capsule"/></default>
  </default>
  <worldbody>
    <body name="base" pos="0 0 0.05">
      <geom class="collide" type="cylinder" size="0.06 0.05" mass="2"/>
      <body name="link" pos="0 0 0.05">
        <joint name="j1" type="hinge" axis="0 0 1" range="-3 3" damping="1"/>
        <geom class="collide" fromto="0 0 0 0.25 0 0" size="0.02" mass="0.5"/>
      </body>
    </body>
  </worldbody>
  <actuator><position joint="j1" kp="20"/></actuator>
</mujoco>`);
  let res = null;
  try {
    res = await applyEnvironment(demo, { envId: 'kitchen', robot: { kind: 'upload', dir, entry: 'scene.xml', label: 'greedy-defaults arm' }, readRoomXml: readRoomXmlFromDisk, cache });
  } catch (e) { bad(`a robot whose main default disables contacts composes: ${e.message.split('\n')[0]}`); }
  if (res) {
    const m = demo.model;
    const gn = readNames(m, m.name_geomadr, m.ngeom, 'geom');
    const roomGeoms = [];
    for (let g = 0; g < m.ngeom; g++) if (m.geom_bodyid[g] === 0 || m.geom_bodyid[g] >= res.profile.robotBodyCount) roomGeoms.push(g);
    const floor = roomGeoms.find((g) => m.geom_type[g] === 0);
    check(floor !== undefined && m.geom_contype[floor] === 1 && m.geom_conaffinity[floor] === 1 && m.geom_condim[floor] === 3 && m.geom_group[floor] === 0,
      'the room floor keeps contype/conaffinity 1, condim 3, group 0 under a robot default that clears them');
    const solid = roomGeoms.filter((g) => m.geom_contype[g] | m.geom_conaffinity[g]);
    check(solid.length > 10 && solid.every((g) => m.geom_type[g] !== 7 && m.geom_margin[g] === 0 && m.geom_solref[g * 2] === 0.02),
      `all ${solid.length} colliding room geoms keep their own type, zero margin and the built-in solref`);
    const tipRobot = m.geom_bodyid.findIndex((b) => b === 2);
    check(m.geom_condim[tipRobot] === 1 && m.geom_margin[tipRobot] === 0.0005, 'the robot\'s own geoms still get the robot\'s defaults (control)');
    const props = freeBodies(m, res.profile.robotBodyCount);
    const z0 = props.map((p) => demo.simulation.qpos[p.qadr + 2]);
    for (let i = 0, n = Math.round(1 / m.opt.timestep); i < n; i++) demo.simulation.step();
    const fell = props.map((p, k) => z0[k] - demo.simulation.qpos[p.qadr + 2]);
    check(props.length >= 3 && fell.every((dz) => Math.abs(dz) < 2e-3), `all ${props.length} props and room objects stay put for 1 s (worst ${(Math.max(...fell.map(Math.abs)) * 1000).toFixed(2)} mm)`);

    // Control: the same scene without the class. The props must fall (must happen).
    const entry = `/working/${res.entryXmlPath}`;
    const composed = new TextDecoder().decode(FS.readFile(entry));
    const unshielded = composed.replace(/ childclass="rs_env"/g, '').replace(/(<geom\b[^>]*?) class="rs_env"/g, '$1');
    FS.writeFile(`/working/${dir}/unshielded.xml`, unshielded);
    const um = compileModel(mujoco, `/working/${dir}/unshielded.xml`);
    const ud = new mujoco.State(um);
    const usim = new mujoco.Simulation(um, ud);
    const uprops = freeBodies(um, res.profile.robotBodyCount);
    const uz0 = uprops.map((p) => usim.qpos[p.qadr + 2]);
    for (let i = 0, n = Math.round(1 / um.opt.timestep); i < n; i++) usim.step();
    const ufell = uprops.map((p, k) => uz0[k] - usim.qpos[p.qadr + 2]);
    check(ufell.every((dz) => dz > 1), `control: without the rs_env class every prop falls through the floor (${Math.min(...ufell).toFixed(1)} m or more in 1 s)`);
    try { usim.free(); } catch (_) { /* gone */ }
    try { FS.unlink(`/working/${dir}/unshielded.xml`); } catch (_) { /* gone */ }
  }
  clearUploadEnvironment(FS, dir);
}

// A robot's own scene can hold physics its robot file does not (robotManifests
// sceneSettings). rby1 lost implicitfast/elliptic/impratio and blew up within 10 ms
// in every room; apollo and toddlerbot touch the ground only through pairs to "floor".
console.log('scene settings carried into the room');
{
  const settings = {
    compiler: { angle: 'radian' },
    option: [{ timestep: '0.002', integrator: 'implicitfast' }, { cone: 'elliptic', flag: { warmstart: 'disable' } }],
    contact: [
      { tag: 'pair', geom1: 'foot', geom2: 'floor', condim: '6', friction: '2 2 0.01 0.0001 0.0001' },
      { tag: 'pair', geom1: 'foot', geom2: 'hand' },
      { tag: 'pair', geom1: 'object', geom2: 'floor' },
      { tag: 'exclude', body1: 'world', body2: 'pelvis' },
    ],
    floorGeoms: ['floor'],
  };
  const { xml, dropped } = sceneSettingsXml(settings, { robotNames: new Set(['foot', 'hand', 'pelvis']) });
  check(/<compiler angle="radian"\/>/.test(xml) && /<option timestep="0.002" integrator="implicitfast"\/>/.test(xml)
    && /<option cone="elliptic">\s*<flag warmstart="disable"\/>\s*<\/option>/.test(xml), 'compiler and options (with flags) are carried as written');
  check(/<pair geom1="foot" geom2="rs_env_floor" condim="6" friction="2 2 0.01 0.0001 0.0001"\/>/.test(xml),
    'a pair to the scene\'s floor is pointed at the room\'s floor, its parameters kept');
  check(/<pair geom1="foot" geom2="hand"\/>/.test(xml) && /<exclude body1="world" body2="pelvis"\/>/.test(xml), 'robot-only pairs and excludes are kept as written');
  check(!/object/.test(xml) && dropped.length === 1 && /object/.test(dropped[0]), 'a pair naming a scene object the robot does not have is left out and reported');
  const probe = sceneSettingsXml(settings, { probe: true }).xml;
  check(/<compiler/.test(probe) && /<option/.test(probe) && !/<contact/.test(probe), 'the probe gets compiler and options, not floor pairs (it has no floor)');
  check(sceneSettingsXml(null).xml === '', 'no settings, nothing emitted (control)');
  check(throws(() => sceneSettingsXml({ option: [{ 'bad attr': '1' }] })), 'an attribute name that is not a name is refused');

  const rby1 = getRobotManifest('rainbow_robotics_rby1')?.sceneSettings;
  check(rby1 && rby1.option.some((o) => o.integrator === 'implicitfast' && o.impratio === '100' && o.cone === 'elliptic'),
    'the manifest carries rby1\'s scene options (implicitfast, elliptic, impratio 100)');
  const apollo = getRobotManifest('apptronik_apollo')?.sceneSettings;
  check(apollo && apollo.floorGeoms.includes('floor') && apollo.contact.some((c) => c.geom1 === 'collision_l_sole' && c.geom2 === 'floor'),
    'the manifest carries apollo\'s sole-floor pairs and names its floor');
  check(getRobotManifest('franka_panda').sceneSettings === undefined, 'a robot whose scene adds no physics has no sceneSettings (control)');
}
// An upload that meets the ground only through a pair to its own floor: the pair is
// lifted out with the floor and pointed at the room's, so the robot still stands.
{
  const FS = mujoco.FS;
  const dir = 'custom_scenes/pair_footed';
  try { FS.mkdir(`/working/${dir}`); } catch (_) { /* exists */ }
  FS.writeFile(`/working/${dir}/scene.xml`, `<mujoco model="pair footed">
  <worldbody>
    <geom name="ground" type="plane" size="2 2 0.1"/>
    <body name="torso" pos="0 0 0.3">
      <freejoint/>
      <geom name="trunk" type="box" size="0.1 0.1 0.1" mass="2" contype="0" conaffinity="0"/>
      <geom name="foot" type="box" size="0.12 0.12 0.02" pos="0 0 -0.12" mass="0.5" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <contact>
    <pair geom1="foot" geom2="ground"/>
  </contact>
</mujoco>`);
  let res = null;
  try {
    res = await applyEnvironment(demo, { envId: 'warehouse', robot: { kind: 'upload', dir, entry: 'scene.xml', label: 'pair-footed block' }, readRoomXml: readRoomXmlFromDisk, cache });
  } catch (e) { bad(`an upload with a floor contact pair composes: ${e.message.split('\n')[0]}`); }
  if (res) {
    const composed = new TextDecoder().decode(FS.readFile(`/working/${res.entryXmlPath}`));
    const copy = new TextDecoder().decode(FS.readFile(`/working/${dir}/${ENV_ROBOT_COPY}`));
    check(/<pair geom1="foot" geom2="rs_env_floor"\/>/.test(composed) && !/<pair\b/.test(copy.replace(/<!--[\s\S]*?-->/g, '')),
      'the upload\'s floor pair moves from the robot copy into the composed scene, pointed at the room floor');
    const z0 = demo.simulation.qpos[2];
    for (let i = 0, n = Math.round(1 / demo.model.opt.timestep); i < n; i++) demo.simulation.step();
    check(Math.abs(demo.simulation.qpos[2] - z0) < 2e-3, `the robot stands on the room floor through its pair (moved ${(Math.abs(demo.simulation.qpos[2] - z0) * 1000).toFixed(2)} mm in 1 s)`);
    const without = composed.replace(/<contact>[\s\S]*?<\/contact>/, '');
    FS.writeFile(`/working/${dir}/nopair.xml`, without);
    const um = compileModel(mujoco, `/working/${dir}/nopair.xml`);
    const usim = new mujoco.Simulation(um, new mujoco.State(um));
    if (res.homePose?.qpos?.length) usim.qpos.set(res.homePose.qpos);
    const uz0 = usim.qpos[2];
    for (let i = 0, n = Math.round(1 / um.opt.timestep); i < n; i++) usim.step();
    check(uz0 - usim.qpos[2] > 1, `control: without the pair it falls through the floor (${(uz0 - usim.qpos[2]).toFixed(1)} m in 1 s)`);
    try { usim.free(); } catch (_) { /* gone */ }
    try { FS.unlink(`/working/${dir}/nopair.xml`); } catch (_) { /* gone */ }
  }
  clearUploadEnvironment(FS, dir);
}

// The formulas against MuJoCo's own, for each primitive the props use.
{
  const FS = mujoco.FS;
  const dir = '/working/inertia_check';
  try { FS.mkdir(dir); } catch (_) { /* exists */ }
  const shapes = [['box', [0.07, 0.04, 0.11]], ['cylinder', [0.05, 0.09]], ['sphere', [0.08]]];
  FS.writeFile(`${dir}/m.xml`, `<mujoco><worldbody>${shapes.map(([t, sz], i) =>
    `<body name="b${i}"><freejoint/><geom type="${t}" size="${sz.join(' ')}" mass="0.7"/></body>`).join('')}</worldbody></mujoco>`);
  const m = compileModel(mujoco, `${dir}/m.xml`);
  shapes.forEach(([t, sz], i) => {
    const want = primitiveInertia(t, sz, 0.7).sort((a, b) => a - b);
    const got = Array.from(m.body_inertia.subarray((i + 1) * 3, (i + 1) * 3 + 3)).sort((a, b) => a - b);
    check(got.every((v, k) => Math.abs(v - want[k]) / want[k] < 1e-9), `primitiveInertia(${t}) matches MuJoCo's geom-derived inertia`);
  });
  try { m.delete?.(); } catch (_) { /* gone */ }
}

// The 2 GB heap ceiling (apptronik_apollo, fourier_n1) surfaces as an allocator
// message; the user gets one that says what happened and what still works.
console.log('heap ceiling message');
{
  const raw = new Error('MuJoCo rejected this model (Cannot enlarge memory, requested 2162364416 bytes, but the limit is 2147483648 bytes!)');
  const out = explainMemoryError(raw, { model: null }, { kind: 'pack', id: 'franka_panda' });
  check(out.code === 'ENV_OUT_OF_MEMORY' && out.cause === raw && /panda/i.test(out.message)
    && /previous scene is still loaded/.test(out.message) && !/2162364416/.test(out.message),
    'an allocation failure becomes a readable message naming the robot');
  const compile = new Error('MuJoCo rejected this model: unknown attribute');
  check(explainMemoryError(compile, { model: null }, { kind: 'pack', id: 'franka_panda' }) === compile, 'any other error passes through unchanged (control)');
  const abort = new Error('mj_stackAlloc: out of memory, stack overflow');
  check(explainMemoryError(abort, { model: null }, null) === abort, 'the keyframe stack abort is not mistaken for the heap ceiling');
}

// ── exact geometry bounds ────────────────────────────────────────────────────
console.log('geometry bounds');
{
  // A box rotated 45 deg about z: exact x extent is (sx + sy)/sqrt2, and the mesh-free
  // primitive path must not inflate it the way the rotated geom_aabb does.
  const c = Math.SQRT1_2;
  const xmat = [c, -c, 0, c, c, 0, 0, 0, 1];
  const model = { geom_type: [6], geom_size: [0.2, 0.1, 0.05], geom_aabb: [0, 0, 0, 0.2, 0.1, 0.05] };
  const b = geomBox(model, [0, 0, 0], xmat, 0);
  check(near(b[3], 0.3 * c, 1e-12) && near(b[5], 0.05, 1e-12), 'a rotated box has its exact world extent');
  const capsule = geomBox({ geom_type: [3], geom_size: [0.05, 0.2, 0] }, [0, 0, 1], [1, 0, 0, 0, 0, -1, 0, 1, 0], 0);
  check(near(capsule[1], -0.25, 1e-12) && near(capsule[2], 0.95, 1e-12), 'a capsule lying along y spans its length plus radius');
  const mesh = geomBox({ geom_type: [7], geom_size: [0, 0, 0], geom_dataid: [0], mesh_vertadr: [0], mesh_vertnum: [2], mesh_vert: [0.1, 0, -0.3, -0.1, 0.2, 0.1] },
    [1, 2, 3], [1, 0, 0, 0, 1, 0, 0, 0, 1], 0);
  check(near(mesh[2], 2.7, 1e-6) && near(mesh[4], 2.2, 1e-6), 'a mesh is bounded by its vertices');
  const loose = geomWorldBox([0, 0, 0, 0.2, 0.1, 0.05], [0, 0, 0], xmat, 0);
  check(loose[3] >= b[3] - 1e-12, 'the geom_aabb fallback is conservative (never tighter than exact)');
  check(throws(() => measureRobotProfile({ geom_aabb: undefined }, {}), /default physics build/)
    && (() => { try { measureRobotProfile({}, {}); } catch (e) { return e instanceof ProfileUnsupportedError && e.code === 'ENVIRONMENTS_UNSUPPORTED'; } return false; })(),
    'the legacy build (no geom_aabb, no mj_kinematics) gets a clear unsupported error');
}

console.log(`\n${passes} passed, ${failures} failure(s)`);
process.exit(failures ? 1 : 0);
