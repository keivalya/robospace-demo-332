// examples/utils/environmentComposer.js
//
// Writes the MJCF for "this robot, in this room". Pure string work, no MuJoCo and no
// DOM, so the browser, the Node gate and the native parity harness all compose the
// byte-identical file (the parity fixtures record its hash).
//
// The shape of the output is the whole design:
//
//   <mujoco model="...">
//     <include file="panda.xml"/>          robot FIRST: its qpos/ctrl take the leading
//                                          slots that applyHomePose writes
//     <asset> room materials, prop and pedestal materials </asset>
//     <worldbody>
//       <frame name="rs_env" childclass="rs_env" pos=".." quat="..">  the room, moved around the robot
//       <geom name="rs_env_pedestal" ../>  (warehouse arms) static, in robot frame
//       <geom name="rs_env_riser" ../>     visual only, under a base lifted by lower geometry
//       <body name="mug"> <freejoint/> ..  task props, in robot frame
//     </worldbody>
//   </mujoco>
//
// The robot is never moved. Wrapping its <include> in <body pos> does not compile
// (measured on both builds: "Schema violation: unrecognized element"), and patching
// its root body would make the spawn depend on a rewritten pack file. Moving the room
// instead keeps the robot file byte-for-byte upstream, keeps Reset returning the robot
// to its spawn, and makes the robot's base the origin a user's script works in.
//
// A <freejoint> body inside a <frame> is still a child of the world, so the room's
// loose objects stay free (verified natively on MuJoCo 3.6 and on the 3.14 WASM build).

import { ENVIRONMENTS_VERSION } from '../environments/environments.js';

const n = (v) => {
  const r = Math.round(v * 1e6) / 1e6;
  return Object.is(r, -0) ? '0' : String(r);
};
const vec = (a) => a.map(n).join(' ');
const yawQuat = (yaw) => [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)];
const escAttr = (s) => String(s).replace(/&/g, '&amp;').replace(/"/g, '&quot;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
/** The one floor plane every room has; robots' floor contact pairs are pointed at it. */
export const ENV_FLOOR = 'rs_env_floor';
// XML comments may not contain a double hyphen; names from uploads could.
const escComment = (s) => String(s).replace(/-{2,}/g, '-').replace(/[<>]/g, '');

/**
 * The parts of a room file the composer copies. Throws if the file breaks a rule that
 * would silently change the robot (see the header of environments/kitchen.xml).
 */
export function parseRoomXml(xml, label = 'room') {
  const body = xml.replace(/<!--[\s\S]*?-->/g, '');
  for (const [re, why] of [
    [/<compiler\b/, 'a <compiler> would override the robot\'s'],
    [/<option\b/, 'an <option> would override the robot\'s physics settings'],
    [/<default\b/, 'a <default> would merge into the robot\'s defaults'],
    [/<include\b/, 'a room cannot include files'],
    [/\b(euler|axisangle)\s*=/, 'angles are read in the robot\'s units; use quat'],
    [/\bfile\s*=/, 'a room cannot reference files; use procedural textures'],
  ]) {
    if (re.test(body)) throw new Error(`${label}: ${why}.`);
  }
  // A moving body needs its own <inertial>: the robot's compiler is global, and one
  // with inertiafromgeom="false" would leave a geom-mass-only body massless.
  for (const m of body.matchAll(/<body\b([^>]*)>([\s\S]*?)(?=<body\b|<\/body>)/g)) {
    if (/<(freejoint|joint)\b/.test(m[2]) && !/<inertial\b/.test(m[2])) {
      const nm = /\bname\s*=\s*"([^"]*)"/.exec(m[1]);
      throw new Error(`${label}: moving body ${nm ? nm[1] : '(unnamed)'} needs an explicit <inertial>; a robot whose compiler sets inertiafromgeom="false" would leave it massless.`);
    }
  }
  // A moving part (a drawer) slides, within limits, against damping. No hinges: a hinge's
  // range is read in the robot's compiler angle unit (degrees by default, radians for
  // Panda), which a room cannot know. limited="true" is spelt out because a robot whose
  // compiler sets autolimits="false" would otherwise ignore the range.
  for (const m of body.matchAll(/<joint\b([^>]*)\/?>/g)) {
    const a = attrsOf(m[1]);
    const who = a.name || '(unnamed)';
    if (a.type !== 'slide') throw new Error(`${label}: joint ${who} must be type="slide" (a hinge's range depends on the robot's angle unit).`);
    if (a.limited !== 'true') throw new Error(`${label}: joint ${who} needs limited="true".`);
    const range = String(a.range || '').trim().split(/\s+/).map(Number);
    if (range.length !== 2 || !range.every(Number.isFinite) || !(range[0] < range[1])) {
      throw new Error(`${label}: joint ${who} needs a range "lo hi" with lo < hi.`);
    }
    if (!(Number(a.damping) > 0)) throw new Error(`${label}: joint ${who} needs damping greater than 0.`);
  }
  // <contact> may only exclude contacts between room bodies, or a room body and the
  // world: a pair or an exclude naming the robot would depend on which robot it is.
  const contact = /<contact>([\s\S]*?)<\/contact>/.exec(body);
  const excludes = [];
  if (contact) {
    const rest = contact[1].replace(/<exclude\b([^>]*)\/>/g, (whole, attrs) => {
      const a = attrsOf(attrs);
      for (const b of [a.body1, a.body2]) {
        if (!(b === 'world' || /^rs_env_/.test(b || ''))) throw new Error(`${label}: <exclude> may only name rs_env_ bodies or world (found ${b || 'nothing'}).`);
      }
      excludes.push(`    <exclude body1="${escAttr(a.body1)}" body2="${escAttr(a.body2)}"/>`);
      return '';
    });
    if (rest.trim()) throw new Error(`${label}: <contact> may only hold <exclude> elements.`);
  }
  // Robots that touch the ground only through explicit contact pairs (apptronik_apollo,
  // toddlerbot) have those pairs remapped to this one name.
  const planes = [...body.matchAll(/<geom\b[^>]*\btype\s*=\s*"plane"[^>]*>/g)].map((m) => m[0]);
  if (planes.length !== 1 || !new RegExp(`\\bname\\s*=\\s*"${ENV_FLOOR}"`).test(planes[0])) {
    throw new Error(`${label}: a room needs exactly one plane, its floor, named ${ENV_FLOOR}.`);
  }
  const asset = /<asset>([\s\S]*?)<\/asset>/.exec(body);
  const world = /<worldbody>([\s\S]*?)<\/worldbody>/.exec(body);
  if (!world) throw new Error(`${label}: no <worldbody>.`);
  const names = [...body.matchAll(/\bname\s*=\s*"([^"]*)"/g)].map((m) => m[1]);
  const bad = names.filter((nm) => !nm.startsWith('rs_env_'));
  if (bad.length) throw new Error(`${label}: names must start with rs_env_ (found ${bad.slice(0, 3).join(', ')}).`);
  return { asset: asset ? asset[1] : '', worldbody: world[1], excludes };
}

/**
 * Makes a robot file safe to drop into a room: removes ground planes (the room has a
 * floor) and <keyframe> blocks (a keyframe sized for the robot's nq aborts
 * mj_makeData once the room adds a joint — see robotPacks.extractAndStripKeyframes,
 * which the caller uses to keep the pose). Returns null when nothing needed changing,
 * so the caller can include the original file untouched.
 */
export function cleanRobotXml(xml) {
  return cleanRobotXmlDetailed(xml).xml;
}

/**
 * cleanRobotXml, plus the floor contact pairs it lifted out. A robot that meets the
 * ground only through <pair geom1="foot" geom2="floor"> cannot keep the pair once its
 * floor is gone (MuJoCo refuses a pair naming a missing geom); the caller hands the
 * pairs to the composer, which points them at the room's floor.
 * Returns { xml: string|null, contact: [...], floorGeoms: [...] }.
 */
export function cleanRobotXmlDetailed(xml) {
  const floorGeoms = [...xml.replace(/<!--[\s\S]*?-->/g, '').matchAll(/<geom\b([^>]*)>/g)]
    .map((m) => m[1]).filter((a) => /\btype\s*=\s*"plane"/.test(a))
    .map((a) => /\bname\s*=\s*"([^"]*)"/.exec(a)?.[1]).filter(Boolean);
  const contact = [];
  let lifted = xml;
  if (floorGeoms.length) {
    lifted = xml.replace(/<pair\b([^>]*?)\/>/g, (whole, a) => {
      const attrs = attrsOf(a);
      if (!floorGeoms.includes(attrs.geom1) && !floorGeoms.includes(attrs.geom2)) return whole;
      contact.push({ tag: 'pair', ...attrs });
      return '<!-- robospace: floor contact pair moved to the environment -->';
    });
  }
  const res = cleanPlanes(lifted);
  return { xml: res ?? (lifted !== xml ? lifted : null), contact, floorGeoms };
}

const attrsOf = (tagBody) => Object.fromEntries([...tagBody.matchAll(/([A-Za-z_][\w-]*)\s*=\s*"([^"]*)"/g)].map((m) => [m[1], m[2]]));
const attrList = (o) => Object.entries(o).map(([k, v]) => {
  if (!/^[A-Za-z_][\w-]*$/.test(k)) throw new Error(`bad attribute name ${k}`);
  return `${k}="${escAttr(v)}"`;
}).join(' ');

/**
 * What the robot's own scene adds to its physics (robotManifests sceneSettings, or the
 * floor pairs lifted from an upload): <compiler>, <option> and contact pairs, with
 * pairs to the scene's floor pointed at the room's. A pair or exclude naming anything
 * the robot does not have (a scene's demo object) is dropped and reported. The probe
 * gets compiler and options only: it has no floor.
 */
export function sceneSettingsXml(settings, { robotNames = null, probe = false } = {}) {
  const dropped = [];
  if (!settings) return { xml: '', dropped };
  const parts = [];
  if (settings.compiler && Object.keys(settings.compiler).length) parts.push(`  <compiler ${attrList(settings.compiler)}/>`);
  for (const o of settings.option || []) {
    const { flag, ...rest } = o;
    parts.push(flag ? `  <option ${attrList(rest)}>\n    <flag ${attrList(flag)}/>\n  </option>` : `  <option ${attrList(rest)}/>`);
  }
  if (!probe && settings.contact?.length) {
    const floors = new Set(settings.floorGeoms || []);
    const lines = [];
    for (const { tag, ...a } of settings.contact) {
      if (tag !== 'pair' && tag !== 'exclude') continue;
      const refs = tag === 'pair' ? ['geom1', 'geom2'] : ['body1', 'body2'];
      const out = { ...a };
      let keep = true;
      for (const r of refs) {
        if (a[r] == null) continue;
        if (tag === 'pair' && floors.has(a[r])) out[r] = ENV_FLOOR;
        else if (robotNames && !robotNames.has(a[r]) && !(tag === 'exclude' && a[r] === 'world')) keep = false;
      }
      if (keep) lines.push(`    <${tag} ${attrList(out)}/>`);
      else dropped.push(`${tag} ${refs.map((r) => a[r]).join('/')}`);
    }
    if (lines.length) parts.push(`  <contact>\n${lines.join('\n')}\n  </contact>`);
  }
  return { xml: parts.join('\n'), dropped };
}

function cleanPlanes(xml) {
  let changed = false;
  let out = xml.replace(/<geom\b[^>]*\btype\s*=\s*"plane"[^>]*?\/>/g, () => {
    changed = true;
    return '<!-- robospace: ground plane removed; the environment supplies the floor -->';
  });
  out = out.replace(/<geom\b[^>]*\btype\s*=\s*"plane"[^>]*>[\s\S]*?<\/geom>/g, () => {
    changed = true;
    return '<!-- robospace: ground plane removed; the environment supplies the floor -->';
  });
  return changed ? out : null;
}

/**
 * Principal moments of a solid primitive of uniform density about its centre, as
 * MuJoCo computes them from a geom. Written out as an explicit <inertial> because the
 * robot's <compiler> applies to the whole model: bitcraze_crazyflie_2 sets
 * inertiafromgeom="false", which leaves a prop with only a geom mass massless, and
 * the compile fails ("mass and inertia of moving bodies must be larger than mjMINVAL").
 */
export function primitiveInertia(type, size, mass) {
  if (type === 'box') {
    const [a, b, c] = size;
    return [mass * (b * b + c * c) / 3, mass * (a * a + c * c) / 3, mass * (a * a + b * b) / 3];
  }
  if (type === 'cylinder') {
    const [r, h] = size;
    const side = mass * (3 * r * r + 4 * h * h) / 12;
    return [side, side, mass * r * r / 2];
  }
  if (type === 'sphere') {
    const i = 0.4 * mass * size[0] * size[0];
    return [i, i, i];
  }
  throw new Error(`no inertia formula for a ${type} prop`);
}

/**
 * The room's own default class. A robot's top-level <default> applies to the whole
 * model, room included: pal_tiago's main class sets geom contype="0", type="mesh" and
 * mass="0", agility_cassie's and apptronik_apollo's set contype="0" conaffinity="0"
 * condim="1". The floor and furniture of every room stopped colliding, and props and
 * robots fell through the floor (props at z = -177 m after 6 s). Everything the
 * composer writes sits under childclass="rs_env", which pins MuJoCo's built-in values
 * for every geom attribute a room relies on, so a room behaves as authored whatever
 * robot it holds. Free joints ignore default classes; the joint line is belt and
 * braces for any other joint.
 */
export const ENV_DEFAULT_CLASS = 'rs_env';
const ENV_DEFAULTS = `  <default>
    <default class="${ENV_DEFAULT_CLASS}">
      <geom type="sphere" contype="1" conaffinity="1" condim="3" group="0" priority="0" friction="1 0.005 0.0001" solmix="1" solref="0.02 1" solimp="0.9 0.95 0.001 0.5 2" margin="0" gap="0" rgba="0.5 0.5 0.5 1" density="1000" shellinertia="false" fluidshape="none"/>
      <joint damping="0" armature="0" frictionloss="0" stiffness="0"/>
      <site group="0" rgba="0.5 0.5 0.5 1"/>
    </default>
  </default>`;

function propXml(p) {
  const q = yawQuat(p.yaw || 0);
  const size = p.type === 'sphere' ? n(p.size[0]) : vec(p.size);
  const inertia = primitiveInertia(p.type, p.size, p.mass).map((v) => Number(v.toPrecision(6)));
  // Mass on the geom as well as the <inertial>, so the prop is the same under every
  // inertiafromgeom setting: false and auto read the <inertial>, true reads the geom.
  return `    <body name="${escAttr(p.name)}" pos="${vec(p.pos)}" quat="${vec(q)}" childclass="${ENV_DEFAULT_CLASS}">
      <freejoint name="${escAttr(p.name)}"/>
      <inertial pos="0 0 0" mass="${n(p.mass)}" diaginertia="${inertia.join(' ')}"/>
      <geom name="${escAttr(p.name)}" type="${p.type}" size="${size}" mass="${n(p.mass)}" material="rs_env_prop_${escAttr(p.name)}" condim="4"/>
    </body>`;
}

/**
 * @param {object} spec
 * @param {string} spec.robotFile        Robot XML, relative to the scene file.
 * @param {string} spec.robotLabel
 * @param {object} spec.env              Entry from ENVIRONMENTS.
 * @param {string} spec.roomXml          Contents of the room file.
 * @param {object} spec.chosen           From choosePlacement().chosen.
 * @param {object[]} spec.props          From planProps().props (robot frame).
 */
export function composeEnvironmentXml({ robotFile, robotLabel, env, roomXml, chosen, props = [], sceneSettings = null, robotNames = null }) {
  const room = parseRoomXml(roomXml, env.file);
  const pose = chosen.pose;
  // Room → robot frame: r_robot = R(-yaw)(r_room - origin). A <frame> maps its children
  // c to pos + quat·c, so quat = R(-yaw) and pos = -R(-yaw)·origin.
  const c = Math.cos(-pose.yaw), s = Math.sin(-pose.yaw);
  const framePos = [-(c * pose.x - s * pose.y), -(s * pose.x + c * pose.y), -pose.z];
  const frameQuat = yawQuat(-pose.yaw);

  const propMaterials = props.map((p) => `    <material name="rs_env_prop_${escAttr(p.name)}" rgba="${vec(p.rgba)}"/>`);
  const pedestal = (chosen.pedestal
    ? `    <geom name="rs_env_pedestal" class="${ENV_DEFAULT_CLASS}" type="${chosen.pedestal.type || 'box'}" pos="${vec(chosen.pedestal.pos)}" size="${vec(chosen.pedestal.size)}" material="rs_env_pedestal"/>\n`
    : '')
    // Visual only (see placement.standFor): a plinth or a clamp under a base that sits
    // above its support.
    + (chosen.stand?.geoms || []).map((g, i) => `    <geom name="rs_env_stand${i ? `_${i}` : ''}" class="${ENV_DEFAULT_CLASS}" type="${g.type}" pos="${vec(g.pos)}" size="${vec(g.size)}"${g.quat ? ` quat="${vec(g.quat)}"` : ''} contype="0" conaffinity="0" material="rs_env_pedestal"/>\n`).join('')
    // Visual only (see placement.riserFor): fills the gap under a lifted base.
    + (chosen.riser
      ? `    <geom name="rs_env_riser" class="${ENV_DEFAULT_CLASS}" type="${chosen.riser.type}" pos="${vec(chosen.riser.pos)}" size="${vec(chosen.riser.size)}" contype="0" conaffinity="0" material="rs_env_pedestal"/>\n`
      : '');

  const header = [
    `RoboSpace environment: ${env.id} v${env.version} (library v${ENVIRONMENTS_VERSION}) with ${robotLabel}.`,
    `Placed at the ${chosen.slotLabel} (${chosen.kind}). The robot keeps its own frame;`,
    'the room is moved around it by the rs_env frame, so (0, 0, 0) is the robot base.',
    'Generated by environmentComposer.js; edits here are lost when the environment is reapplied.',
  ].map(escComment).join('\n  ');

  const fromScene = sceneSettingsXml(sceneSettings, { robotNames });
  return `<mujoco model="${escAttr(`RoboSpace ${env.label.toLowerCase()} with ${robotLabel}`)}">
  <include file="${escAttr(robotFile)}"/>
  <!--
  ${header}
  -->
${fromScene.xml ? `  <!-- The robot's own scene settings (physics, not stage). -->\n${fromScene.xml}\n` : ''}${ENV_DEFAULTS}
  <asset>${room.asset}
${chosen.pedestal || chosen.riser || chosen.stand ? '    <material name="rs_env_pedestal" rgba="0.30 0.32 0.35 1"/>\n' : ''}${propMaterials.join('\n')}
  </asset>
  <worldbody>
    <frame name="rs_env" childclass="${ENV_DEFAULT_CLASS}" pos="${vec(framePos)}" quat="${vec(frameQuat)}">${room.worldbody}    </frame>
${pedestal}${props.map(propXml).join('\n')}
  </worldbody>
${room.excludes.length ? `  <contact>\n${room.excludes.join('\n')}\n  </contact>\n` : ''}</mujoco>
`;
}

/** A model containing only the robot, for profiling before a room is chosen. Its
 *  scene's compiler settings go with it: an angle unit changes the robot's geometry. */
export function robotProbeXml(robotFile, sceneSettings = null) {
  const extra = sceneSettingsXml(sceneSettings, { probe: true }).xml;
  return `<mujoco model="robospace robot probe">\n  <include file="${escAttr(robotFile)}"/>\n${extra ? `${extra}\n` : ''}</mujoco>\n`;
}
