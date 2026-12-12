// examples/utils/stageScene.js
//
// A floor and lights for the few Robot-picker entries that have neither.
//
// Three Menagerie entries are a bare model with no scene at all: franka_emika_panda/
// hand.xml, ufactory_xarm7/hand.xml and realsense_d435i/d435i.xml (measured natively:
// no plane geom, no light). Loaded as they are, they hang in an empty void, lit only by
// the renderer's fallback light — one of the "robot floating in the air" reports.
//
// The fix follows the environments rule: the robot never moves, the world is put
// around it. A stage file beside the model includes it and adds a floor just under its
// lowest point at home, plus Menagerie's usual lights and sky. It lives in the same
// directory as the model so the model's mesh paths resolve exactly as before.
//
//   franka_emika_panda/hand.xml  ->  franka_emika_panda/robospace_stage__hand.xml
//
// The Robot picker keeps showing the Menagerie path; params.scene is the stage. These
// helpers map between the two, and must stay import-free: main.js and environmentUI
// import them statically.

export const STAGE_PREFIX = 'robospace_stage__';
/** Gap between a fixed model's lowest point and the floor drawn under it (m). */
export const STAGE_CLEARANCE = 0.01;

/** The stage path for a Menagerie entry: same directory, prefixed file name. */
export function stagePathFor(xmlPath) {
  const s = String(xmlPath || '');
  const cut = s.lastIndexOf('/');
  if (cut <= 0) return null;
  return `${s.slice(0, cut)}/${STAGE_PREFIX}${s.slice(cut + 1)}`;
}

/** The Menagerie entry a stage path stands for, or null if it is not a stage. */
export function entryForStagePath(scene) {
  const m = /^([a-z0-9_]+)\/robospace_stage__([A-Za-z0-9_.-]+\.xml)$/.exec(String(scene || ''));
  return m ? `${m[1]}/${m[2]}` : null;
}

const escAttr = (s) => String(s).replace(/&/g, '&amp;').replace(/"/g, '&quot;').replace(/</g, '&lt;');

/**
 * The stage XML. `<include>` comes first, as in every generated scene, so the model's
 * qpos and ctrl keep the leading slots the home pose is written to.
 * @param {string} file     the model's file name, relative to the stage
 * @param {number} floorZ   height of the floor plane, in the model's frame
 */
export function stageSceneXml(file, floorZ) {
  const z = Number.isFinite(floorZ) ? floorZ : 0;
  return `<mujoco model="${escAttr(file.replace(/\.xml$/, ''))} on a stage">
  <include file="${escAttr(file)}"/>

  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="robospace_stage_floor" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="robospace_stage_floor" texture="robospace_stage_floor" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <light name="robospace_stage_key" pos="0 0 ${(z + 1.5).toFixed(4)}" dir="0 0 -1" directional="true"/>
    <geom name="robospace_stage_floor" pos="0 0 ${z.toFixed(5)}" size="0 0 0.05" type="plane" material="robospace_stage_floor"/>
  </worldbody>
</mujoco>
`;
}

const GEOM_PLANE = 0;

/**
 * Where the floor goes for a compiled model, or null when the model does not need a
 * stage (it has a floor of its own). `lowestOf(g)` is the exact lowest point of geom g
 * (robotProfile.geomBox(...)[2]); passed in so this module stays import-free.
 */
export function stageFloorFor(model, lowestOf, { floating = false } = {}) {
  const type = model.geom_type;
  const body = model.geom_bodyid;
  const group = model.geom_group;
  let lowest = Infinity;
  for (let g = 0; g < model.ngeom; g++) {
    if (type[g] === GEOM_PLANE) return null;           // it has a floor already
    if (body[g] === 0 || group[g] >= 3) continue;       // drawn robot geometry only
    const z = lowestOf(g);
    if (Number.isFinite(z) && z < lowest) lowest = z;
  }
  if (!Number.isFinite(lowest)) return null;
  // A floating model stands on the floor; a fixed one (a gripper, a camera) is shown
  // just above it, since it is mounted rather than resting.
  return floating ? lowest : lowest - STAGE_CLEARANCE;
}
