// examples/utils/sceneWriter.js
//
// Writes a generated scene into MEMFS and loads it. This is the single code path
// shared by the agent (ParentBridge → APPLY_SCENE) and the console helper
// window.robospaceLoadRobot(), so what you verify by hand is what the agent runs.

import { ensureRobotPack } from './robotPacks.js';
import { readModelNames, readNames, compileModel } from '../mujocoUtils.js';
import { geomBox } from './robotProfile.js';
import { floatingRoot } from './spawnState.js';
import { stagePathFor, stageSceneXml, stageFloorFor } from './stageScene.js';
import { assertSafeSceneName, safeRelativePath, resolveEntryXmlPath } from './safePath.js';
import { finishSceneLoad } from './spawnState.js';
export { stagePathFor, entryForStagePath } from './stageScene.js';

export function ensureDir(FS, dirPath) {
  if (!dirPath || dirPath === '/' || FS.analyzePath(dirPath).exists) return;
  ensureDir(FS, dirPath.substring(0, dirPath.lastIndexOf('/')));
  try { FS.mkdir(dirPath); } catch (e) {
    if (!FS.analyzePath(dirPath).exists) throw e;
  }
}

export function ensureParentDirs(FS, filePath) {
  const cut = filePath.lastIndexOf('/');
  if (cut > 0) ensureDir(FS, filePath.substring(0, cut));
}

export function rmrf(FS, dirPath) {
  if (!FS.analyzePath(dirPath).exists) return;
  for (const name of FS.readdir(dirPath).filter((n) => n !== '.' && n !== '..')) {
    const full = `${dirPath}/${name}`;
    if (FS.isDir(FS.stat(full).mode)) {
      rmrf(FS, full);
      try { FS.rmdir(full); } catch (_) { /* best effort */ }
    } else {
      try { FS.unlink(full); } catch (_) { /* best effort */ }
    }
  }
}

// ─── untrusted input ────────────────────────────────────────────────────────
// sceneName and file paths arrive from a model's tool call. They are used to build
// MEMFS paths that get rmrf'd and written, so they are the highest-consequence
// untrusted input here: a name that escapes its directory turns a scene write into a
// delete of whatever is above it.
//
// The guards themselves now live in utils/safePath.js, which has no imports, so
// ParentBridge can reach for them without dragging in robotPacks → robotManifests.
// Re-exported because existing callers and test/scene-writer-inputs.test.mjs import
// them from here.
export { assertSafeSceneName, safeRelativePath, resolveEntryXmlPath } from './safePath.js';

/** Everything the agent needs to write a controller script against the real model
 *  rather than against guessed actuator names. */
export function readModelStats(model) {
  const { actuatorNames, jointNames } = readModelNames(model);
  const cameraNames = (model.ncam && model.ncam > 0)
    ? readNames(model, model.name_camadr, model.ncam, 'camera')
    : [];
  const sensorNames = (model.nsensor && model.nsensor > 0)
    ? readNames(model, model.name_sensoradr, model.nsensor, 'sensor')
    : [];
  return {
    nq: model.nq,
    nv: model.nv,
    nu: model.nu,
    nbody: model.nbody,
    ngeom: model.ngeom,
    ncam: model.ncam || 0,
    nsensor: model.nsensor || 0,
    actuatorNames,
    jointNames,
    cameraNames,
    sensorNames,
  };
}

/**
 * @param {RoboSpaceDemo} demo
 * @param {object} spec
 * @param {string} spec.sceneName            Directory name under custom_scenes/.
 * @param {string} [spec.robotPack]          Registry id, e.g. "stretch_3".
 * @param {{path:string,content:string|Uint8Array}[]} [spec.files]
 *                                           Generated files, paths relative to the scene dir.
 * @param {string} [spec.entryXmlPath]       Defaults to "<sceneName>/scene.xml".
 * @param {Function} [spec.onProgress]       Forwarded to ensureRobotPack.
 * @param {object} [spec.packCache]          Byte cache for the pack; defaults to IndexedDB.
 * @param {object|number} [spec.settle]      Passed to settle() (spawnState.js). 0 skips it.
 *                                           Without robotPack the default is 0: the
 *                                           scene starts as written.
 * @param {boolean} [spec.snap]              false: do not snap a floating robot onto its
 *                                           support (rooms place the support themselves).
 * @param {Function} [spec.compose]          Called once the pack is on disk and before
 *   anything is compiled, as compose({ sceneDir, root, pack }) where pack is
 *   { id, entry, homePose, paths } or null. Returns { files, entryXmlPath } to add.
 *   The environment loader uses this to measure the robot from its real files and
 *   write the room around it, on the same code path as every other generated scene.
 * @returns {Promise<{ entryXmlPath: string, sceneDir: string, modelStats: object,
 *                    patched: object[], packPaths: string[] }>}
 *   packPaths are the robot's own files, relative to sceneDir. The caller needs them
 *   to keep the pack out of snapshots — a snapshot that inlines Stretch is 73 MB.
 */
export async function writeGeneratedScene(demo, spec) {
  const { sceneName, robotPack = null, files = [], onProgress = null } = spec;
  assertSafeSceneName(sceneName);

  const FS = demo.mujoco.FS;
  const sceneDir = `custom_scenes/${sceneName}`;
  const root = `/working/${sceneDir}`;

  // Start clean so a re-run cannot inherit a stale file from a previous attempt —
  // during a repair loop that would silently keep a scene compiling off an old
  // asset the model has already removed.
  rmrf(FS, root);
  ensureDir(FS, root);

  let patched = [];
  let homePose = null;
  let packPaths = [];
  let packEntry = null;
  if (robotPack) {
    ({ patched, homePose, paths: packPaths, entry: packEntry } =
      await ensureRobotPack(demo.mujoco, robotPack, sceneDir,
        spec.packCache ? { onProgress, cache: spec.packCache } : { onProgress }));
  }

  let allFiles = files;
  let requestedEntry = spec.entryXmlPath;
  if (typeof spec.compose === 'function') {
    const composed = await spec.compose({
      sceneDir,
      root,
      pack: robotPack ? { id: robotPack, entry: packEntry, homePose, paths: packPaths } : null,
    }) || {};
    if (Array.isArray(composed.files)) allFiles = [...files, ...composed.files];
    if (composed.entryXmlPath) requestedEntry = composed.entryXmlPath;
  }

  for (const file of allFiles) {
    const rel = safeRelativePath(file.path);
    const full = `${root}/${rel}`;
    ensureParentDirs(FS, full);
    FS.writeFile(full, typeof file.content === 'string'
      ? new TextEncoder().encode(file.content)
      : file.content);
  }

  // entryXmlPath decides what gets compiled and what params.scene points at, so it
  // has to be confined to this scene's directory too. Nothing passes it today, but
  // APPLY_SCENE will forward it straight from the agent's payload, and an
  // unvalidated "../../foo.xml" would aim the compile anywhere in MEMFS.
  const entryXmlPath = requestedEntry
    ? resolveEntryXmlPath(requestedEntry, sceneDir)
    : `${sceneDir}/scene.xml`;
  if (!FS.analyzePath(`/working/${entryXmlPath}`).exists) {
    throw new Error(`Entry file ${entryXmlPath} was not written.`);
  }

  demo.params.scene = entryXmlPath;
  // finish: false — this function finishes the load itself, below, because only it
  // knows the pack's home pose. Letting reloadScene finish too would settle twice.
  await demo.reloadScene(undefined, { finish: false, route: spec.route || 'generated' });   // throws MJCF_COMPILE_ERROR with the diagnostic

  // A library robot leads the scene: pose it, snap it if it floats, and settle the
  // scene as generated scenes always were. Without one, the scene is someone's own
  // and starts as written: its first free body may be a ball, not a robot to snap, and
  // a pendulum or a drop must not be run for three hidden seconds before anyone sees it.
  const robotLeads = !!robotPack;
  const spawn = finishSceneLoad(demo, {
    homePose,
    recordHomePose: true,
    settle: robotLeads ? spec.settle : (spec.settle !== undefined ? spec.settle : 0),
    snap: robotLeads ? spec.snap : false,
  });
  const settled = spawn ? spawn.settled : { steps: 0, seconds: 0, atRest: false, unstable: false };

  return {
    entryXmlPath,
    sceneDir,
    modelStats: readModelStats(demo.model),
    patched,
    homePose,
    settled,
    robotPack,
    packPaths,
  };
}

// applyHomePose and settle live in spawnState.js, which main.js imports statically
// and which must not pull in robotPacks. Re-exported for existing importers.
export { applyHomePose, settle } from './spawnState.js';

/** A minimal scene that just stands a registry robot on a checkered floor.
 *  Mirrors examples/scenes/universal_robots_ur5e/scene.xml: no <compiler> here,
 *  because the included robot supplies it. */
export function defaultRobotScene(robotEntryXml, modelName = 'robospace scene') {
  return `<mujoco model="${modelName}">
  <include file="${robotEntryXml}"/>

  <statistic center="0.3 0 0.4" extent="1.2"/>

  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.1 0.1 0.1" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <global azimuth="120" elevation="-20"/>
  </visual>

  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
      markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>

  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
`;
}

/**
 * Gives a floorless Menagerie entry a stage to stand on (see stageScene.js), and
 * returns the stage's path; or null when the model has a floor of its own. Compiles
 * the model alone once to measure it at home. Only ever called for small models (the
 * three that need it are under 2 MB), so the extra compile is cheap.
 *
 * @param {object} demo        needs mujoco
 * @param {string} xmlPath     Menagerie entry relative to /working, e.g. "franka_emika_panda/hand.xml"
 * @param {object|null} homePose
 */
export function writeStageScene(demo, xmlPath, homePose = null) {
  const mujoco = demo.mujoco;
  const stage = stagePathFor(xmlPath);
  if (!stage) return null;
  const model = compileModel(mujoco, `/working/${xmlPath}`);
  let sim = null;
  try {
    sim = new mujoco.Simulation(model, new mujoco.State(model));
    if (homePose?.qpos?.length) sim.qpos.set(homePose.qpos.slice(0, Math.min(homePose.qpos.length, model.nq)), 0);
    sim.forward();
    const ctx = {};
    const xpos = sim.geom_xpos;
    const xmat = sim.geom_xmat;
    const floorZ = stageFloorFor(model, (g) => geomBox(model, xpos, xmat, g, ctx)[2], { floating: !!floatingRoot(model) });
    if (floorZ === null) return null;
    const file = xmlPath.slice(xmlPath.lastIndexOf('/') + 1);
    mujoco.FS.writeFile(`/working/${stage}`, new TextEncoder().encode(stageSceneXml(file, floorZ)));
    return stage;
  } finally {
    try { sim?.free?.(); } catch (_) { /* gone */ }
    if (!sim) { try { model?.delete?.(); } catch (_) { /* gone */ } }
  }
}
