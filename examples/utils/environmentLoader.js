// examples/utils/environmentLoader.js
//
// Puts a robot in a room: the one code path behind the Environment dropdown, Python's
// load_environment(), the bridge, and the Node environment gate. The gate running this
// exact function is the point — a test that composed scenes its own way would pass
// while the product placed robots into walls.
//
//   1. get the robot's files into a scene directory
//        pack:   writeGeneratedScene into custom_scenes/environment or environment_b,
//                whichever the live scene is not in (pack files stay a reference in
//                snapshots, exactly like an agent-applied scene)
//        upload: in place, inside the upload's own custom_scenes/<name>
//   2. profile the robot from those files (robotProfile.js), cached by pack commit or
//      by a hash of the uploaded XML
//   3. profile the room by compiling it alone (static boxes, in room coordinates)
//   4. choose a slot (placement.js), plan task props and the camera
//   5. compose the scene (environmentComposer.js), load it, apply the home pose
//   6. ask MuJoCo whether anything starts interpenetrated (spawnCheck.js); if the robot
//      does, try the next clear candidate, at most twice more
//   7. settle
//
// Everything a later session needs is written beside the scene as robospace_env.json,
// so a saved project restores the room, the dropdowns and environment_info() from its
// own files, with no new snapshot field.
//
// A failed apply leaves the previous scene simulating, so it must leave that scene's
// files and params.scene alone too: saves, READ_SCENE and both dropdowns read them.
// writeGeneratedScene wipes its directory before fetching, which is why a pack never
// composes into the directory the live scene came from, and an upload's own composed
// files are put back if the new scene does not load.

import { getEnvironment, ENVIRONMENTS_VERSION, surfacesOf } from '../environments/environments.js';
import {
  getRobotManifest, packCommit, extractAndStripKeyframes, createIdbCache,
} from './robotPacks.js';
import { writeGeneratedScene, applyHomePose, readModelStats, rmrf, ensureDir } from './sceneWriter.js';
import { finishSceneLoad } from './spawnState.js';
import { compileModel, readNames } from '../mujocoUtils.js';
import { measureRobotProfile, geomWorldBox, PROFILE_VERSION, ProfileUnsupportedError } from './robotProfile.js';
import { ROBOT_PROFILES } from './robotProfiles.js';
import { choosePlacement, planProps, planCamera, toRobot, supportHeight } from './placement.js';
import { composeEnvironmentXml, cleanRobotXmlDetailed, robotProbeXml, parseRoomXml, sceneSettingsXml } from './environmentComposer.js';
import { findPenetrations, describePenetrations } from './spawnCheck.js';
import { assertSafeSceneName } from './safePath.js';
import { heapBytes } from './wasmHeap.js';

export const ENV_SCENE_NAME = 'environment';
// Two, so the scene being replaced is never the directory writeGeneratedScene wipes.
export const ENV_SCENE_NAMES = Object.freeze([ENV_SCENE_NAME, `${ENV_SCENE_NAME}_b`]);
export const ENV_ENTRY = 'robospace_environment.xml';
export const ENV_META = 'robospace_env.json';
export const ENV_ROBOT_COPY = 'robospace_robot.xml';
const PROBE = 'robospace_probe.xml';
const MAX_RETRIES = 2;

const memoProfiles = new Map();
const memoRooms = new Map();

const enc = (s) => new TextEncoder().encode(s);
const dec = (b) => new TextDecoder('utf-8').decode(b);

/**
 * The cache key of a pinned pack's profile, the same in the browser, the generator
 * (tools/gen-robot-profiles.mjs) and the test. It holds everything a profile depends
 * on: the pinned files (the commit), the manifest's own entry and scene settings, which
 * carry a home pose and can change without a new commit, and PROFILE_VERSION. A change
 * to any of them misses the shipped table and measures at runtime instead.
 */
export function packProfileKey(id) {
  const m = getRobotManifest(id) || {};
  const digest = fnv1a(JSON.stringify({
    entry: m.entry ?? null,
    entryIsScene: !!m.entryIsScene,
    sceneSettings: m.sceneSettings ?? null,
  }));
  return `pack/${id}@${packCommit(id)}/${digest}`;
}

// The digest of the code that measures a profile is tools/profile-digest.mjs: it reads
// whole source files, which only Node can.

/**
 * The profile cache key of an uploaded robot. Everything the measurement reads: the
 * cleaned XML, the home pose taken from its keyframe (the XML no longer carries it),
 * and the floor contact pairs moved out of it. With the XML alone, an upload edited
 * only in its keyframe reused a profile measured at the old pose, across sessions.
 */
export function uploadProfileKey(cleanedXml, homePose, contact) {
  return `upload/${fnv1a(JSON.stringify({ xml: cleanedXml, homePose: homePose ?? null, contact: contact ?? [] }))}`;
}

/** FNV-1a over a string: a cache key for an uploaded robot's XML, not a security hash. */
function fnv1a(text) {
  let h = 0x811c9dc5;
  for (let i = 0; i < text.length; i++) {
    h ^= text.charCodeAt(i);
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h.toString(16).padStart(8, '0');
}

function newSimulation(mujoco, model) {
  return new mujoco.Simulation(model, new mujoco.State(model));
}

function applyPose(model, sim, homePose) {
  if (!homePose) return;
  if (homePose.qpos?.length) sim.qpos.set(homePose.qpos.slice(0, Math.min(homePose.qpos.length, model.nq)), 0);
  if (homePose.ctrl?.length) sim.ctrl.set(homePose.ctrl.slice(0, Math.min(homePose.ctrl.length, model.nu)), 0);
}

/** Robot names that task props must not reuse. */
/**
 * Geoms that touch the world only through the scene's <pair>s. apptronik_apollo's
 * geoms are all contype="0": its soles meet the floor through pairs declared in its
 * scene wrapper, which the probe leaves out (the floor they name is not there). Without
 * this the profile fell back to the drawn soles, 4.5 mm below the colliding ones, and
 * the robot spawned that far above every room floor.
 */
export function pairGeomIds(model, sceneSettings) {
  const wanted = new Set();
  for (const c of sceneSettings?.contact || []) {
    if (c.tag !== 'pair') continue;
    if (c.geom1) wanted.add(c.geom1);
    if (c.geom2) wanted.add(c.geom2);
  }
  const ids = new Set();
  if (!wanted.size) return ids;
  readNames(model, model.name_geomadr, model.ngeom, 'geom').forEach((n, g) => { if (wanted.has(n)) ids.add(g); });
  return ids;
}

function robotNames(model) {
  return new Set([
    ...readNames(model, model.name_bodyadr, model.nbody, 'body'),
    ...readNames(model, model.name_geomadr, model.ngeom, 'geom'),
    ...readNames(model, model.name_jntadr, model.njnt, 'joint'),
    ...readNames(model, model.name_siteadr, model.nsite, 'site'),
  ].filter(Boolean));
}

/**
 * Compiles the robot alone and measures it. `cacheKey` must change whenever the robot
 * files could (pack commit, upload content); the profile version is part of the key.
 */
/** Where a profile is stored, in memory, in the shipped table and in IndexedDB. */
export function profileStoreKey(cacheKey) {
  return `robospace-profile/v${PROFILE_VERSION}/${cacheKey}`;
}

export async function profileRobot(demo, { root, robotFile, homePose, cacheKey, cache, sceneSettings = null, shipped = true }) {
  const key = cacheKey ? profileStoreKey(cacheKey) : null;
  if (key && shipped && memoProfiles.has(key)) return memoProfiles.get(key);
  // Shipped with the app for every pinned pack (tools/gen-robot-profiles.mjs): no
  // compile at all. Compiling the robot alone is what pushed the heaviest robots past
  // the 2 GB heap when a room was placed around them.
  if (key && shipped && Object.prototype.hasOwnProperty.call(ROBOT_PROFILES, key)) {
    const shipped = ROBOT_PROFILES[key];
    if (shipped && shipped.version === PROFILE_VERSION) {
      const p = JSON.parse(JSON.stringify(shipped));    // the table stays untouched
      memoProfiles.set(key, p);
      return p;
    }
  }
  if (key && shipped && cache) {
    try {
      const bytes = await cache.get(key);
      if (bytes) {
        const p = JSON.parse(dec(bytes));
        if (p && p.version === PROFILE_VERSION) { memoProfiles.set(key, p); return p; }
      }
    } catch (_) { /* a bad cache entry just means measuring again */ }
  }

  const FS = demo.mujoco.FS;
  const probePath = `${root}/${PROBE}`;
  FS.writeFile(probePath, enc(robotProbeXml(robotFile, sceneSettings)));
  let model = null;
  let sim = null;
  try {
    model = compileModel(demo.mujoco, probePath);
    sim = newSimulation(demo.mujoco, model);
    applyPose(model, sim, homePose);
    sim.forward();
    const profile = measureRobotProfile(model, sim, { contactGeoms: pairGeomIds(model, sceneSettings) });
    profile.robotBodyCount = model.nbody;
    profile.names = [...robotNames(model)];
    if (key) {
      memoProfiles.set(key, profile);
      if (cache) { try { await cache.set(key, enc(JSON.stringify(profile))); } catch (_) { /* optional */ } }
    }
    return profile;
  } finally {
    try { sim?.free?.(); } catch (_) { /* gone */ }
    if (!sim) { try { model?.delete?.(); } catch (_) { /* gone */ } }
    try { FS.unlink(probePath); } catch (_) { /* gone */ }
  }
}

/** Compiles a room alone and returns its collision boxes in room coordinates. */
export function profileRoom(demo, env, roomXml) {
  const key = `${env.id}@${env.version}:${fnv1a(roomXml)}`;
  if (memoRooms.has(key)) return memoRooms.get(key);
  parseRoomXml(roomXml, env.file);              // reject rule-breaking rooms before compiling
  const FS = demo.mujoco.FS;
  ensureDir(FS, '/working/robospace_rooms');
  const path = `/working/robospace_rooms/${env.id}.xml`;
  FS.writeFile(path, enc(roomXml));
  let model = null;
  let sim = null;
  try {
    model = compileModel(demo.mujoco, path);
    sim = newSimulation(demo.mujoco, model);
    sim.forward();
    if (!model.geom_aabb) throw new ProfileUnsupportedError('Environments need the default physics build.');
    const names = readNames(model, model.name_geomadr, model.ngeom, 'geom');
    const bodyNames = readNames(model, model.name_bodyadr, model.nbody, 'body');
    const boxes = [];
    for (let g = 0; g < model.ngeom; g++) {
      if (model.geom_type[g] === 0) continue;                                  // the floor
      if (!(model.geom_contype[g] | model.geom_conaffinity[g])) continue;     // visual only
      const b = model.geom_bodyid[g];
      boxes.push({
        name: names[g] || bodyNames[b] || `geom ${g}`,
        box: geomWorldBox(model.geom_aabb, sim.geom_xpos, sim.geom_xmat, g),
        free: b > 0 && model.body_jntnum[b] > 0,
      });
    }
    const result = { boxes, nbody: model.nbody, ngeom: model.ngeom, nq: model.nq };
    memoRooms.set(key, result);
    return result;
  } finally {
    try { sim?.free?.(); } catch (_) { /* gone */ }
    if (!sim) { try { model?.delete?.(); } catch (_) { /* gone */ } }
  }
}

/** Everything about the placement, in the robot's frame, for Python and for restores. */
function buildMeta({ env, robot, robotLabel, robotFile, profile, chosen, props, surface, camera, warnings, notes }) {
  const pose = chosen.pose;
  const surfaceInfo = surface ? {
    id: surface.id,
    label: surface.label,
    height: Math.round((surface.top - pose.z) * 1e6) / 1e6,
    corners: [
      [surface.rect[0], surface.rect[1]], [surface.rect[2], surface.rect[1]],
      [surface.rect[2], surface.rect[3]], [surface.rect[0], surface.rect[3]],
    ].map((c) => toRobot(pose, [c[0], c[1], surface.top]).map((v) => Math.round(v * 1e6) / 1e6)),
  } : null;
  return {
    schema: 1,
    envId: env.id,
    envVersion: env.version,
    libraryVersion: ENVIRONMENTS_VERSION,
    envLabel: env.label,
    robot,
    robotLabel,
    robotFile,
    slot: { kind: chosen.kind, id: chosen.slotId, label: chosen.slotLabel, mount: chosen.mount },
    roomPose: { x: pose.x, y: pose.y, z: pose.z, yaw: pose.yaw },
    floorHeight: Math.round(-pose.z * 1e6) / 1e6,
    surface: surfaceInfo,
    props: props.map((p) => ({ name: p.name, type: p.type, size: p.size, mass: p.mass, pos: p.pos })),
    camera,
    profile: {
      baseType: profile.baseType,
      reach: profile.reach,
      baseRadius: profile.baseRadius,
      height: profile.height,
      manipDir: profile.manipDir,
      manipSource: profile.manipSource,
      supportHeight: supportHeight(profile),
    },
    warnings,
    notes,
  };
}

function planFor(profile, env, room, chosen) {
  const { props, notes, surface } = planProps(profile, env, chosen, room.boxes, new Set(profile.names || []));
  const camera = planCamera(profile, chosen, props, surface);
  return { props, notes, surface, camera };
}

function writeScene(FS, root, { env, roomXml, robotFile, robotLabel, robot, profile, chosen, plan, warnings, sceneSettings }) {
  const xml = composeEnvironmentXml({
    robotFile, robotLabel, env, roomXml, chosen, props: plan.props, sceneSettings, robotNames: new Set(profile.names || []),
  });
  const meta = buildMeta({
    env, robot, robotLabel, robotFile, profile, chosen,
    props: plan.props, surface: plan.surface, camera: plan.camera, warnings, notes: plan.notes,
  });
  FS.writeFile(`${root}/${ENV_ENTRY}`, enc(xml));
  FS.writeFile(`${root}/${ENV_META}`, enc(`${JSON.stringify(meta, null, 2)}\n`));
  return { xml, meta };
}

/**
 * After the scene is loaded and posed: if MuJoCo says the robot starts inside the room,
 * walk the remaining box-clear candidates. Each retry is a full reload (~55 MB of heap
 * on the legacy build, flat on the default one), hence the small cap.
 */
async function verifyAndRetry(demo, ctx) {
  const tried = new Set([ctx.chosen]);
  let report = findPenetrations(demo.model, demo.simulation, ctx.profile.robotBodyCount);
  let retries = 0;
  while (report.available && report.robot.length && retries < MAX_RETRIES) {
    // Candidates arrive ranked (placement.rankCandidates): box-clear ones first.
    const next = ctx.candidates.find((c) => !tried.has(c) && c.offSurface < 0.02);
    if (!next) break;
    tried.add(next);
    retries += 1;
    ctx.log(`spawn check: ${describePenetrations(report.robot)}; trying the ${next.slotLabel}`);
    ctx.chosen = next;
    ctx.plan = planFor(ctx.profile, ctx.env, ctx.room, next);
    writeScene(demo.mujoco.FS, ctx.root, ctx);
    await demo.reloadScene(undefined, { finish: false, route: 'environment_retry' });   // finished once, at the end
    applyHomePose(demo, ctx.homePose);
    report = findPenetrations(demo.model, demo.simulation, ctx.profile.robotBodyCount);
  }
  if (report.robot.length) {
    ctx.warnings.push(`The robot starts touching the room: ${describePenetrations(report.robot)}.`);
    writeScene(demo.mujoco.FS, ctx.root, ctx);          // record the warning with the scene
  }
  return { report, retries };
}

/**
 * @param {object} demo   Needs mujoco, params, reloadScene(), model, simulation.
 * @param {object} opts
 * @param {string} opts.envId
 * @param {{kind:'pack', id:string}|{kind:'upload', dir:string, entry:string}} opts.robot
 * @param {(env:object) => Promise<string>} opts.readRoomXml
 * @param {object} [opts.cache]        Byte cache for packs and profiles (IndexedDB by default).
 * @param {Function} [opts.onProgress]
 * @param {Function} [opts.log]
 * @param {object|number} [opts.settle]
 */
export async function applyEnvironment(demo, opts) {
  const previousScene = demo.params?.scene ?? null;
  const previousModel = demo.model;
  try {
    return await applyEnvironmentUnchecked(demo, opts);
  } catch (e) {
    // writeGeneratedScene points params.scene at the new entry before compiling it.
    // If that scene never loaded, the old one is still what runs and what must be saved.
    if (demo.model === previousModel && demo.params) demo.params.scene = previousScene;
    // The room did load but a later step threw (a retry's reload ran out of memory):
    // that scene is what runs now, and it was loaded with finish: false, so nothing
    // recorded a spawn for Reset to return to. Record it as it stands, posed.
    if (demo.model && demo.model !== previousModel && !demo.spawnState) {
      try { finishSceneLoad(demo, { settle: 0, snap: false }); } catch (_) { /* Reset falls back to MuJoCo's */ }
    }
    throw explainMemoryError(e, demo, opts?.robot);
  }
}

/** The pack scene directory to compose into: one the live scene was not loaded from. */
export function packSceneNameFor(liveScene) {
  const live = /^custom_scenes\/([^/]+)\//.exec(String(liveScene || ''))?.[1];
  return ENV_SCENE_NAMES.find((n) => n !== live);
}

function snapshotFiles(FS, paths) {
  return paths.map((p) => {
    try { return [p, FS.readFile(p)]; } catch (_) { return [p, null]; }
  });
}

function restoreFiles(FS, saved) {
  for (const [p, bytes] of saved) {
    try {
      if (bytes) FS.writeFile(p, bytes);
      else if (FS.analyzePath(p).exists) FS.unlink(p);
    } catch (_) { /* best effort: the scene that failed is already reported */ }
  }
}

/**
 * The WASM heap is capped at 2 GB and never shrinks. Measured in Node with a fresh
 * module: apptronik_apollo's bare scene (1.4M mesh faces) takes it to 1.56 GB, so a
 * second compile (the profile probe, or the composed scene while the old model is
 * still alive) cannot fit; fourier_n1 likewise; toddlerbot fits once. The failure is
 * an allocation error, not an abort: the previous scene keeps running. Only the raw
 * message ("Cannot enlarge memory, requested 2162364416 bytes...") was unreadable.
 */
export function explainMemoryError(e, demo, robot) {
  const msg = String(e?.message || e);
  if (!/Cannot enlarge memory|could not allocate memory|out of memory/i.test(msg) || /mj_stackAlloc/.test(msg)) return e;
  const used = heapBytes(demo.model);
  const label = robot?.kind === 'pack' ? (getRobotManifest(robot.id)?.label || robot.id) : (robot?.label || 'This robot');
  const err = new Error(`${label} needs more memory than the simulator has left`
    + `${used ? ` (${Math.round(used / 1048576)} MB of its 2048 MB are in use)` : ''}. `
    + 'Detailed robots need most of that memory to compile, and memory from earlier scenes is only returned when the page reloads. '
    + 'The previous scene is still loaded. Reloading the page and then choosing this robot and room may work; some very detailed robots do not fit in a room at all.');
  err.code = 'ENV_OUT_OF_MEMORY';
  err.cause = e;
  return err;
}

async function applyEnvironmentUnchecked(demo, opts) {
  const { envId, robot, readRoomXml, onProgress = null, log = () => {} } = opts;
  const env = getEnvironment(envId);
  if (!env) throw new Error(`Unknown environment "${envId}".`);
  if (!robot || (robot.kind !== 'pack' && robot.kind !== 'upload')) {
    throw new Error('applyEnvironment needs a robot: a pack id or an uploaded scene.');
  }
  const cache = opts.cache || createIdbCache();
  const roomXml = await readRoomXml(env);
  const room = profileRoom(demo, env, roomXml);
  const FS = demo.mujoco.FS;

  const ctx = { env, roomXml, room, robot, log, warnings: [], homePose: null, sceneSettings: null };

  const planInto = async (root, robotFile, robotLabel, cacheKey) => {
    // opts.shippedProfiles: false measures at runtime even when a profile ships (tests
    // compare the two; the generator records what this measures).
    const profile = await profileRobot(demo, {
      root, robotFile, homePose: ctx.homePose, cacheKey, cache, sceneSettings: ctx.sceneSettings,
      shipped: opts.shippedProfiles !== false,
    });
    // A home keyframe kept in a scene wrapper is sized for that scene; only the robot's
    // own leading slots are ours to write (applyHomePose writes leading slots).
    if (ctx.homePose) {
      ctx.homePose = { ...ctx.homePose, qpos: (ctx.homePose.qpos || []).slice(0, profile.nq), ctrl: (ctx.homePose.ctrl || []).slice(0, profile.nu) };
    }
    const dropped = sceneSettingsXml(ctx.sceneSettings, { robotNames: new Set(profile.names || []) }).dropped;
    if (dropped.length) ctx.log(`environment: left out scene contact settings for objects the robot does not have: ${dropped.join(', ')}`);
    const { chosen, candidates, warnings } = choosePlacement(profile, env, room.boxes);
    Object.assign(ctx, { root, robotFile, robotLabel, profile, chosen, candidates });
    ctx.warnings.push(...warnings);
    ctx.plan = planFor(profile, env, room, chosen);
    writeScene(FS, root, ctx);
  };

  let entryXmlPath;
  let packPaths = [];
  let sceneDir;

  if (robot.kind === 'pack') {
    const manifest = getRobotManifest(robot.id);
    if (!manifest) throw new Error(`Unknown robot "${robot.id}".`);
    const robotLabel = manifest.label || robot.id;
    const sceneName = packSceneNameFor(demo.params?.scene);
    const applied = await writeGeneratedScene(demo, {
      sceneName,
      robotPack: robot.id,
      onProgress,
      packCache: opts.cache || null,
      // Posed but not settled or snapped: the spawn check below looks at the pose
      // itself, and the room is already fitted to the robot's height.
      settle: 0,
      snap: false,
      route: 'environment',
      compose: async ({ sceneDir: dir, root, pack }) => {
        // The robot's own scene wrapper can hold physics the robot file does not
        // (gen-robot-manifests.mjs sceneSettingsFor): options, floor contact pairs, and
        // for four robots the home keyframe itself.
        ctx.sceneSettings = manifest.sceneSettings || null;
        ctx.homePose = pack.homePose || manifest.sceneSettings?.homePose || null;
        let robotFile = pack.entry;
        if (manifest.entryIsScene) {
          // A few dropdown entries are a scene with the robot inline (iit_softfoot):
          // drop its floor rather than stack two floors at different heights.
          const cleaned = cleanRobotXmlDetailed(dec(FS.readFile(`${root}/${pack.entry}`)));
          if (cleaned.xml) {
            robotFile = ENV_ROBOT_COPY;
            FS.writeFile(`${root}/${robotFile}`, enc(cleaned.xml));
          }
          if (cleaned.contact.length) ctx.sceneSettings = { contact: cleaned.contact, floorGeoms: cleaned.floorGeoms };
        }
        // planInto writes the scene and its metadata straight into the directory;
        // only the entry needs handing back.
        await planInto(root, robotFile, robotLabel, packProfileKey(robot.id));
        return { files: [], entryXmlPath: `${dir}/${ENV_ENTRY}` };
      },
    });
    entryXmlPath = applied.entryXmlPath;
    sceneDir = applied.sceneDir;
    packPaths = applied.packPaths;
    applyHomePose(demo, ctx.homePose);       // writeGeneratedScene did too; harmless and explicit
    // The new scene is live, so the other directory holds only the scene it replaced.
    for (const other of ENV_SCENE_NAMES) {
      if (other === sceneName) continue;
      const dir = `/working/custom_scenes/${other}`;
      rmrf(FS, dir);
      try { FS.rmdir(dir); } catch (_) { /* was not there */ }
    }
  } else {
    // An upload is composed in place, beside its own files, so its meshes resolve and
    // the existing snapshot path keeps both the upload and the room.
    const dir = String(robot.dir || '');
    const m = /^custom_scenes\/([^/]+)$/.exec(dir);
    if (!m) throw new Error(`An uploaded robot must live in custom_scenes/<name>, not "${dir}".`);
    assertSafeSceneName(m[1]);
    const entry = String(robot.entry || 'scene.xml');
    if (entry.includes('/') || entry.startsWith('.')) throw new Error(`Invalid upload entry "${entry}".`);
    sceneDir = dir;
    const root = `/working/${dir}`;
    const original = dec(FS.readFile(`${root}/${entry}`));
    // This directory may hold the scene that is live now (the upload in another room);
    // if the new one does not load, put its files back as they were.
    const previousModel = demo.model;
    const saved = snapshotFiles(FS, [ENV_ENTRY, ENV_META, ENV_ROBOT_COPY].map((f) => `${root}/${f}`));
    const kf = extractAndStripKeyframes(original);
    ctx.homePose = kf.homePose;
    // The upload is its own scene, so its options and compiler come with it; only floor
    // contact pairs have to move, because its floor does not.
    const detail = cleanRobotXmlDetailed(kf.xml);
    const cleaned = detail.xml ?? kf.xml;
    if (detail.contact.length) ctx.sceneSettings = { contact: detail.contact, floorGeoms: detail.floorGeoms };
    try {
      FS.writeFile(`${root}/${ENV_ROBOT_COPY}`, enc(cleaned));
      await planInto(root, ENV_ROBOT_COPY, robot.label || m[1], uploadProfileKey(cleaned, kf.homePose, detail.contact));
      entryXmlPath = `${dir}/${ENV_ENTRY}`;
      // Passed explicitly rather than set on params.scene first: reloadScene only
      // adopts it on success, so a robot that will not compile in the room leaves the
      // previous scene current instead of pointing it at a broken file.
      await demo.reloadScene(entryXmlPath, { finish: false, route: 'environment' });   // finished once, at the end
    } catch (e) {
      if (demo.model === previousModel) restoreFiles(FS, saved);
      throw e;
    }
    applyHomePose(demo, ctx.homePose);
  }

  const { report, retries } = await verifyAndRetry(demo, ctx);
  // The same finishing step as every other load: settle (unless that means falling
  // over) and record the result as the spawn Reset returns to. No snap: the room was
  // placed so the robot stands on it.
  const spawn = finishSceneLoad(demo, { homePose: ctx.homePose, recordHomePose: true, settle: opts.settle, snap: false });
  const settled = spawn ? spawn.settled : { steps: 0, seconds: 0, atRest: false, unstable: false };

  return {
    envId: env.id,
    envVersion: env.version,
    entryXmlPath,
    sceneDir,
    packPaths,
    robot,
    robotLabel: ctx.robotLabel,
    homePose: ctx.homePose,
    profile: ctx.profile,
    chosen: ctx.chosen,
    props: ctx.plan.props,
    camera: ctx.plan.camera,
    warnings: ctx.warnings,
    notes: ctx.plan.notes,
    penetrations: report,
    retries,
    settled,
    modelStats: readModelStats(demo.model),
    meta: JSON.parse(dec(FS.readFile(`/working/${sceneDir}/${ENV_META}`))),
  };
}

/** Reads robospace_env.json beside a scene, or null. Used on restore and by Python. */
export function readEnvironmentMeta(FS, entryXmlPath) {
  if (!entryXmlPath || !entryXmlPath.endsWith(`/${ENV_ENTRY}`)) return null;
  const dir = entryXmlPath.slice(0, -(ENV_ENTRY.length + 1));
  try {
    return JSON.parse(dec(FS.readFile(`/working/${dir}/${ENV_META}`)));
  } catch (_) {
    return null;
  }
}

/** Removes an upload's environment files so its own scene.xml is what remains. */
export function clearUploadEnvironment(FS, dir) {
  for (const f of [ENV_ENTRY, ENV_META, ENV_ROBOT_COPY, PROBE]) {
    try { FS.unlink(`/working/${dir}/${f}`); } catch (_) { /* not there */ }
  }
}

export { rmrf, surfacesOf };
