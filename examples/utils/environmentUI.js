// examples/utils/environmentUI.js
//
// The Environment dropdown, and the window.robospace* entry points Python uses for
// the same thing. Everything that places a robot goes through
// environmentLoader.applyEnvironment(); this file only decides WHICH robot, keeps
// the two toolbar pickers telling the truth, and points the camera.
//
// Which robot. The Robot picker (#scene-selector) stays the robot chooser. Its value is one of:
//   a Menagerie path ("franka_emika_panda/scene.xml")  → the pinned pack for it
//   an upload ("custom_scenes/<name>/scene.xml" with a robospace_upload.json marker,
//     written by FileUploadManager)                    → composed in place
//   a library robot on its own floor, from Python load_robot()
//     ("custom_scenes/<id>_dev/scene.xml" with a robospace_pack.json marker,
//     written by window.robospaceLoadRobot)            → the pinned pack it names
//   anything else (agent scenes, Python scenes, Meta-World, dataset tasks) already
//     has a world of its own, so the Environment picker is disabled for it.
//
// While a room is active, the Robot picker keeps showing the robot (not the
// composed file), and picking another robot there re-places the new robot in the
// same room (main.js routes that change here).
//
// Only environments.js is imported statically: it is small. The loader pulls in the
// pack manifests (~160 KB), so it is imported on first use, versioned like every
// other lazy module so an edit is not served stale.

import { listEnvironments, getEnvironment } from '../environments/environments.js';
import { MENAGERIE_MODELS } from './menagerieManifest.js';
import { entryForStagePath } from './stageScene.js';
import { emitAnalytics, megabytes } from './analytics.js';
import { heapBytes } from './wasmHeap.js';

export const UPLOAD_MARKER = 'robospace_upload.json';
// Written beside the bare-robot scene that Python load_robot() builds. Without it that
// scene looked like any agent scene ("already has its own world"), so
// load_robot('x') followed by load_environment('kitchen') was refused.
export const PACK_MARKER = 'robospace_pack.json';
const PACK_ID = /^[A-Za-z0-9_-]{1,64}$/;

/** The marker file window.robospaceLoadRobot writes beside its scene.xml. */
export function packMarkerFile(packId, entry = 'scene.xml') {
  return { path: PACK_MARKER, content: JSON.stringify({ pack: packId, entry }) };
}
const ENV_ENTRY_SUFFIX = '/robospace_environment.xml';
const ENV_META = 'robospace_env.json';
const DEFAULT_ROBOT_SCENE = 'universal_robots_ur5e/scene.xml';
const PROGRESS_THROTTLE_MS = 250;

const MENAGERIE_PATHS = new Set([DEFAULT_ROBOT_SCENE, ...MENAGERIE_MODELS.map((m) => m.xml_path)]);

const readJson = (FS, path) => {
  try { return JSON.parse(new TextDecoder().decode(FS.readFile(path))); } catch (_) { return null; }
};

/** MuJoCo (x, y, z), Z-up → three.js (x, z, -y), Y-up. Same swizzle as getPosition. */
const toThree = (p) => [p[0], p[2], -p[1]];

export class EnvironmentController {
  /**
   * @param {object} demo
   * @param {{versioned: Function, say: Function}} opts
   */
  constructor(demo, { versioned = (s) => s, say = console.log, packCache = null } = {}) {
    this.demo = demo;
    this.versioned = versioned;
    this.say = say;
    this.packCache = packCache;   // null: IndexedDB. Node tests pass a disk cache.
    this.select = null;
    this.active = null;        // { envId, robot, meta } while a room is loaded
    this.busy = false;
  }

  /** The official build only: profiling needs geom_aabb and mj_kinematics. */
  supported() {
    return typeof this.demo.mujoco?.mj_kinematics === 'function';
  }

  loader() {
    return import(this.versioned('./environmentLoader.js'));
  }

  packs() {
    return import(this.versioned('./robotPacks.js'));
  }

  mount(select) {
    this.select = select;
    if (!select) return;
    select.innerHTML = '';
    const none = document.createElement('option');
    none.value = '';
    none.textContent = 'None (robot only)';
    select.appendChild(none);
    for (const env of listEnvironments()) {
      const option = document.createElement('option');
      option.value = env.id;
      option.textContent = env.label;
      option.title = env.description;
      select.appendChild(option);
    }
    select.addEventListener('change', () => { this._onSelect(select.value); });
    this.refresh();
  }

  /**
   * What robot the current scene is, as a robot source for applyEnvironment, or why
   * there is none. Synchronous: it is called on every scene change to set the
   * dropdown's enabled state, and must not pull in the pack manifests.
   */
  describeScene(scene = this.demo.params?.scene) {
    const FS = this.demo.mujoco?.FS;
    if (!scene || !FS) return { robot: null, reason: 'No scene is loaded yet.' };
    if (scene.endsWith(ENV_ENTRY_SUFFIX)) {
      const meta = readJson(FS, `/working/${scene.slice(0, -ENV_ENTRY_SUFFIX.length)}/${ENV_META}`);
      if (meta?.robot) return { robot: meta.robot, meta };
      return { robot: null, reason: 'This environment scene has lost its metadata; pick the robot again.' };
    }
    if (MENAGERIE_PATHS.has(scene)) return { robot: { kind: 'menagerie', xmlPath: scene } };
    // A floorless entry loaded on its stage (stageScene.js) is still that robot.
    const staged = entryForStagePath(scene);
    if (staged && MENAGERIE_PATHS.has(staged)) return { robot: { kind: 'menagerie', xmlPath: staged } };
    const m = /^custom_scenes\/([^/]+)\/([^/]+)$/.exec(scene);
    if (m) {
      const marker = readJson(FS, `/working/custom_scenes/${m[1]}/${UPLOAD_MARKER}`);
      if (marker) {
        return { robot: { kind: 'upload', dir: `custom_scenes/${m[1]}`, entry: marker.entry || m[2], label: marker.label || m[1] } };
      }
      // Only the file the marker names is the bare robot; anything else written into
      // the same folder is someone's own scene. The id is checked for shape here and
      // against the pack manifests by the loader, which never trusts it further.
      const pack = readJson(FS, `/working/custom_scenes/${m[1]}/${PACK_MARKER}`);
      if (pack && typeof pack.pack === 'string' && PACK_ID.test(pack.pack) && m[2] === (pack.entry || 'scene.xml')) {
        return { robot: { kind: 'pack', id: pack.pack } };
      }
    }
    return { robot: null, reason: 'This scene already has its own world. Pick a robot from the Robot picker to place it in a room.' };
  }

  /** Brings the dropdown in line with whatever scene is loaded now. */
  refresh() {
    const select = this.select;
    const { robot, meta, reason } = this.describeScene();
    if (meta) {
      this.active = { envId: meta.envId, robot: meta.robot, meta };
    } else if (this.active && !this.busy) {
      this.active = null;     // something else loaded a scene: the room is gone
    }
    if (!select) return;
    select.value = this.active ? this.active.envId : '';
    if (!this.supported()) {
      select.disabled = true;
      select.title = 'Environments need the default physics build. Remove ?mj=legacy from the address.';
    } else {
      select.disabled = this.busy || !robot;
      select.title = robot ? 'Place the robot in a room' : (reason || '');
    }
    if (this.active) this._showRobotInSceneMenu(this.active.robot).catch(() => {});
  }

  reset() {
    this.active = null;
    if (this.select) this.select.value = '';
    this.refresh();
  }

  /** Called by main.js when the Robot picker changes while a room is active. */
  async replaceRobot(sceneValue) {
    if (!this.active) return false;
    const { robot } = this.describeScene(sceneValue);
    if (!robot || robot.kind === 'environment') return false;
    await this.apply(this.active.envId, robot, { route: 'robot_swap' });
    return true;
  }

  async _onSelect(value) {
    if (this.busy) { this.refresh(); return; }
    try {
      if (!value) await this.clear();
      else {
        const robot = this.active?.robot || this.describeScene().robot;
        if (!robot) { this.say(this.describeScene().reason || 'Pick a robot first.', 'warn'); this.refresh(); return; }
        await this.apply(value, robot, { route: 'toolbar' });
      }
    } catch (_) {
      // apply()/clear() already reported it; put the dropdown back.
      this.refresh();
    }
  }

  async _resolvePack(robot) {
    if (robot.kind !== 'menagerie') return robot;
    const { packIdForMenageriePath } = await this.packs();
    const id = packIdForMenageriePath(robot.xmlPath);
    if (!id) throw new Error(`No pinned robot pack for ${robot.xmlPath}.`);
    return { kind: 'pack', id };
  }

  async _readRoomXml(env) {
    const url = new URL(`../environments/${env.file}`, import.meta.url);
    const v = new URL(import.meta.url).searchParams.get('v');
    if (v) url.searchParams.set('v', v);
    const res = await fetch(url);
    if (!res.ok) throw new Error(`Could not fetch ${env.file}: HTTP ${res.status}`);
    return res.text();
  }

  /**
   * Places `robot` in room `envId`. Returns the loader's result. Throws after
   * reporting, so Python sees the error and the toolbar puts its dropdown back.
   */
  async apply(envId, robotIn, { route = 'other' } = {}) {
    const env = getEnvironment(envId);
    if (!env) throw new Error(`Unknown environment "${envId}". Try one of: ${listEnvironments().map((e) => e.id).join(', ')}`);
    if (!this.supported()) throw new Error('Environments need the default physics build. Remove ?mj=legacy from the address.');
    if (this.busy) throw new Error('An environment is already loading.');
    const demo = this.demo;
    const bridge = demo.parentBridge;
    this.busy = true;
    this.refresh();
    const started = performance.now();
    // Analytics names a pack by its id; an upload is only ever "upload", never its
    // file or folder name, which the user chose.
    const robotLabel = (r) => (r?.kind === 'pack' ? r.id : r?.kind === 'menagerie' ? r.xmlPath : r?.kind === 'upload' ? 'upload' : 'unknown');
    let robotForEvent = robotIn;
    try {
      const robot = await this._resolvePack(robotIn);
      robotForEvent = robot;
      const [{ applyEnvironment }, packs] = await Promise.all([this.loader(), this.packs()]);
      const label = robot.kind === 'pack'
        ? (packs.getRobotManifest(robot.id)?.label || robot.id)
        : (robot.label || robot.dir);
      this.say(`Placing ${label} in the ${env.label.toLowerCase()}…`);
      // A recording made against the old model must not replay into the new one.
      demo.playback = null;
      let lastLogged = 0;
      let lastSent = 0;
      const result = await applyEnvironment(demo, {
        envId,
        robot,
        cache: this.packCache || undefined,
        readRoomXml: (e) => this._readRoomXml(e),
        log: (m) => this.say(`  ${m}`),
        onProgress: (p) => {
          const now = performance.now();
          if (bridge && (p.done === p.total || now - lastSent >= PROGRESS_THROTTLE_MS)) {
            lastSent = now;
            bridge._send?.('SCENE_PROGRESS', { projectId: bridge.projectId, phase: 'assets', ...p });
          }
          if (p.bytes - lastLogged < p.totalBytes / 5 && p.done !== p.total) return;
          lastLogged = p.bytes;
          this.say(`  ${p.done}/${p.total} files, ${(p.bytes / 1048576).toFixed(1)}/${(p.totalBytes / 1048576).toFixed(1)} MB`);
        },
      });

      // Snapshots keep a pack as a reference and inline everything else; this is
      // what tells serializeSnapshot which files in the scene dir are the pack's.
      if (bridge) {
        bridge.robotPack = robot.kind === 'pack'
          ? { id: robot.id, commit: packs.packCommit(robot.id), sceneDir: result.sceneDir, paths: result.packPaths }
          : null;
      }
      this.active = { envId, robot, meta: result.meta };
      this._pointCamera(result.camera);
      await this._showRobotInSceneMenu(robot).catch(() => {});

      const slot = result.meta.slot;
      this.say(`✓ ${label} is at the ${slot.label} (${result.settled.atRest ? 'settled' : 'still settling'}) — ${((performance.now() - started) / 1000).toFixed(1)}s`);
      if (result.meta.surface) {
        this.say(`  Work surface: ${result.meta.surface.label}, ${result.meta.surface.height.toFixed(3)} m from the robot base. Origin (0, 0, 0) is the robot base.`);
      }
      if (result.props.length) this.say(`  Objects within reach: ${result.props.map((p) => p.name).join(', ')}`);
      for (const w of result.warnings) this.say(`  ${w}`, 'warn');
      for (const n of result.notes) this.say(`  ${n}`);
      bridge?.emitDirty?.('scene');
      emitAnalytics('environment_apply_completed', {
        env: envId,
        robot: robotLabel(robot),
        route,
        ms: Math.round(performance.now() - started),
        heap_mb: megabytes(heapBytes(demo.model)),
        slot: slot?.id || slot?.label || '',
        settled: result.settled?.atRest ? 1 : 0,
        warnings: result.warnings.length,
      });
      return result;
    } catch (err) {
      this.say(`✗ Could not place the robot in the ${env.label.toLowerCase()}: ${err.message || err}`, 'error');
      emitAnalytics('environment_apply_failed', {
        env: envId,
        robot: robotLabel(robotForEvent),
        route,
        ms: Math.round(performance.now() - started),
        heap_mb: megabytes(heapBytes(demo.model)),
        error_code: err?.code || 'APPLY_FAILED',
        _message: String(err?.message || err).slice(0, 500),
      });
      throw err;
    } finally {
      this.busy = false;
      this.refresh();
    }
  }

  /** "None": the robot alone again, the way it loads from the Robot picker. */
  async clear() {
    const active = this.active;
    if (!active) { this.refresh(); return; }
    const demo = this.demo;
    this.busy = true;
    this.refresh();
    try {
      demo.playback = null;
      const robot = active.robot;
      if (robot.kind === 'upload') {
        const { clearUploadEnvironment } = await this.loader();
        const entry = `${robot.dir}/${robot.entry}`;
        await demo.reloadScene(entry, { route: 'environment_clear' });
        clearUploadEnvironment(demo.mujoco.FS, robot.dir);
        demo.parentBridge?._ensureSceneOption?.(robot.label || robot.dir, entry);
        demo.parentBridge?.emitDirty?.('scene');
      } else if (robot.kind === 'pack') {
        const { PACK_ID_BY_MENAGERIE_PATH } = await this.packs();
        const xmlPath = Object.keys(PACK_ID_BY_MENAGERIE_PATH).find((k) => PACK_ID_BY_MENAGERIE_PATH[k] === robot.id);
        if (!xmlPath) throw new Error(`No Menagerie scene for ${robot.id}.`);
        this.active = null;
        await demo.parentBridge?._handleLoadMenagerieRobot({ xml_path: xmlPath, dir: xmlPath.split('/')[0], name: this._menuLabel(xmlPath) });
        demo.parentBridge?.emitDirty?.('scene');
      }
      this.active = null;
      this.say('Environment removed.');
    } catch (err) {
      this.say(`✗ Could not remove the environment: ${err.message || err}`, 'error');
      throw err;
    } finally {
      this.busy = false;
      this.refresh();
    }
  }

  _menuLabel(xmlPath) {
    const m = MENAGERIE_MODELS.find((x) => x.xml_path === xmlPath);
    return m ? `${m.name} — ${m.maker}` : xmlPath;
  }

  async _menagerieValueFor(robot) {
    if (robot.kind === 'menagerie') return robot.xmlPath;
    if (robot.kind === 'upload') return `${robot.dir}/${robot.entry}`;
    if (robot.kind === 'pack') {
      const { PACK_ID_BY_MENAGERIE_PATH } = await this.packs();
      return Object.keys(PACK_ID_BY_MENAGERIE_PATH).find((k) => PACK_ID_BY_MENAGERIE_PATH[k] === robot.id) || null;
    }
    return null;
  }

  /** Keep the Robot picker naming the robot, not the composed file. */
  async _showRobotInSceneMenu(robot) {
    const sceneSelect = document.getElementById('scene-selector');
    if (!sceneSelect || !robot) return;
    const value = await this._menagerieValueFor(robot);
    if (!value) return;
    if (!sceneSelect.querySelector(`option[value="${CSS.escape(value)}"]`)) {
      const option = document.createElement('option');
      option.value = value;
      option.textContent = robot.kind === 'upload' ? `Custom: ${robot.label || robot.dir}` : this._menuLabel(value);
      sceneSelect.appendChild(option);
    }
    sceneSelect.value = value;
  }

  _pointCamera(camera) {
    const demo = this.demo;
    if (!camera || !demo.camera || !demo.controls) return;
    demo.camera.position.fromArray(toThree(camera.position));
    demo.controls.target.fromArray(toThree(camera.target));
    demo.controls.update();
  }

  /** environment_info() for Python: robot-frame metadata of the active room, or null. */
  info() {
    const { meta } = this.describeScene();
    return meta || null;
  }
}

/** The window.robospace* functions the Python prelude calls. JSON across the boundary
 *  on purpose: a Python dict arrives in JS as a PyProxy this side cannot read. */
export function installEnvironmentGlobals(controller) {
  window.robospaceListEnvironments = () => JSON.stringify(listEnvironments());
  window.robospaceLoadEnvironment = async (name, robot) => {
    const envId = String(name || '');
    let source = null;
    if (robot) {
      const { getRobotManifest } = await controller.packs();
      if (!getRobotManifest(String(robot))) throw new Error(`Unknown robot "${robot}". See list_robots().`);
      source = { kind: 'pack', id: String(robot) };
    } else {
      source = controller.active?.robot || controller.describeScene().robot;
      if (!source) throw new Error(controller.describeScene().reason || 'Load a robot first, or pass robot=.');
    }
    await controller.apply(envId, source, { route: 'python' });
    return JSON.stringify(controller.info());
  };
  window.robospaceEnvironmentInfo = () => {
    const info = controller.info();
    return info ? JSON.stringify(info) : null;
  };
}
