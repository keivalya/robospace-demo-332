// main.js
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { DragStateManager } from './utils/DragStateManager.js';
import { downloadExampleScenesFolder, loadSceneFromURL, compileModel, getPosition, getQuaternion, toMujocoPos, standardNormal } from './mujocoUtils.js';
import { loadMujocoModule as load_mujoco, selectedImpl } from './utils/mujocoModule.js';
import { LivePlotter } from './utils/LivePlotter.js';
import { CameraViewer } from './utils/CameraViewer.js';
import { ParentBridge } from './utils/ParentBridge.js';
import { applyLabTargetMarker } from './utils/labTargetMarker.js';
import { mujocoLogHooks } from './utils/mujocoLog.js';
import { SimClock } from './utils/simClock.js';
import { RealTimeMeter, stepFrame, holdReplay, readoutText } from './utils/realTime.js';
import { endPlayback, heldReplayFrame, nextReplayPose, withReplayPose } from './utils/motionRunner.js';
import { finishSceneLoad, restoreSpawnState, recipeFor } from './utils/spawnState.js';
import { stagePathFor } from './utils/stageScene.js';
import { RenderProfiles } from './utils/renderProfile.js';
import { Visualizers } from './utils/visualizers.js';
import { PLOT_SOURCES, checkPlotSource, plotLabels, plotContext, framePlotValues } from './utils/plotSources.js';
import {
  emitAnalytics, attachAnalyticsSink, flushAnalytics, dropAnalyticsQueue,
  browserLabel, classifyWasmError, wasmResourceTiming, sceneLabel, megabytes,
} from './utils/analytics.js';
import { heapBytes, isOutOfMemory, outOfMemoryMessage } from './utils/wasmHeap.js';

import { MENAGERIE_MODELS } from './utils/menagerieManifest.js';

// index.html loads this module as `main.js?v=N`. Propagate that N to every
// dynamic import() below so bumping the single number in index.html invalidates
// the whole lazily-loaded graph, instead of leaving pythonIntegration.js,
// sceneWriter.js and robotPacks.js served from cache after an edit.
// (Statically imported modules still resolve without the query — for local dev
// use `npm run dev`, which sends Cache-Control: no-store.)
const MODULE_VERSION = (() => {
  try { return new URL(import.meta.url).searchParams.get('v') || ''; } catch { return ''; }
})();
const versioned = (specifier) => (MODULE_VERSION ? `${specifier}?v=${MODULE_VERSION}` : specifier);
// These startup fixes must refresh with the release, including for returning users.
const [
  { FileUploadManager },
  { resolveInitialScene, readStoredScene, forgetStoredScene, DEFAULT_SCENE },
  { EnvironmentController, installEnvironmentGlobals },
  { TilePicker },
  { makePickerItems },
  { ROBOT_CATALOG, ROBOT_GROUPS, ROOM_THUMBNAILS },
] = await Promise.all([
  import(versioned('./utils/FileUploadManager.js')),
  import(versioned('./utils/initialScene.js')),
  import(versioned('./utils/environmentUI.js')),
  import(versioned('./utils/tilePicker.js')),
  import(versioned('./utils/pickerItems.js')),
  import(versioned('./utils/robotCatalog.js')),
]);

// Thumbnails are rendered by `npm run thumbnails` into examples/thumbnails/. A relative
// URL drops main.js's ?v=, so carry it over: a re-render ships with an index.html bump.
const thumbUrl = (rel) => {
  if (!rel) return null;
  const url = new URL(`./thumbnails/${rel}`, import.meta.url);
  if (MODULE_VERSION) url.searchParams.set('v', MODULE_VERSION);
  return url.href;
};
const pickerItems = makePickerItems({
  catalog: ROBOT_CATALOG, groups: ROBOT_GROUPS, rooms: ROOM_THUMBNAILS, thumbUrl,
});


// Steps per frame are bounded in realTime.js: MAX_FRAME_DEBT_MS of simulated time,
// FRAME_STEP_BUDGET_MS of wall time and MAX_STEPS_PER_FRAME steps. settle() caps itself
// the same way.

// ─── bootstrap diagnostics ───────────────────────────────────────────────────
// Everything below runs at module top level, so a single throw or a fetch that
// never settles leaves the page blank with nothing to go on — which is a
// miserable thing to debug and has already cost real time. Track the current
// stage, surface any failure in the page itself, and time out rather than hang.

let bootStage = 'starting';
let bootDone = false;
const setStage = (stage) => { bootStage = stage; window.__robospaceBootStage = stage; };

function showBootError(what, detail) {
  console.error(`[robospace] boot failed during "${bootStage}":`, detail);
  const existing = document.getElementById('robospace-boot-error');
  if (existing) return;
  const box = document.createElement('div');
  box.id = 'robospace-boot-error';
  box.style.cssText = 'position:fixed;inset:0;z-index:99999;background:#161a1f;color:#ffb4b4;'
    + 'font:13px/1.55 ui-monospace,SFMono-Regular,Consolas,monospace;padding:28px 32px;overflow:auto;';
  const title = document.createElement('div');
  title.style.cssText = 'font-size:15px;color:#fff;margin-bottom:14px;font-weight:600;';
  title.textContent = `RoboSpace failed to start (during: ${bootStage})`;
  const msg = document.createElement('pre');
  msg.style.cssText = 'white-space:pre-wrap;word-break:break-word;margin:0 0 16px;';
  msg.textContent = `${what}\n\n${detail && detail.stack ? detail.stack : String(detail)}`;
  const hint = document.createElement('div');
  hint.style.cssText = 'color:#9aa4b2;';
  hint.textContent = 'If this mentions a blocked or failed script, check that the page is being served '
    + 'without a Cross-Origin-Embedder-Policy header (python3 -m http.server sends none), and that no '
    + 'older server is still bound to the port.';
  // Dismissable: this panel covers the whole viewport, so if it ever fires while
  // the simulator is actually usable the user must be able to get back to it.
  const close = document.createElement('button');
  close.textContent = 'Dismiss';
  close.style.cssText = 'margin-top:18px;padding:6px 14px;background:#2c3540;color:#dfe6ee;'
    + 'border:1px solid #3d4854;border-radius:6px;cursor:pointer;font:inherit;';
  close.addEventListener('click', () => box.remove());
  box.append(title, msg, hint, close);
  (document.body || document.documentElement).appendChild(box);
}

/**
 * Routes an uncaught error to whichever surface is appropriate.
 *
 * Before boot finishes, a failure means a blank page with nothing to go on, so it
 * earns the full-screen treatment — that panel exists because a silent blank screen
 * cost real debugging time.
 *
 * After boot, the situation is inverted. An uncaught error is usually one bad scene
 * or one bad script, the simulator is still there, and painting an undismissable
 * full-screen overlay over a working app hides it for the rest of the session. That
 * is what a failed MJCF compile did — and a failed compile is the *expected* case
 * when the agent repairs a scene.
 */
function reportUncaught(what, detail) {
  const detailStr = String((detail && (detail.message || detail.stack || detail.type)) || detail || '');
  if (
    detailStr.includes('PythonError') ||
    detailStr.includes('SystemExit:') ||
    detailStr.includes('Traceback (most recent call last)')
  ) {
    console.warn('[robospace] Python runtime error (handled in Python output panel):', detail);
    return;
  }

  if (bootDone) {
    console.error(`[robospace] ${what}:`, detail);
    const demo = window._roboDemo;
    if (demo && typeof demo.showError === 'function') {
      const text = detail && detail.message ? detail.message : String(detail);
      demo.showError(`${what}: ${text}`);
      return;
    }
  }
  showBootError(what, detail);
}

window.addEventListener('error', (e) => reportUncaught('Uncaught error', e.error || e.message));
window.addEventListener('unhandledrejection', (e) => reportUncaught('Unhandled promise rejection', e.reason));

/** Rejects instead of hanging forever, so a stalled fetch is reported. */
function withTimeout(promise, ms, label) {
  let timer;
  return Promise.race([
    Promise.resolve(promise).finally(() => clearTimeout(timer)),
    new Promise((_, reject) => {
      timer = setTimeout(
        () => reject(new Error(`${label} did not finish within ${ms / 1000}s. `
          + 'Check the Network tab for a request that is still pending.')),
        ms,
      );
    }),
  ]);
}

const loadPyodide = window.loadPyodide;
// Load the MuJoCo Module. The log hooks capture stdout/stderr, which is where
// the XML compiler's diagnostics land — see utils/mujocoLog.js.
setStage('loading MuJoCo WebAssembly');

/*
 * ANALYTICS ONLY — this block changes no behaviour.
 *
 * `streaming_compiled` cannot be read from the outside: Emscripten's
 * instantiateAsync picks streaming vs. buffered internally, in generated code
 * that must not be hand-edited. A transparent wrapper around
 * WebAssembly.instantiateStreaming is the only way to observe the choice. It
 * delegates unchanged, records whether the promise resolved, and is restored in
 * a finally — so if anything here throws, the loader is untouched.
 */
let streamingCompiled = null;
const _origStreaming =
  typeof WebAssembly !== 'undefined' && typeof WebAssembly.instantiateStreaming === 'function'
    ? WebAssembly.instantiateStreaming
    : null;
if (_origStreaming) {
  WebAssembly.instantiateStreaming = function (...args) {
    streamingCompiled = 'attempted';
    return _origStreaming.apply(this, args).then(
      (r) => { streamingCompiled = true; return r; },
      (e) => { streamingCompiled = false; throw e; },
    );
  };
}

// Which .wasm the page actually fetches, for the load-time measurement below.
// Kept in step with examples/utils/mujocoModule.js: the official build ships its
// own binary beside its glue in dist/mujoco/, and only MUJOCO_IMPL=legacy (or
// ?mj=legacy) still uses the vendored 3.3.2 one.
const WASM_URL = (() => {
  const legacy = typeof location !== 'undefined'
    && new URLSearchParams(location.search).get('mj') === 'legacy';
  const rel = legacy ? '../dist/mujoco_wasm.wasm' : '../dist/mujoco/mujoco.wasm';
  try { return new URL(rel, import.meta.url).href; }
  catch (_) { return ''; }
})();

const _wasmT0 = performance.now();
let mujoco;
try {
  mujoco = await load_mujoco(mujocoLogHooks);
} catch (err) {
  const { reason, stage, error_name } = classifyWasmError(err, 'compile');
  emitAnalytics('wasm_load_failed', {
    reason,
    stage,
    ms_elapsed: Math.round(performance.now() - _wasmT0),
    browser: browserLabel(),
    error_name,
    // Relayed for Sentry on the parent side; GA4 only ever sees reason/stage.
    _error_message: String((err && err.message) || err || '').slice(0, 500),
    _error_stack: String((err && err.stack) || '').slice(0, 4000),
  });
  throw err;
} finally {
  if (_origStreaming) WebAssembly.instantiateStreaming = _origStreaming;
}

emitAnalytics('wasm_load_completed', {
  load_ms: Math.round(performance.now() - _wasmT0),
  streaming_compiled: streamingCompiled === true,
  ...wasmResourceTiming(WASM_URL),
});

// Set up Emscripten's Virtual File System
const STORAGE_KEY_SCENE = 'robospace_last_scene';
var initialScene = resolveInitialScene(readStoredScene());
setStage('setting up the virtual filesystem');
mujoco.FS.mkdir('/working');
mujoco.FS.mount(mujoco.MEMFS, { root: '.' }, '/working');

// 23 parallel same-origin fetches. If the server is wedged or a response never
// settles, this is where the page used to freeze silently and forever.
setStage('downloading the bundled example scenes');
await withTimeout(downloadExampleScenesFolder(mujoco), 30000, 'Downloading the bundled example scenes');

setStage(`fetching the initial scene (${initialScene})`);
async function fetchScene(name) {
  const res = await withTimeout(fetch("./examples/scenes/" + name), 15000, `Fetching ${name}`);
  if (!res.ok) throw new Error(`Could not fetch examples/scenes/${name}: HTTP ${res.status}`);
  return res.text();
}

let initialSceneText;
try {
  initialSceneText = await fetchScene(initialScene);
} catch (err) {
  // A scene we cannot load must cost one degraded boot, never a permanent brick.
  // This used to throw at module top level with nothing clearing the stored key,
  // so the page then failed to boot on every subsequent load.
  console.error(`[robospace] falling back to ${DEFAULT_SCENE}:`, err);
  forgetStoredScene();
  if (initialScene === DEFAULT_SCENE) throw err;
  initialScene = DEFAULT_SCENE;
  setStage(`fetching the default scene (${initialScene})`);
  initialSceneText = await fetchScene(initialScene);
}
mujoco.FS.writeFile("/working/" + initialScene, initialSceneText);

export class RoboSpaceDemo {
  constructor() {
    this.mujoco = mujoco;
    this._loadQueue = Promise.resolve();

    // Resolves once a scene has been compiled, successfully or not.
    //
    // The Python prelude cannot run before this. It instantiates `robot =
    // Robot()` at module level, whose DriveBaseComponent reads
    // actuator_names(), which raises "No model is loaded yet." with no model.
    // Pyodide loading and scene loading are two independent chains and nothing
    // ordered them, so this was a live race decided by how long the Pyodide CDN
    // took: with a cold cache the scene always won, and with pyodide.js served
    // from disk cache (8 ms) Python won and the prelude died.
    this._sceneReady = new Promise((resolve) => { this._resolveSceneReady = resolve; });

    // Deliberately NOT loaded here. init() calls loadSceneFromURL for this very
    // same scene moments later, so compiling it in the constructor built an entire
    // mjModel + mjData that was then thrown away — and thrown away is literal: this
    // build's Simulation::free() releases only the two 8-byte wrapper structs, so
    // mj_deleteModel/mj_deleteData never run and the whole allocation leaks. That
    // was ~55 MB of unreclaimable heap on every page load.
    //
    // Safe because render() now returns early while these are null (see
    // _renderFrame), and pythonIntegration's bridge functions already null-guard.
    this.model = null;
    this.state = null;
    this.simulation = null;

    // Define Random State Variables
    this.params = { scene: initialScene, paused: false, help: false, ctrlnoiserate: 0.0, ctrlnoisestd: 0.0, keyframeNumber: 0 };
    this.mujoco_time = 0.0;     // wall-clock catch-up accumulator for render(); NOT sim time
    this._loopSimSeconds = 0;   // simulated seconds the render loop itself has stepped, for the meter
    this.simClock = new SimClock();
    this.realTime = new RealTimeMeter();   // simulated seconds per wall second, for the readout
    this.bodies = {}, this.lights = {};
    this.tmpVec = new THREE.Vector3();
    this.tmpQuat = new THREE.Quaternion();
    this._frameCount = 0;      // monotonic; the stall watchdog reads it
    this._renderFaults = 0;    // reset on every successful scene load
    // Resolved at the end of each rendered frame. This is what lets a Python control
    // loop advance exactly one simulation frame per iteration — see robospaceNextFrame.
    this._frameWaiters = [];
    // Recorded qpos frames awaiting playback. A synchronous script steps the physics far
    // faster than real time and records as it goes; the render loop then plays the
    // recording back at wall-clock speed, which is what lets the whole motion API be
    // await-free without the user losing sight of the motion. Each frame carries its
    // simulated time (frameTimes), and realTime.advanceReplay places the replay by it.
    this.playback = null;
    // Home pose per scene path, so a reload by any route (E, Reload Env, re-picking a
    // robot that is already downloaded) poses the robot the way its first load did.
    // Registry robots have no <keyframe> left to do it (see spawnState.js).
    this.homePoses = new Map();
    // What Reset returns to: the posed, snapped and settled state the last load ended in.
    this.spawnState = null;
    // Why the simulation is paused: 'user' (the button, Space, a saved project) or
    // 'fault' (render errors, NaN). A load lifts a fault pause and keeps a user's.
    this.pausedBy = null;
    // The last loads, for "Copy diagnostics": which route loaded what, and how it ended.
    this.loadHistory = [];
    this.mujocoImpl = selectedImpl();
    this._sceneReadyFlag = false;
    this._pythonReadyFlag = false;
    this.setupStatusIndicator();
    this.setupToolbar();
    this.setupProgramControls();
    this.setupPythonIntegration();

    // this.container = document.createElement( 'div' );
    // document.body.appendChild( this.container );
    this.container = document.getElementById('appbody');

    this.scene = new THREE.Scene();
    this.scene.name = 'scene';

    this.camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.001, 100);
    this.camera.name = 'PerspectiveCamera';
    this.camera.position.set(2.0, 1.7, 1.7);
    this.scene.add(this.camera);

    // Named and kept on the instance because the Meta-World path swaps it for
    // MuJoCo's grey and loadSceneFromURL has to put it back -- scene.background
    // survives a scene load, so an unrestored override tints every later scene.
    this.defaultBackground = new THREE.Color(0.15, 0.25, 0.35);
    this.scene.background = this.defaultBackground.clone();
    this.scene.fog = new THREE.Fog(this.scene.background.clone(), 15, 25.5);

    this.ambientLight = new THREE.AmbientLight(0xffffff, 0.1);
    this.ambientLight.name = 'AmbientLight';
    this.scene.add(this.ambientLight);

    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.outputEncoding = THREE.sRGBEncoding;
    // Cap at 2× to avoid excessive GPU load on very high-DPI screens
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    // Initial size — will be corrected by onWindowResize() called below.
    // false = don't touch canvas inline style; CSS fills appbody via position:absolute.
    this.renderer.setSize(window.innerWidth, window.innerHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap; // default THREE.PCFShadowMap
    // Two render profiles (utils/renderProfile.js): "studio" on screen, "mujoco" for
    // every camera capture a script or policy sees. ?render=mujoco puts the capture's
    // materials and textures on screen for comparing; not its pixels (docs/rendering.md).
    let screenProfile = 'studio';
    try { if (new URLSearchParams(window.location.search).get('render') === 'mujoco') screenProfile = 'mujoco'; } catch (_) { /* no URL */ }
    this.renderProfiles = new RenderProfiles(this, THREE, { screen: screenProfile });
    // Image lighting is a nicety: if it fails, the screen keeps the plain lights and
    // nothing else is affected, so neither path may reject.
    import('three/addons/environments/RoomEnvironment.js')
      .then(({ RoomEnvironment }) => this.renderProfiles.init(RoomEnvironment))
      .catch((e) => {
        console.warn('[robospace] image lighting unavailable:', e);
        return this.renderProfiles.init(null).catch((e2) => console.warn('[robospace] render profile setup failed:', e2));
      });
    this.renderer.setAnimationLoop(this.render.bind(this));
    this._startRenderWatchdog();

    this.container.appendChild(this.renderer.domElement);

    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(0, 0.7, 0);
    this.controls.panSpeed = 2;
    this.controls.zoomSpeed = 1;
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.10;
    this.controls.screenSpacePanning = true;
    this.controls.update();

    this._onWindowResizeBound = this.onWindowResize.bind(this);
    this._onKeyDownBound = this.onKeyDown.bind(this);
    window.addEventListener('resize', this._onWindowResizeBound);
    window.addEventListener('keydown', this._onKeyDownBound);

    // Initialize the Drag State Manager.
    this.dragStateManager = new DragStateManager(this.scene, this.renderer, this.camera, this.container.parentElement, this.controls);
    this.onWindowResize();

    this.fileUploadManager = new FileUploadManager(this.mujoco, this);

    this.livePlotter = new LivePlotter();
    this.plotSource = 'joints';
    this._plotJointLabels = [];
    this._plotContext = null;
    this.livePlotter.setSources(Object.entries(PLOT_SOURCES).map(([k, label]) => [k, k === 'joints' ? 'Joints (0–7)' : label]),
      this.plotSource, (name) => this.setPlotSource(name));
    // Teaching overlays (utils/visualizers.js). On their own three.js layer, which only
    // this camera sees: camera images and the picture-in-picture never show them.
    this.visualizers = new Visualizers(THREE, this.scene, this.camera, { mujoco: this.mujoco });
    this._wireOverlayMenu();
    this.cameraViewer = new CameraViewer(this.container);
    this.cameraViewer.renderProfiles = this.renderProfiles;

    const camBtn = document.getElementById('camera-toggle-button');
    if (camBtn) this.cameraViewer.setToggleButton(camBtn);


    // versioned() is passed in because ParentBridge lazily imports sceneWriter /
    // robotPacks for APPLY_SCENE, and a lazy import without the ?v=N serves stale.
    this.parentBridge = new ParentBridge(this, { versioned });
    window._roboDemo = this;
    window.getSelectedBodyName = () => this.dragStateManager?.getSelectedBodyName() || null;
  }

  setupStatusIndicator() {
    const el = document.getElementById('sim-status');
    const label = el ? el.querySelector('.sim-status-label') : null;
    const STATE_LABELS = {
      loading: 'Simulation Loading…',
      ready:   'Simulation Ready',
      running: 'Running script',
      error:   'Error',
    };
    const setStatus = (state, customLabel) => {
      if (!el) return;
      el.classList.remove('loading', 'ready', 'running', 'error');
      el.classList.add(state);
      if (label) label.textContent = customLabel || STATE_LABELS[state] || state;
    };
    this.setSimStatus = setStatus;
    window.setSimStatus = setStatus;
    setStatus('loading');

    // Shown only while the device cannot keep up. aria-hidden because the chip is a
    // live region and this changes every second; the state it reports is pace, not an
    // event worth interrupting a screen reader for.
    if (el && !el.querySelector('.sim-rtf')) {
      const rtf = document.createElement('span');
      rtf.className = 'sim-rtf';
      rtf.setAttribute('aria-hidden', 'true');
      rtf.hidden = true;
      rtf.title = 'This device cannot step the physics as fast as real time, so motion on '
        + 'screen runs slower than it would on a faster machine. The physics is not '
        + 'changed: every step is the same size, so results are the same, only slower.';
      // The number and its suffix apart, so a phone-width bar can drop " real time".
      const num = document.createElement('span');
      const suffix = document.createElement('span');
      suffix.className = 'sim-rtf-suffix';
      suffix.textContent = ' real time';
      rtf.append(num, suffix);
      el.appendChild(rtf);
      this._rtfEl = rtf;
      this._rtfNum = num;
    }
  }

  /** Feeds the real-time meter once per frame and keeps the readout in step with it. */
  _sampleRealTime(timeMS, running) {
    const meter = this.realTime;
    if (!meter) return;
    meter.sample(timeMS, this._loopSimSeconds, running);
    if (!this._rtfEl) return;
    // Compared with what is shown, not with the factor a frame ago: reset() on a reload
    // nulls the factor outside this method, and a before/after test then never noticed,
    // leaving the old scene's "0.50x" up (review E, 2026-12-11).
    const text = readoutText(meter);
    if (text === this._rtfShown) return;
    this._rtfShown = text;
    this._rtfEl.hidden = text === null;
    if (text !== null) this._rtfNum.textContent = text;
  }

  _markReady(which) {
    if (which === 'scene') {
      this._sceneReadyFlag = true;
      // Both the success and failure paths mark the scene ready, so awaiting
      // this cannot hang on a scene that fails to compile.
      this._resolveSceneReady?.();
    }
    if (which === 'python') this._pythonReadyFlag = true;
    if (this._sceneReadyFlag && this._pythonReadyFlag) {
      bootDone = true;
      if (this.setSimStatus) this.setSimStatus('ready');
    }
  }

  async setupToolbar() {
    // Robot selector. The <select> stays the source of truth for every caller that
    // reads or sets it; the picture grid mounted below is a view on top of it.
    const sceneSelector = document.getElementById('scene-selector');
    if (sceneSelector) {
      // The default robot, then the picker's filter groups in order.
      pickerItems.buildRobotOptions(sceneSelector, MENAGERIE_MODELS, this.params.scene);

      // Ensure current scene option exists if custom
      if (!sceneSelector.querySelector(`option[value="${CSS.escape(this.params.scene)}"]`)) {
        const option = document.createElement('option');
        option.value = this.params.scene;
        option.textContent = this.params.scene;
        option.selected = true;
        sceneSelector.appendChild(option);
      } else {
        sceneSelector.value = this.params.scene;
      }

      sceneSelector.addEventListener('change', async (e) => {
        const selectedXmlPath = e.target.value;
        // With a room active, a new robot goes into the same room rather than
        // replacing the room with the robot's own Menagerie scene.
        if (this.environments?.active) {
          try {
            if (await this.environments.replaceRobot(selectedXmlPath)) return;
          } catch (_) {
            this.environments.refresh();   // apply() reported it; the room is unchanged
            return;
          }
        }
        this.params.scene = selectedXmlPath;
        try { localStorage.setItem(STORAGE_KEY_SCENE, this.params.scene); } catch (_) {}

        try {
          const FS = this.mujoco.FS;
          const fullPath = `/working/${selectedXmlPath.replace(/^\/+/, '')}`;
          const exists = FS.analyzePath(fullPath).exists;

          const selectedText = e.target.options[e.target.selectedIndex]?.textContent || selectedXmlPath;
          if (typeof window.pythonOutput === 'function') {
            window.pythonOutput(`\n[RoboSpace] Selected scene/robot: "${selectedText}"`);
          }

          if (!exists && this.parentBridge) {
            const makerDir = selectedXmlPath.split('/')[0];
            if (typeof window.pythonOutput === 'function') {
              window.pythonOutput(`[RoboSpace] Downloading assets from MuJoCo Menagerie...`);
            }
            await this.parentBridge._handleLoadMenagerieRobot({
              xml_path: selectedXmlPath,
              dir: makerDir,
              name: selectedText,
            });
          } else {
            if (typeof window.pythonOutput === 'function') {
              window.pythonOutput(`[RoboSpace] Loading scene from cache...`);
            }
            // A floorless entry (a gripper, a camera) was given a stage file with a floor
            // and lights when it was first downloaded; reload that, not the bare model.
            const stage = stagePathFor(selectedXmlPath);
            const loadPath = stage && FS.analyzePath(`/working/${stage}`).exists ? stage : selectedXmlPath;
            await this.reloadScene(loadPath, { route: 'picker_cached' });
            if (typeof window.pythonOutput === 'function') {
              window.pythonOutput(`✓ [RoboSpace] Loaded "${selectedText}" successfully.`);
            }
          }
          this.parentBridge?.emitDirty('scene');
        } catch (err) {
          console.error('[scene-selector] failed to load scene:', err);
          if (typeof window.pythonOutput === 'function') {
            window.pythonOutput(`✗ [RoboSpace] Failed to load "${e.target.value}": ${err.message || err}`);
          }
        }
      });
    }

    // Environment selector: a room around whichever robot is loaded.
    // say() is defined further down this module; it is only called on user action,
    // long after the module has finished evaluating.
    this.environments = new EnvironmentController(this, {
      versioned,
      say: (text, level) => say(text, level),
    });
    const environmentSelector = document.getElementById('environment-selector');
    this.environments.mount(environmentSelector);
    installEnvironmentGlobals(this.environments);

    // The pictures. Uploading lives in the robot grid's last tile.
    if (environmentSelector) {
      this.environmentPicker = new TilePicker(environmentSelector, {
        name: 'Environment',
        layout: 'cards',
        isBusy: () => !!this.environments?.busy,
        describe: (option) => pickerItems.describeRoom(option, sceneSelector
          && [...sceneSelector.querySelectorAll('option')].find((o) => o.value === sceneSelector.value)),
      });
    }
    if (sceneSelector) {
      this.robotPicker = new TilePicker(sceneSelector, {
        name: 'Robot',
        layout: 'grid',
        columns: 6,
        visibleRows: 3,
        search: {
          placeholder: `Search ${Object.keys(ROBOT_CATALOG).length} robots`,
          empty: (q) => `No robot matches "${q}". Upload your own:`,
        },
        groups: [...ROBOT_GROUPS, { id: 'yours', label: 'Yours' }],
        extraTiles: [{
          key: 'upload',
          label: 'Upload robot',
          sublabel: '.xml · .urdf · .zip',
          title: 'Upload your own robot: MJCF (.xml), URDF, or a .zip with its meshes',
          glyph: 'upload',
          onChoose: () => this.fileUploadManager?.openDialog(),
        }],
        describe: pickerItems.describeRobot,
        // "Robot only" shows the current robot.
        onSync: () => this.environmentPicker?.refresh(),
      });
    }

    // Live plot toggle (floating overlay button)
    const plotBtn = document.getElementById('plot-toggle-button');
    if (plotBtn) plotBtn.addEventListener('click', () => {
      this.livePlotter.toggle();
      plotBtn.classList.toggle('active', !!this.livePlotter.visible);
    });

    // Camera toggle (floating overlay button)
    const camBtn = document.getElementById('camera-toggle-button');
    if (this.cameraViewer && camBtn) {
      this.cameraViewer.setToggleButton(camBtn);
    }

    // Pause / Play toggle
    const pauseButton = document.getElementById('pause-button');
    if (pauseButton) pauseButton.addEventListener('click', () => {
      this.setPaused(!this.params.paused, 'user');
    });

    // Reset: back to where the scene started, not to MuJoCo's qpos0 (see resetToSpawn).
    const resetBtn = document.getElementById('reset-button');
    if (resetBtn) resetBtn.addEventListener('click', () => this.resetToSpawn());

  }

  setupProgramControls() {
    // Examples dropdown menu (Examples / Reset code / Reload Env)
    const menuBtn = document.getElementById('ide-menu-btn');
    const dropdown = document.getElementById('ide-menu-dropdown');
    const importBtn = document.getElementById('ide-import-btn');
    const importInput = document.getElementById('ide-import-file');
    const saveBtn = document.getElementById('save-python');

    const closeMenu = () => {
      if (!dropdown) return;
      dropdown.hidden = true;
      if (menuBtn) menuBtn.setAttribute('aria-expanded', 'false');
    };
    const openMenu = () => {
      if (!dropdown) return;
      dropdown.hidden = false;
      if (menuBtn) menuBtn.setAttribute('aria-expanded', 'true');
    };

    if (menuBtn && dropdown) {
      menuBtn.addEventListener('click', (e) => {
        e.stopPropagation();
        dropdown.hidden ? openMenu() : closeMenu();
      });
      document.addEventListener('click', (e) => {
        if (!dropdown.hidden && !dropdown.contains(e.target) && e.target !== menuBtn) closeMenu();
      });
      document.addEventListener('keydown', (e) => {
        if (e.key === 'Escape' && !dropdown.hidden) closeMenu();
      });

      // Dropdown actions
      dropdown.addEventListener('click', async (e) => {
        const item = e.target.closest('[data-action]');
        if (!item) return;
        closeMenu();
        const action = item.dataset.action;
        if (action === 'reset-code') {
          if (window.resetPythonScript) window.resetPythonScript();
        } else if (action === 'reload-env') {
          try { await this.reloadScene(undefined, { route: 'menu_reload' }); } catch (err) { /* status handled in reloadScene */ }
        } else if (action === 'copy-diagnostics') {
          await this.copyDiagnostics();
        }
      });
    }

    // Populate Examples list (deferred until pythonIntegration loads)
    this._populateExamplesWhenReady();

    // Import Script
    if (importBtn && importInput) {
      importBtn.addEventListener('click', () => importInput.click());
      importInput.addEventListener('change', async (e) => {
        const file = e.target.files && e.target.files[0];
        if (!file) return;
        try {
          const text = await file.text();
          if (window.setPythonScript) window.setPythonScript(text);
        } catch (err) {
          this.showError(`Failed to import "${file.name}": ${this.formatError(err)}`);
        } finally {
          importInput.value = ''; // allow re-selecting the same file
        }
      });
    }

    // Save Script — download current editor content as .py
    if (saveBtn) {
      saveBtn.addEventListener('click', () => {
        const code = window.getPythonScript ? window.getPythonScript() : '';
        const ts = new Date().toISOString().replace(/[-:T]/g, '').slice(0, 15); // YYYYMMDD-HHMMSS
        const filename = `robospace-script-${ts.slice(0, 8)}-${ts.slice(9, 15)}.py`;
        const blob = new Blob([code], { type: 'text/x-python;charset=utf-8' });
        const url = URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = filename;
        document.body.appendChild(a);
        a.click();
        document.body.removeChild(a);
        URL.revokeObjectURL(url);
      });
    }
  }

  async _populateExamplesWhenReady() {
    try {
      const { PYTHON_EXAMPLES, EXAMPLE_LABELS } = await import(versioned('./pythonIntegration.js'));
      const host = document.getElementById('ide-examples-list');
      if (!host || !PYTHON_EXAMPLES) return;
      // Ordered roughly easiest-first. Any example missing from this map is silently
      // absent from the menu, so EXAMPLE_LABELS lives beside the examples themselves —
      // two lists in two files is how load_robot and load_scene stayed unlisted.
      Object.entries(EXAMPLE_LABELS).forEach(([key, label]) => {
        if (!PYTHON_EXAMPLES[key]) return;
        const btn = document.createElement('button');
        btn.className = 'ide-dropdown-item';
        btn.setAttribute('role', 'menuitem');
        btn.textContent = label;
        btn.addEventListener('click', () => {
          if (window.setPythonScript) window.setPythonScript(PYTHON_EXAMPLES[key]);
        });
        host.appendChild(btn);
      });
    } catch (e) {
      console.warn('Failed to populate Examples list:', e);
    }
  }

  async setupPythonIntegration() {
    // Initialize Pyodide
    if (this.pythonApiReady) { this._markReady('python'); return; }

    try {
      window.pyodide = await loadPyodide({
        indexURL: "https://cdn.jsdelivr.net/pyodide/v0.23.4/full/"
      });
      console.log("Pyodide loaded successfully");

      // Load numpy package
      await window.pyodide.loadPackage(["numpy"]);
      console.log("NumPy package loaded");

      // Wait for a compiled model before running the prelude -- see the
      // comment on _sceneReady in the constructor.
      await this._sceneReady;

      // Initialize Python environment
      await this.initializePythonEnvironment();
      this._markReady('python');
    } catch (error) {
      console.error("Failed to initialize Python API:", error);
      this.setSimStatus?.('error', 'Python API failed');
      const output = document.getElementById('python-output');
      if (output) output.textContent = `Python API initialization failed. Reload the page. If this persists, report this error:\n${error.message || error}`;
      const run = document.getElementById('run-python');
      if (run) run.disabled = true;
    }
  }

  /**
   * The only writer of params.paused. It used to be set directly in four places, and
   * the two fault paths changed neither the button nor anything a load would undo:
   * after a render fault the robot sat frozen (often mid-air, mid-replay) under a
   * button still showing "playing", and the message promised that loading a scene
   * would resume it, which nothing did.
   *
   * @param {boolean} paused
   * @param {'user'|'fault'} [by]
   */
  setPaused(paused, by = 'user') {
    const wasFault = this.pausedBy === 'fault';
    this.params.paused = !!paused;
    this.pausedBy = paused ? by : null;
    // A fault set the status chip to "error"; Play after one means carrying on.
    if (!paused && wasFault && this.simulation && this.setSimStatus) this.setSimStatus('ready');
    const btn = document.getElementById('pause-button');
    if (btn) {
      btn.textContent = paused ? '▶' : '⏸';
      btn.classList.toggle('active', !!paused);
      btn.setAttribute('title', paused
        ? (by === 'fault' ? 'Paused after an error. Press Play to resume (Space)' : 'Play (Space)')
        : 'Pause (Space)');
    }
  }

  /**
   * Reset, from the button, R, Python reset() and the NaN tripwire: back to the spawn
   * state the last load recorded (finishSceneLoad), with the clock at zero. MuJoCo's
   * own reset goes to qpos0, which for a registry robot (its keyframe is stripped) is
   * wherever the model file happens to put it: pal_tiago's base 0.96 m above the floor.
   * That is still the fallback when there is no record for the live model.
   */
  /** What the live plot shows: 'joints', 'energy' or 'contact_force' (plotSources.js). */
  setPlotSource(name) {
    checkPlotSource(name);
    this.plotSource = name;
    if (this.livePlotter) {
      this.livePlotter.clear();
      const ctx = this._plotContext && this._plotContext.model === this.model ? this._plotContext : null;
      this.livePlotter.setLabels(plotLabels(name, this._plotJointLabels, ctx));
      this.livePlotter.showSource(name);
    }
    return name;
  }

  // The toolbar's Show button opens four checkboxes, which follow visualize() too.
  // Wired here, not in setupToolbar(), which runs before the visualizers exist.
  _wireOverlayMenu() {
    const overlayBtn = document.getElementById('overlay-toggle-button');
    const overlayMenu = document.getElementById('overlay-menu');
    if (!overlayBtn || !overlayMenu || !this.visualizers) return;
    const boxes = [...overlayMenu.querySelectorAll('input[data-visualizer]')];
    const reflect = (state) => {
      for (const box of boxes) box.checked = !!state[box.dataset.visualizer];
      overlayBtn.classList.toggle('active', Object.values(state).some(Boolean));
    };
    overlayBtn.addEventListener('click', () => {
      overlayMenu.hidden = !overlayMenu.hidden;
      overlayBtn.setAttribute('aria-expanded', String(!overlayMenu.hidden));
    });
    for (const box of boxes) {
      box.addEventListener('change', () => this.visualizers.set({ [box.dataset.visualizer]: box.checked }));
    }
    this.visualizers.onChange(reflect);
    reflect(this.visualizers.state);
  }

  /** Shows or hides the live plot, keeping the toolbar button in step. */
  setPlotVisible(on) {
    if (!this.livePlotter) return false;
    if (on) this.livePlotter.show(); else this.livePlotter.hide();
    document.getElementById('plot-toggle-button')?.classList.toggle('active', !!this.livePlotter.visible);
    return !!this.livePlotter.visible;
  }

  // Overlays are drawn after the bodies are posed. A failure turns them off rather than
  // counting as a render fault, three of which would pause the simulation.
  _drawOverlays() {
    if (!this.visualizers) return;
    try {
      this.visualizers.update(this.model, this.simulation);
    } catch (e) {
      console.warn('[robospace] overlays turned off after an error:', e);
      this.visualizers.set({ contacts: false, com: false, joint_axes: false, frames: false });
    }
  }

  // Energy and contact force are sampled once per drawn frame, and only while stepping
  // live (plotSources.js says why).
  _sampleFramePlot() {
    if (this.plotSource === 'joints' || !this.livePlotter?.visible) return;
    try {
      if (!this._plotContext || this._plotContext.model !== this.model) {
        this._plotContext = plotContext(this.model, this.simulation);
        this.livePlotter.setLabels(plotLabels(this.plotSource, this._plotJointLabels, this._plotContext));
      }
      const values = framePlotValues(this.plotSource, this.mujoco, this.model, this.simulation, this._plotContext);
      if (values) this.livePlotter.sample(values);
    } catch (e) {
      console.warn('[robospace] plot back to joints after an error:', e);
      this.setPlotSource('joints');
    }
  }

  resetToSpawn() {
    if (!this.simulation) return false;
    this.playback = null;
    if (restoreSpawnState(this)) return true;
    this.simulation.resetData();
    this.simulation.forward();
    this.simClock.reset(0);
    return false;
  }

  _onSceneLoaded() {
    // Update plotter labels from joint names
    if (this.livePlotter && this.model) {
      const decoder = new TextDecoder('utf-8');
      const labels = [];
      for (let i = 0; i < Math.min(this.model.njnt, 8); i++) {
        const addr = this.model.name_jntadr[i];
        const raw  = decoder.decode(this.model.names.subarray(addr));
        labels.push(raw.split('\0')[0] || `j${i}`);
      }
      this._plotJointLabels = labels;
      this._plotContext = null;          // rebuilt for the new model on first use
      this.livePlotter.clear();
      this.livePlotter.setLabels(plotLabels(this.plotSource, labels));
    }
    // Which bodies are the room, and how big to draw, for the new model.
    try { this.visualizers?.onSceneLoaded(this.model, this.simulation); } catch (e) { console.warn('[robospace] overlays:', e); }

    // If the model has keyframes, reset to keyframe 0 on initial load to hold steady home pose
    if (this.model && this.model.nkey > 0 && this.simulation) {
      this.simulation.resetDataKeyframe(0);
      this.simulation.forward();
      this.simClock?.reset(this.model.key_time ? this.model.key_time[0] : 0);
    }

    // Update camera viewer
    if (this.cameraViewer) {
      this.cameraViewer.onModelChanged(this.model, this.simulation);
    }

    // New lights and materials: refit the shadows and apply the screen's profile.
    try { this.renderProfiles?.onSceneLoaded(); } catch (e) { console.warn('[robospace] render profile:', e); }
  }

  /**
   * How a load is finished (spawnState.finishSceneLoad).
   *
   * A caller that knows the robot passes homePose (null meaning "none"), and that is
   * recorded for the scene path together with a fingerprint of the model, so a reload
   * by a route that does not know (E, Reload Env, re-picking a downloaded robot)
   * finishes the same way. A record made for a different model is ignored: two robots
   * can share a path (Python's default scene, the two alternating room folders), and
   * one's home pose written into the other drives the wrong joints.
   *
   * A scene someone wrote (custom_scenes/: uploads, load_scene) starts as written: no
   * snap, because its first free body may be a ball rather than a robot, and no
   * settle, so a drop or a pendulum release starts where its author put it.
   */
  _finishOptions(scene, opts = {}) {
    const authored = typeof scene === 'string' && scene.startsWith('custom_scenes/');
    if (opts.homePose !== undefined) {
      return {
        homePose: opts.homePose,
        recordHomePose: true,
        settle: opts.settle !== undefined ? opts.settle : (authored ? 0 : undefined),
        snap: opts.snap !== undefined ? opts.snap : !authored,
      };
    }
    const recipe = recipeFor(this, scene);
    if (recipe) return { homePose: recipe.homePose, settle: recipe.settle, snap: recipe.snap };
    return { homePose: null, settle: authored ? 0 : opts.settle, snap: !authored };
  }

  /**
   * @param {string} [sceneOverride] Scene to load. Defaults to params.scene *as it
   *   is now*, captured here rather than read inside the queued job below.
   *
   *   The queue serialises execution but not intent: params.scene has five writers
   *   (the selector, sceneWriter, ParentBridge's snapshot apply, the uploader), so a
   *   job that read it at run time would load whatever the last writer set — and
   *   then resolve successfully, leaving the caller believing its own scene loaded.
   */
  async reloadScene(sceneOverride, opts = {}) {
    const scene = sceneOverride ?? this.params.scene;
    // How the load ends (spawnState.finishSceneLoad, options from _finishOptions). A
    // caller that finishes the load itself passes finish: false: sceneWriter and the
    // environment loader do, because they pose, check and settle in their own order.
    const finish = opts.finish !== false;
    // Which path asked for this load (picker, key_e, snapshot, environment, ...). Every
    // switching bug so far was specific to one route, so it goes into the diagnostics
    // and the analytics event.
    const route = opts.route || 'other';
    this.clearError();
    if (this.setSimStatus) this.setSimStatus('loading');

    const nextPromise = this._loadQueue.then(async () => {
      const started = performance.now();
      try {
        [this.model, this.state, this.simulation, this.bodies, this.lights] =
          await loadSceneFromURL(this.mujoco, scene, this);
        this.simulation.forward();
        this.params.scene = scene;    // source of truth now matches what loaded
        this._renderFaults = 0;       // a good scene earns a clean slate
        this.simClock.reset(0);       // a new model means a new clock
        this.mujoco_time = 0;
        this.realTime?.reset();       // and says nothing yet about how fast it steps
        // A recording made against the old model must never replay into this one: its
        // frames are the old nq long, so the replay either throws (three of those and
        // rendering pauses) or writes a partial pose and freezes the robot mid-air.
        this.playback = null;
        this.spawnState = null;
        // A drag holds a body index into the old model; in the new one that index is
        // a different body or none at all.
        if (typeof this.dragStateManager?.end === 'function') this.dragStateManager.end();
        this._releaseFrameWaiters();
      } catch (error) {
        // A full heap is the one load failure a user can fix themselves (reload the
        // page), and its raw text ("Cannot enlarge memory, requested 2162364416
        // bytes") says nothing about that.
        if (isOutOfMemory(error)) {
          // Embedded in the editor, reloading this frame alone would come back on the
          // default robot: the editor sends the project once, when it mounts, and its
          // autosave would then save that default over the project. So there the
          // message asks for the whole tab to be reloaded and offers no button.
          const embedded = window.parent !== window;
          this.showError(
            embedded ? `${outOfMemoryMessage(this.model)} Reload this browser tab to free it; your saved project opens again.` : outOfMemoryMessage(this.model),
            embedded ? null : {
              label: 'Reload page',
              title: 'Reload the simulator to free its memory',
              onClick: () => {
                if (window.confirm('Reload the simulator to free memory? Anything not saved will be lost.')) window.location.reload();
              },
            });
        } else {
          this.showError(`Failed to load scene "${scene}": ${this.formatError(error)}`);
        }
        if (this.setSimStatus) this.setSimStatus('error');
        this._recordLoad({ scene, route, ok: false, ms: Math.round(performance.now() - started), error: String(error?.message || error).slice(0, 200) });
        emitAnalytics('scene_load_failed', {
          scene: sceneLabel(scene),
          route,
          error_code: error?.code || (isOutOfMemory(error) ? 'OUT_OF_MEMORY' : 'LOAD_FAILED'),
          heap_mb: megabytes(heapBytes(this.model)),
          _message: String(error?.message || error).slice(0, 500),
        });
        throw error;
      }

      this._onSceneLoaded();
      let spawn = null;
      if (finish) {
        try {
          // Decided here, inside the queue, not when the call was made: a reload (E)
          // queued behind a robot pick must see the record that pick leaves.
          spawn = finishSceneLoad(this, this._finishOptions(scene, opts));
        } catch (e) {
          // A scene that loads but cannot be posed or settled is still worth showing.
          console.warn('[robospace] finishing the scene load failed:', e);
        }
      }
      this.environments?.refresh();
      this._recordLoad({
        scene, route, ok: true, ms: Math.round(performance.now() - started),
        posed: spawn ? spawn.posed : null, snapped: spawn?.snapped ? spawn.snapped.moved : 0,
        unstable: !!spawn?.settled?.unstable, finished: finish,
      });
      emitAnalytics('scene_load_completed', {
        scene: sceneLabel(scene),
        route,
        ms: Math.round(performance.now() - started),
        heap_mb: megabytes(heapBytes(this.model)),
        posed: spawn ? (spawn.posed ? 1 : 0) : -1,
        snapped_mm: spawn?.snapped ? Math.round(spawn.snapped.moved * 1000) : 0,
        unstable: spawn?.settled?.unstable ? 1 : 0,
      });

      // Camera reset — skipped when the parent bridge is restoring a saved camera
      if (!this.parentBridge?.suppressCameraReset) {
        if (!this._frameSmallModel()) {
          this.camera.position.set(2.0, 1.7, 1.7);
          this.controls.target.set(0, 0.7, 0);
        }
        this.controls.update();
      }

      if (this.setSimStatus) this.setSimStatus('ready');
    });

    this._loadQueue = nextPromise.catch(() => {});
    await nextPromise;
  }

  /** "Copy diagnostics": everything a bug report needs, to the clipboard and console. */
  async copyDiagnostics() {
    let text = '';
    try {
      const { buildDiagnostics, formatHealth } = await import(versioned('./utils/sceneHealth.js'));
      const diag = buildDiagnostics(this);
      text = JSON.stringify(diag, null, 2);
      for (const line of formatHealth(diag.health)) window.pythonOutput?.(line);
    } catch (e) {
      window.pythonOutput?.(`Could not build diagnostics: ${e?.message || e}`);
      return;
    }
    try {
      await navigator.clipboard.writeText(text);
      window.pythonOutput?.('Diagnostics copied to the clipboard. Paste them into your bug report.');
    } catch (_) {
      // Clipboard access needs focus and permission; the console always works.
      console.log(text);
      window.pythonOutput?.('Could not reach the clipboard; the diagnostics are in the browser console.');
    }
  }

  _recordLoad(entry) {
    this.loadHistory.push({ at: new Date().toISOString(), ...entry });
    if (this.loadHistory.length > 20) this.loadHistory.shift();
  }

  setLabTarget(spec) {
    this._labTargetGroup = applyLabTargetMarker(THREE, this.scene, this._labTargetGroup, spec);
  }

  async init() {
    // Download the the examples to MuJoCo's virtual file system
    await downloadExampleScenesFolder(mujoco);

    // If the scene has already been changed to a custom scene by a snapshot load,
    // do NOT load the default scene!
    if (this.params.scene !== initialScene) {
      this._markReady('scene');
      return;
    }

    const nextPromise = this._loadQueue.then(async () => {
      try {
        // Initialize the three.js Scene using the .xml Model in initialScene
        [this.model, this.state, this.simulation, this.bodies, this.lights] =
          await loadSceneFromURL(mujoco, initialScene, this);
        this.clearError();
        this._onSceneLoaded();
        try { finishSceneLoad(this, { settle: {} }); } catch (e) {
          console.warn('[robospace] finishing the first scene load failed:', e);
        }
        this._markReady('scene');
      } catch (error) {
        this.showError(`Failed to initialize scene "${initialScene}": ${this.formatError(error)}`);
        if (this.setSimStatus) this.setSimStatus('error');
        throw error;
      }
    });

    this._loadQueue = nextPromise.catch(() => {});
    await nextPromise;
  }

  async initializePythonEnvironment() {
    try {
      const pythonModule = await import(versioned('./pythonIntegration.js'));
      await pythonModule.initializePythonEnvironment(this);
      pythonModule.setupPythonIDE(this);
    } catch (error) {
      console.error("Error setting up Python environment:", error);
      throw error;
    }
  }

  /**
   * Points the camera at a small model (a gripper, a camera, a hand, flybody), which the
   * fixed default view shows as a speck: MuJoCo's own statistic (its <statistic>
   * element when the scene has one, which Menagerie uses as a framing hint, else what
   * the compiler measured). Larger scenes keep the familiar default view. Returns
   * whether it framed anything.
   */
  _frameSmallModel() {
    let center = null;
    let extent = 0;
    try {
      const st = this.model?.stat;
      center = st ? Array.from(st.center) : null;
      extent = st ? Number(st.extent) : 0;
    } catch (_) { return false; }        // the legacy build has no stat
    if (!center || center.length !== 3 || !center.every(Number.isFinite) || !(extent > 0) || extent >= 0.5) return false;
    // The default view's direction, at a distance that fits the model.
    const dir = new THREE.Vector3(2.0, 1.0, 1.7).normalize();
    const target = new THREE.Vector3(center[0], center[2], -center[1]);   // MuJoCo Z-up -> three Y-up
    this.controls.target.copy(target);
    this.camera.position.copy(target).addScaledVector(dir, Math.max(0.2, extent * 2.5));
    return true;
  }

  /**
   * @param {string} message  shown as text, never as markup
   * @param {{label: string, title?: string, onClick: Function}} [action] an optional button
   */
  showError(message, action = null) {
    const errorLog = document.getElementById('error-log');
    if (!errorLog) return;

    const entry = document.createElement('div');
    entry.className = 'error-entry';
    const time = new Date().toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });

    // Build nodes rather than interpolating into innerHTML: `message` now
    // carries MuJoCo's compiler diagnostic, which quotes names straight out of
    // the scene XML. An uploaded or generated model containing markup in a
    // name attribute would otherwise execute here.
    const stamp = document.createElement('span');
    stamp.className = 'error-time';
    stamp.textContent = time;
    const body = document.createElement('span');
    body.className = 'error-text';   // white-space: pre-wrap, so multi-line diagnostics keep their shape
    body.textContent = message;
    entry.append(stamp, document.createTextNode(' '), body);
    if (action?.label && typeof action.onClick === 'function') {
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'error-action';
      button.textContent = action.label;
      if (action.title) button.title = action.title;
      button.addEventListener('click', () => action.onClick());
      entry.append(document.createTextNode(' '), button);
    }

    errorLog.appendChild(entry);
    errorLog.scrollTop = errorLog.scrollHeight;

    const panel = document.getElementById('error-panel');
    if (panel) panel.style.display = 'flex';
  }

  clearError() {
    // no-op: errors remain in the log until user clears them
  }

  formatError(error) {
    if (!error) {
      return 'Unknown error';
    }

    if (typeof error === 'string') {
      return error;
    }

    return error.message || String(error);
  }

  onKeyDown(e) {
    // Don't hijack keys when the user is typing in the Python editor
    if (e.target.tagName === 'TEXTAREA' || e.target.tagName === 'INPUT') return;
    if (document.getElementById('python-ide')?.contains(e.target)) return;

    switch (e.key) {
      case ' ':
        e.preventDefault();
        document.getElementById('pause-button')?.click();
        break;
      case 'r': case 'R':
        document.getElementById('reset-button')?.click();
        break;
      case 'e': case 'E':
        this.reloadScene(undefined, { route: 'key_e' }).catch(() => { /* status handled in reloadScene */ });
        break;
    }
  }

  onWindowResize() {
    const appbody = document.getElementById('appbody');
    const width  = appbody.offsetWidth;
    const height = appbody.offsetHeight;
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height);
  }

  /**
   * Crash boundary around the frame.
   *
   * three.js's animation driver re-requests the frame *after* this callback
   * returns (WebGLAnimation.onAnimationFrame), so a throw here does not drop one
   * frame — it ends rendering for the rest of the session, and `isAnimating` stays
   * true so start() refuses to restart it. A failed MJCF compile used to land
   * exactly here, which made the agent's expected case fatal.
   *
   * This reports through two channels rather than swallowing: the error panel, and
   * window.onerror via a fresh task so the rAF chain above stays intact.
   */
  render(timeMS) {
    try {
      this.renderProfiles?.tick();
      this._renderFrame(timeMS);
      this._frameCount++;
    } catch (err) {
      this._onRenderFault(err);
    }
  }

  /**
   * Last-resort recovery for a stopped animation loop.
   *
   * three.js cannot restart one by itself: once the callback throws, the frame is
   * never re-requested and `isAnimating` stays true, so `setAnimationLoop(cb)`
   * early-returns. Passing null first is the only sequence that revives it. The
   * crash boundary above should mean this never fires — it is here because a frozen
   * viewport with no explanation is the single worst outcome for this app.
   */
  _startRenderWatchdog() {
    let lastSeen = -1;
    if (this._watchdogTimer) clearInterval(this._watchdogTimer);
    this._watchdogTimer = setInterval(() => {
      if (typeof document !== 'undefined' && document.visibilityState !== 'visible') {
        lastSeen = this._frameCount;
        return;
      }
      if (typeof window !== 'undefined' && (window.innerWidth === 0 || window.innerHeight === 0)) {
        lastSeen = this._frameCount;
        return;
      }
      if (this._frameCount === lastSeen) {
        console.warn('[robospace] render loop stalled; restarting it');
        try {
          this.renderer.setAnimationLoop(null);
          this.renderer.setAnimationLoop(this.render.bind(this));
        } catch (e) {
          console.error('[robospace] could not restart the render loop:', e);
        }
      }
      lastSeen = this._frameCount;
    }, 2000);
  }

  dispose() {
    if (this._watchdogTimer) {
      clearInterval(this._watchdogTimer);
      this._watchdogTimer = null;
    }
    if (this._onWindowResizeBound) {
      window.removeEventListener('resize', this._onWindowResizeBound);
    }
    if (this._onKeyDownBound) {
      window.removeEventListener('keydown', this._onKeyDownBound);
    }
    if (this.renderer) {
      this.renderer.setAnimationLoop(null);
    }
    try { this.visualizers?.dispose(); } catch (_) { /* already gone */ }
  }

  _onRenderFault(err) {
    this._renderFaults++;
    console.error(`[robospace] render fault ${this._renderFaults}:`, err);
    if (this._renderFaults === 1) {
      this.showError(`Rendering error: ${this.formatError(err)}`);
      setTimeout(() => { throw err; });     // reaches window.onerror without unwinding rAF
    }
    if (this._renderFaults >= 3 && !this.params.paused) {
      this.setPaused(true, 'fault');
      this.playback = null;          // the usual cause: a recording that no longer fits
      if (this.setSimStatus) this.setSimStatus('error');
      this.showError('Rendering paused after repeated errors. Press Play to resume, or load a scene.');
      emitAnalytics('sim_fault', { kind: 'render', scene: sceneLabel(this.params.scene) });
    }
  }

  /**
   * A drag captured before a scene reload still holds a bodyID from the old model.
   * Indexing the new model with it returns undefined, which becomes a NaN force and
   * takes the entire simulation non-finite with no error anywhere. Validate instead
   * of trusting, and drop the stale drag when it does not fit.
   */
  _validDragBody() {
    const dragged = this.dragStateManager?.physicsObject;
    if (!dragged || !dragged.bodyID) return -1;
    const b = dragged.bodyID;
    if (b > 0 && b < this.model.nbody) return b;
    if (typeof this.dragStateManager.end === 'function') this.dragStateManager.end();
    return -1;
  }

  /** Cheap periodic tripwire. A silent NaN is the worst failure mode in this app:
   *  the scene simply stops responding and nothing is logged. */
  _checkFinite() {
    if (!this.simulation || Number.isFinite(this.simulation.qpos[0])) return;
    console.error('[robospace] simulation state went non-finite; pausing and resetting');
    this.setPaused(true, 'fault');
    try {
      if (!this.resetToSpawn()) { /* resetToSpawn fell back to MuJoCo's reset */ }
    } catch (_) {
      try {
        this.simulation.resetData();
        this.simulation.forward();
        this.simClock.reset(0);
      } catch (__) { /* best effort */ }
    }
    emitAnalytics('sim_fault', { kind: 'nan', scene: sceneLabel(this.params.scene) });
    if (this.setSimStatus) this.setSimStatus('error');
    this.showError('The simulation became numerically unstable (NaN) and has been paused and reset. '
      + 'This usually means interpenetrating geometry or an extreme applied force.');
  }

  _renderFrame(timeMS) {
    this.controls.update();

    // A failed compile leaves BOTH model and simulation null, because
    // loadSceneFromURL frees the old simulation before it compiles the new one.
    // Keep drawing so the camera still orbits; the error panel carries the reason.
    if (!this.model || !this.simulation) {
      this._sampleRealTime(timeMS, false);
      this.renderer.render(this.scene, this.camera);
      return;
    }

    // Playing back a recording takes precedence over stepping. A synchronous script has
    // already advanced the physics to its end state; replaying the frames it recorded is
    // how the user sees the motion that got there. Stepping as well would race it.
    if (!this.params["paused"] && this.playback) {
      // Placed by simulated time, not one recorded frame per rendered frame: that ran
      // at 2x on a 120 Hz display and crawled on a slow one. Kinematic, not re-simulated:
      // the pose with qvel zeroed, borrowed for this draw only (motionRunner.js). Once the
      // last frame is shown the playback ends and the true state is drawn.
      const pose = nextReplayPose(this, timeMS);
      // Replay frames are not debt either: whatever ends the replay (its last frame,
      // skip_playback, a Reset), the next stepping frame resyncs instead of bursting.
      this.mujoco_time = 0;
      this._sampleRealTime(timeMS, false);
      this._drawFrame(pose);
      this._releaseFrameWaiters();
      return;
    }

    if (!this.params["paused"]) {
      let timestep = this.model.getOptions().timestep;
      if (!(timestep > 0)) {
        // `mujoco_time += 0` never reaches timeMS, so the loop below would spin
        // forever and hang the tab rather than failing.
        throw new Error(`Refusing to step: model timestep is ${timestep}.`);
      }
      // A late frame catches up at most MAX_FRAME_DEBT_MS of simulated time, and spends
      // at most FRAME_STEP_BUDGET_MS of wall time doing it (realTime.stepFrame). This
      // used to drop the whole debt whenever a frame was over 35 ms late, which on any
      // device under ~28 fps meant no frame ever stepped and the physics silently stopped.
      const stepOnce = () => {

        // Jitter the control state with gaussian random noise
        if (this.params["ctrlnoisestd"] > 0.0) {
          let rate = Math.exp(-timestep / Math.max(1e-10, this.params["ctrlnoiserate"]));
          let scale = this.params["ctrlnoisestd"] * Math.sqrt(1 - rate * rate);
          let currentCtrl = this.simulation.ctrl;
          for (let i = 0; i < currentCtrl.length; i++) {
            currentCtrl[i] = rate * currentCtrl[i] + scale * standardNormal();
            this.params["Actuator " + i] = currentCtrl[i];
          }
        }

        for (let i = 0; i < this.simulation.qfrc_applied.length; i++) { this.simulation.qfrc_applied[i] = 0.0; }
        const bodyID = this._validDragBody();
        if (bodyID > 0) {
          for (let b = 0; b < this.model.nbody; b++) {
            if (this.bodies[b]) {
              getPosition(this.simulation.xpos, b, this.bodies[b].position);
              getQuaternion(this.simulation.xquat, b, this.bodies[b].quaternion);
              this.bodies[b].updateWorldMatrix();
            }
          }
          this.dragStateManager.update(); // Update the world-space force origin
          const mass = this.model.body_mass[bodyID];
          if (Number.isFinite(mass)) {
            let force = toMujocoPos(this.dragStateManager.currentWorld.clone().sub(this.dragStateManager.worldHit).multiplyScalar(mass * 250));
            let point = toMujocoPos(this.dragStateManager.worldHit.clone());
            this.simulation.applyForce(force.x, force.y, force.z, 0, 0, 0, point.x, point.y, point.z, bodyID);
          } else if (typeof this.dragStateManager.end === 'function') {
            this.dragStateManager.end();
          }
        }

        this.simulation.step();
        this.simClock.advance(1, timestep);

        // Feed live plotter (first 8 qpos values)
        if (this.livePlotter && this.plotSource === 'joints') {
          this.livePlotter.sample(Array.from(this.simulation.qpos).slice(0, 8));
        }
      };
      const stepped = stepFrame(this.mujoco_time, timeMS, timestep * 1000.0, stepOnce);
      this.mujoco_time = stepped.mujocoTime;
      // The meter counts only what this loop stepped: Python's step() and run() advance
      // the clock too, and a Reset sends it back, and neither says how fast the loop runs.
      this._loopSimSeconds += stepped.steps * timestep;
      if ((this._frameCount & 63) === 0) this._checkFinite();
      this._sampleRealTime(timeMS, true);
      if (stepped.steps > 0) this._sampleFramePlot();

    } else if (this.params["paused"]) {
      this._sampleRealTime(timeMS, false);
      holdReplay(this.playback);       // a pause is not replay time
      // Nor is it debt: Play resyncs rather than stepping 100 ms at once.
      this.mujoco_time = 0;
      this.dragStateManager.update(); // Update the world-space force origin
      const b = this._validDragBody();
      if (b > 0) {
        // A drag acts on the true state, so a paused replay ends first: dragging a
        // recorded pose that the replay then overwrites would be lost.
        if (this.playback) endPlayback(this);
        getPosition(this.simulation.xpos, b, this.tmpVec, false); // Get raw coordinate from MuJoCo
        getQuaternion(this.simulation.xquat, b, this.tmpQuat, false); // Get raw coordinate from MuJoCo

        let offset = toMujocoPos(this.dragStateManager.currentWorld.clone()
          .sub(this.dragStateManager.worldHit).multiplyScalar(0.3));
        if (this.model.body_mocapid[b] >= 0) {
          // Set the root body's mocap position...
          console.log("Trying to move mocap body", b);
          let addr = this.model.body_mocapid[b] * 3;
          let pos = this.simulation.mocap_pos;
          pos[addr + 0] += offset.x;
          pos[addr + 1] += offset.y;
          pos[addr + 2] += offset.z;
        } else {
          // Set the root body's position directly...
          let root = this.model.body_rootid[b];
          let addr = this.model.jnt_qposadr[this.model.body_jntadr[root]];
          // A body with no joint gives body_jntadr === -1, so addr is undefined and
          // `pos[NaN] += x` writes nothing while silently poisoning nothing — but a
          // partially-valid addr would corrupt qpos. Only write a real slot.
          if (Number.isInteger(addr) && addr >= 0 && addr + 2 < this.simulation.qpos.length) {
            let pos = this.simulation.qpos;
            pos[addr + 0] += offset.x;
            pos[addr + 1] += offset.y;
            pos[addr + 2] += offset.z;
          }
        }
      }

      this.simulation.forward();
    }

    // A replay paused partway keeps showing where it got to.
    this._drawFrame(this.params.paused && this.playback ? heldReplayFrame(this.playback) : null);
    this._releaseFrameWaiters();
  }

  /**
   * Poses the bodies and draws the screen and the camera picture-in-picture. With a
   * recorded pose, the simulation is borrowed for the draw and given back before this
   * returns, whatever happens (motionRunner.js).
   */
  _drawFrame(pose) {
    withReplayPose(this, pose, () => {
      this._syncTransforms();
      this._drawOverlays();
      this.renderer.render(this.scene, this.camera);
      if (this.cameraViewer) {
        this.cameraViewer.render(this.renderer, this.scene, this.simulation, this.model);
      }
    });
  }

  /** Copies MuJoCo's poses onto the three.js objects. Shared by the stepping path and
   *  the playback path, which is why it is not inline. */
  _syncTransforms() {
    // Update body transforms.
    for (let b = 0; b < this.model.nbody; b++) {
      if (this.bodies[b]) {
        getPosition(this.simulation.xpos, b, this.bodies[b].position);
        getQuaternion(this.simulation.xquat, b, this.bodies[b].quaternion);
        this.bodies[b].updateWorldMatrix();
      }
    }

    // Update light transforms.
    for (let l = 0; l < this.model.nlight; l++) {
      if (this.lights[l]) {
        getPosition(this.simulation.light_xpos, l, this.lights[l].position);
        getPosition(this.simulation.light_xdir, l, this.tmpVec);
        this.lights[l].lookAt(this.tmpVec.add(this.lights[l].position));
      }
    }

    // Update tendon transforms.
    let numWraps = 0;
    if (this.mujocoRoot && this.mujocoRoot.cylinders) {
      let mat = new THREE.Matrix4();
      for (let t = 0; t < this.model.ntendon; t++) {
        let startW = this.simulation.ten_wrapadr[t];
        let r = this.model.tendon_width[t];
        for (let w = startW; w < startW + this.simulation.ten_wrapnum[t] - 1; w++) {
          let tendonStart = getPosition(this.simulation.wrap_xpos, w, new THREE.Vector3());
          let tendonEnd = getPosition(this.simulation.wrap_xpos, w + 1, new THREE.Vector3());
          let tendonAvg = new THREE.Vector3().addVectors(tendonStart, tendonEnd).multiplyScalar(0.5);

          let validStart = tendonStart.length() > 0.01;
          let validEnd = tendonEnd.length() > 0.01;

          if (validStart) { this.mujocoRoot.spheres.setMatrixAt(numWraps, mat.compose(tendonStart, new THREE.Quaternion(), new THREE.Vector3(r, r, r))); }
          if (validEnd) { this.mujocoRoot.spheres.setMatrixAt(numWraps + 1, mat.compose(tendonEnd, new THREE.Quaternion(), new THREE.Vector3(r, r, r))); }
          if (validStart && validEnd) {
            mat.compose(tendonAvg, new THREE.Quaternion().setFromUnitVectors(
              new THREE.Vector3(0, 1, 0), tendonEnd.clone().sub(tendonStart).normalize()),
              new THREE.Vector3(r, tendonStart.distanceTo(tendonEnd), r));
            this.mujocoRoot.cylinders.setMatrixAt(numWraps, mat);
            numWraps++;
          }
        }
      }
      this.mujocoRoot.cylinders.count = numWraps;
      this.mujocoRoot.spheres.count = numWraps > 0 ? numWraps + 1 : 0;
      this.mujocoRoot.cylinders.instanceMatrix.needsUpdate = true;
      this.mujocoRoot.spheres.instanceMatrix.needsUpdate = true;
    }
  }

  /** Releases anything awaiting a frame. Called after rendering, so a waiter observes
   *  the physics and poses of the frame just drawn rather than the previous one. The
   *  array is swapped out first: a resolver may synchronously queue another wait, and
   *  appending to the array being iterated would spin forever. */
  _releaseFrameWaiters() {
    if (!this._frameWaiters.length) return;
    const waiters = this._frameWaiters;
    this._frameWaiters = [];
    for (const resolve of waiters) {
      try { resolve(); } catch (e) { console.error('[robospace] frame waiter threw:', e); }
    }
  }

}

setStage('constructing the simulator');
let demo = new RoboSpaceDemo();
window._roboDemo = demo;  // expose for IDE resize handle

/*
 * ANALYTICS ONLY. The queue built up during boot drains here, once the bridge
 * exists and the parent has said HELLO. A direct visitor to
 * demo.robospace.app has no parent, so the queue is dropped when the handshake
 * times out — standalone traffic is deliberately unmeasured in v1.
 */
attachAnalyticsSink((name, params) => demo.parentBridge?.sendAnalytics(name, params) === true);
demo.parentBridge?.onConnected(flushAnalytics);
demo.parentBridge?.onStandalone(dropAnalyticsQueue);

setStage('loading the initial scene');
try {
  await demo.init();
} catch (err) {
  // The module loaded but the engine never became usable — the `first_step`
  // stage in the reporting enum.
  const { reason, stage, error_name } = classifyWasmError(err, 'first_step');
  emitAnalytics('wasm_load_failed', {
    reason,
    stage,
    ms_elapsed: Math.round(performance.now() - _wasmT0),
    browser: browserLabel(),
    error_name,
    _error_message: String((err && err.message) || err || '').slice(0, 500),
    _error_stack: String((err && err.stack) || '').slice(0, 4000),
  });
  throw err;
}

bootDone = true;
setStage('ready');
console.log('[robospace] ready');

// ?debug=scene: the scene health report (utils/sceneHealth.js) in a corner, live.
try {
  if (new URLSearchParams(location.search).get('debug') === 'scene') {
    import(versioned('./utils/sceneHealth.js')).then(({ mountHealthOverlay }) => mountHealthOverlay(demo));
  }
} catch (_) { /* a debug aid must never break the page */ }

// Dev/QA entry point:  await robospaceLoadRobot('stretch_3')
//
// Fetches a robot from mujoco_menagerie and stands it on a checkered floor. It
// runs through writeGeneratedScene(), the same path the scene-generation agent
// uses via ParentBridge → APPLY_SCENE, so checking it by hand exercises the real
// code — including rendering, which the Node test suites cannot cover.
window.robospaceListRobots = () => {
  // Static import would be cleaner, but keeping the manifest out of the initial
  // module graph avoids paying for it on a page load that never loads a robot.
  // These are the curated packs; every Menagerie robot in the Robot picker is also a
  // pinned pack, and load_environment(robot=...) accepts any of their ids.
  return ['franka_panda', 'universal_robots_ur5e', 'stretch_3', 'robotstudio_so101'];
};

// These loaders are driven from the Python editor as often as from the console, and a
// 33-73 MB download reported only to devtools looks like a hang to someone watching
// the output panel. robospaceLog mirrors to both; it is defined by
// initializePythonEnvironment, so fall back to the console before Pyodide is up.
const say = (text, level = 'log') => {
  if (typeof window.robospaceLog === 'function') window.robospaceLog(text, level);
  else if (level === 'error') console.error(text);
  else if (level === 'warn') console.warn(text);
  else console.log(text);
};

window.robospaceLoadRobot = async (packId = 'franka_panda') => {
  const { writeGeneratedScene, defaultRobotScene } = await import(versioned('./utils/sceneWriter.js'));
  const { ROBOT_MANIFESTS } = await import(versioned('./utils/robotPacks.js'));
  const { packMarkerFile } = await import(versioned('./utils/environmentUI.js'));

  // Own-property lookup, matching ensureRobotPack: a bare index resolves
  // "__proto__" to a truthy object that slips past this guard and then fails
  // further in with an unhelpful error.
  const manifest = Object.prototype.hasOwnProperty.call(ROBOT_MANIFESTS, packId)
    ? ROBOT_MANIFESTS[packId]
    : null;
  if (!manifest) {
    say(`Unknown robot "${packId}". Try one of: ${Object.keys(ROBOT_MANIFESTS).join(', ')}`, 'error');
    return null;
  }
  say(`Loading ${packId}: ${manifest.files.length} files, ${(manifest.totalBytes / 1048576).toFixed(1)} MB (cached after the first run)`);

  let lastLogged = 0;
  const started = performance.now();
  try {
    const result = await writeGeneratedScene(demo, {
      sceneName: `${packId}_dev`,
      robotPack: packId,
      files: [
        { path: 'scene.xml', content: defaultRobotScene(manifest.entry, `${packId} dev scene`) },
        // Tells the Environment picker this scene is the library robot alone, so
        // load_environment() can place it in a room (environmentUI.describeScene).
        packMarkerFile(packId),
      ],
      onProgress: ({ done, total, bytes, totalBytes }) => {
        if (bytes - lastLogged < totalBytes / 5 && done !== total) return;
        lastLogged = bytes;
        say(`  ${done}/${total} files, ${(bytes / 1048576).toFixed(1)}/${(totalBytes / 1048576).toFixed(1)} MB`);
      },
    });
    say(`Loaded in ${((performance.now() - started) / 1000).toFixed(1)}s`);
    for (const p of result.patched) {
      say(`  patched ${p.path}: ${p.notes.join('; ')}`, 'warn');
    }
    say(`  settled ${result.settled.steps} steps (${result.settled.seconds.toFixed(2)}s)${result.settled.atRest ? ' — at rest' : ' — still moving when the budget ran out'}`);
    say(`  nq=${result.modelStats.nq} nv=${result.modelStats.nv} nu=${result.modelStats.nu}`);
    say(`  actuators: ${result.modelStats.actuatorNames.join(', ')}`);
    return result;
  } catch (err) {
    say(`Failed to load ${packId}: ${err.message}`, 'error');
    if (err.code === 'MJCF_COMPILE_ERROR' && !err.mujocoDiagnostic) {
      say('  (MuJoCo gave no diagnostic — see compileModel() in mujocoUtils.js for why)', 'error');
    }
    throw err;
  }
};

// ─── Meta-World ─────────────────────────────────────────────────────────────
//
// Meta-World scenes are loaded differently from menagerie robots and controlled
// differently once loaded, and both differences are load-bearing.
//
// Loading: a menagerie pack ships a robot that gets <include>d into a generated
// scene.xml standing it on a floor. sawyer_drawer.xml is already a complete
// model with its own <worldbody>, so including it would nest <worldbody> inside
// <worldbody> and fail to compile. entryXmlPath points the compile at the pack's
// own entry instead, which is what that parameter is for.
//
// Controlling: the Sawyer has NO arm actuators -- nu=2, both gripper. The arm is
// moved by a mocap body welded to the hand, and Meta-World patches that weld at
// runtime in Python (reset_mocap_welds), which nothing in the MJCF hints at.
// Skip the patch and there is no error: the compiler's auto-computed relpose and
// default torquescale 1 leave the hand sagging ~19 cm below the mocap target,
// tracking it loosely, which reads as a broken policy.
//
// With the patch, the default build (MuJoCo 3.14.0) settles to within 1.5e-4 of
// the inference board and holds a ~2.6 mm offset while driving: the board runs
// MuJoCo 3.3.0 (pinned by metaworld), so that gap is the version bump, not the
// browser. (The 4.17e-7 once quoted here was the legacy 3.3.2 build.) Against
// native MuJoCo 3.14.0 itself, test/physics-parity.test.mjs measures the robot's
// dofs agreeing to 6e-11 or better over 2 s. See test/metaworld-parity.test.mjs
// and vla_model/docs/metaworld.md.

const MW_WELD_EQ_DATA = [0, 0, 0, 0, 0, 0, -1, 0, 0, 0, 5.0];
const MW_HAND_INIT = [0, 0.6, 0.2];
const MW_MOCAP_QUAT = [1, 0, 1, 0];
const MW_SETTLE_ITERS = 50;
const MW_FRAME_SKIP = 5;
const MW_ACTION_SCALE = 1 / 100;

// Per-task mocap bounds. SawyerXYZEnv's class defaults are [-0.2,0.5,0.06]..
// [0.2,0.7,0.6], but drawer-open overrides them; read the task's own values.
const MW_BOUNDS = { low: [-0.5, 0.4, 0.05], high: [0.5, 1.0, 0.5] };

let mwBodies = null;   // { hand, rightclaw, leftclaw } index cache, per model

async function mwBodyIndices() {
  if (mwBodies && mwBodies.model === demo.model) return mwBodies;
  const { readNames } = await import(versioned('./mujocoUtils.js'));
  const names = readNames(demo.model, demo.model.name_bodyadr, demo.model.nbody, 'body');
  const need = ['hand', 'rightclaw', 'leftclaw'];
  const missing = need.filter((n) => names.indexOf(n) < 0);
  if (missing.length) throw new Error(`not a Meta-World scene: no body ${missing.join(', ')}`);
  mwBodies = { model: demo.model, hand: names.indexOf('hand'),
               rightclaw: names.indexOf('rightclaw'), leftclaw: names.indexOf('leftclaw') };
  return mwBodies;
}

function mwPatchWeld() {
  const m = demo.model;
  if (!m.neq) throw new Error('scene has no equality constraint; the mocap weld is missing');
  const stride = m.eq_data.length / m.neq;
  let patched = 0;
  for (let i = 0; i < m.neq; i++) {
    if (m.eq_type[i] !== 1) continue;                        // mjEQ_WELD
    for (let k = 0; k < stride; k++) m.eq_data[i * stride + k] = MW_WELD_EQ_DATA[k] ?? 0;
    patched++;
  }
  return patched;
}

// Per-task reset_model(). _reset_hand alone is NOT a reset: each task also
// places the drawer, places the *visible* goal marker, and sets the drawer's
// starting position. Skipping that is why a first version could not open the
// drawer -- the policy could see a goal marker sitting wherever the MJCF left
// it, and drawer-close started with the drawer already shut, so there was
// nothing to close.
//
// Numbers read off the board (metaworld/envs/sawyer_drawer_{open,close}_v3.py):
//   both:   body("drawer").pos = [x, 0.9, 0],  x ~ U(-0.1, 0.1)
//   open:   site("goal").pos = drawer + [0, -0.16 - 0.20, 0.09],  slide  0.00
//   close:  site("goal").pos = drawer + [0, -0.16,        0.09],  slide -0.15
// Note maxDist differs between them: 0.20 for open, 0.15 for close.
const MW_TASK_RESET = {
  19: { goalOffsetY: -0.36, slide: 0.0 },     // "Open a drawer"
  18: { goalOffsetY: -0.16, slide: -0.15 },   // "Push and close a drawer"
};

function mwNameIndex(kind, adrArray, count, name) {
  const { readNames } = mwNamesCache;
  return readNames(demo.model, adrArray, count, kind).indexOf(name);
}
let mwNamesCache = {};

window.robospaceMetaworldReset = async (taskId = 19, drawerX = null) => {
  const sim = demo.simulation, m = demo.model;
  const cfg = MW_TASK_RESET[taskId];
  if (!cfg) throw new Error(`no reset for task ${taskId}; have ${Object.keys(MW_TASK_RESET)}`);
  if (!mwNamesCache.readNames) {
    mwNamesCache = await import(versioned('./mujocoUtils.js'));
  }
  const { readNames } = mwNamesCache;
  const bodies = readNames(m, m.name_bodyadr, m.nbody, 'body');
  const sites  = readNames(m, m.name_siteadr, m.nsite, 'site');
  const joints = readNames(m, m.name_jntadr, m.njnt, 'joint');
  const bi = bodies.indexOf('drawer'), si = sites.indexOf('goal'), ji = joints.indexOf('goal_slidey');
  if (bi < 0 || si < 0 || ji < 0) {
    throw new Error(`not a Meta-World drawer scene (drawer=${bi} goal=${si} goal_slidey=${ji})`);
  }

  const welds = mwPatchWeld();

  // Place the drawer, then the goal marker relative to it. The marker is not
  // decoration: it is rendered into the frame the policy consumes, and it is
  // how the policy knows where "open" means.
  const x = drawerX === null ? (Math.random() * 0.2 - 0.1) : Number(drawerX);
  m.body_pos[bi * 3] = x; m.body_pos[bi * 3 + 1] = 0.9; m.body_pos[bi * 3 + 2] = 0;
  m.site_pos[si * 3] = x;
  m.site_pos[si * 3 + 1] = 0.9 + cfg.goalOffsetY;
  m.site_pos[si * 3 + 2] = 0.09;

  for (let i = 0; i < m.nq; i++) sim.qpos[i] = 0;
  for (let i = 0; i < m.nv; i++) sim.qvel[i] = 0;
  sim.qpos[m.jnt_qposadr[ji]] = cfg.slide;      // open tasks start shut, close tasks start open
  sim.forward();

  for (let i = 0; i < MW_SETTLE_ITERS; i++) {
    for (let k = 0; k < 3; k++) sim.mocap_pos[k] = MW_HAND_INIT[k];
    for (let k = 0; k < 4; k++) sim.mocap_quat[k] = MW_MOCAP_QUAT[k];
    sim.ctrl[0] = -1; sim.ctrl[1] = 1;
    for (let k = 0; k < MW_FRAME_SKIP; k++) sim.step();
  }
  // _reset_hand steps the drawer joint too; restore it so the settle cannot
  // drift the starting position the task depends on.
  sim.qpos[m.jnt_qposadr[ji]] = cfg.slide;
  sim.forward();

  demo.simClock?.advance(MW_SETTLE_ITERS * MW_FRAME_SKIP, m.getOptions?.().timestep ?? 0);
  return { welds, task: taskId, drawerX: x, slide: cfg.slide,
           state: await window.robospaceMetaworldState() };
};

// Did the task succeed? Reported every step, because Meta-World's success is a
// MOMENTARY condition -- in the scripted demos it holds for roughly one frame in
// 88, at the very end of the motion -- so a check only at the end misses it.
//
// The board scores this from the environment's own predicate, which needs the
// reward code. Here it is read off the drawer joint instead, with thresholds
// calibrated against that predicate over 12 scripted episodes:
//
//   task 19 open:   env says success at goal_slidey <= -0.1639, still fails at -0.1598
//   task 18 close:  env says success at goal_slidey >= -0.0310, still fails at -0.0321
//
// So these thresholds sit in the gap and reproduce the env's verdict on every
// one of those episodes. They are a calibration, not the env's formula, and the
// authority remains bench/e2e_metaworld.py on the board.
const MW_SUCCESS = {
  19: (slide) => slide <= -0.162,
  18: (slide) => slide >= -0.0315,
};

window.robospaceMetaworldSuccess = async (taskId) => {
  const m = demo.model;
  if (!mwNamesCache.readNames) mwNamesCache = await import(versioned('./mujocoUtils.js'));
  const joints = mwNamesCache.readNames(m, m.name_jntadr, m.njnt, 'joint');
  const ji = joints.indexOf('goal_slidey');
  if (ji < 0) return { ok: false, slide: null, reason: 'no goal_slidey joint in this scene' };
  const slide = demo.simulation.qpos[m.jnt_qposadr[ji]];
  const test = MW_SUCCESS[taskId];
  return { ok: test ? test(slide) : false, slide,
           reason: test ? '' : `no success criterion for task ${taskId}` };
};

// Recovery: walk the arm back to the home pose without touching anything else.
//
// Distinct from robospaceMetaworldReset, and the difference is the point. A
// reset zeroes qpos, which teleports the drawer shut and throws away whatever
// progress the episode made. This only re-pins the mocap body and lets the weld
// drag the arm home; every object keeps its position. So a policy that has
// wedged its gripper, driven the hand into the table, or backed itself into a
// pose it never saw in training gets a fresh approach at the *current* state of
// the task rather than a new episode.
//
// Fewer settle iterations than a reset because the arm is already nearby --
// this is a correction, not a cold start, and 50 iterations of 5 steps would be
// a visible pause.
window.robospaceMetaworldRehome = async (iters = 20) => {
  const sim = demo.simulation, m = demo.model;
  const before = await window.robospaceMetaworldState();
  for (let i = 0; i < iters; i++) {
    for (let k = 0; k < 3; k++) sim.mocap_pos[k] = MW_HAND_INIT[k];
    for (let k = 0; k < 4; k++) sim.mocap_quat[k] = MW_MOCAP_QUAT[k];
    sim.ctrl[0] = -1; sim.ctrl[1] = 1;          // open the gripper on the way back
    for (let k = 0; k < MW_FRAME_SKIP; k++) sim.step();
  }
  demo.simClock?.advance(iters * MW_FRAME_SKIP, m.getOptions?.().timestep ?? 0);
  const after = await window.robospaceMetaworldState();
  return { before, after, iters };
};

// A scalar the loop can watch to tell "working on it" from "wedged". Hand
// position alone is not enough: a policy pressing the drawer shut moves the hand
// very little while making real progress, so the task joint has to count too.
window.robospaceMetaworldProgress = async () => {
  const m = demo.model;
  if (!mwNamesCache.readNames) mwNamesCache = await import(versioned('./mujocoUtils.js'));
  const joints = mwNamesCache.readNames(m, m.name_jntadr, m.njnt, 'joint');
  const ji = joints.indexOf('goal_slidey');
  const st = await window.robospaceMetaworldState();
  return { hand: st.slice(0, 3), grip: st[3],
           task: ji >= 0 ? demo.simulation.qpos[m.jnt_qposadr[ji]] : 0 };
};

// [hand.x, hand.y, hand.z, gripper_distance_apart] -- the 4-D vector the policy
// consumes. These are BODIES: there is no site named "hand", and the gap is read
// from the claw bodies, not the fingertip sites.
window.robospaceMetaworldState = async () => {
  const { hand, rightclaw, leftclaw } = await mwBodyIndices();
  const x = demo.simulation.xpos;
  const at = (i) => [x[i * 3], x[i * 3 + 1], x[i * 3 + 2]];
  const r = at(rightclaw), l = at(leftclaw);
  const gap = Math.hypot(r[0] - l[0], r[1] - l[1], r[2] - l[2]) / 0.1;
  return [...at(hand), Math.min(1, Math.max(0, gap))];
};

// One policy action: metaworld set_xyz_action + do_simulation, verbatim.
// The clip is not optional -- recorded actions reach 4.62 on a channel bounded
// at 1, and without it z overshoots by 462x.
// Four positional numbers, not an array: Pyodide hands a Python list across as a
// PyProxy that this side cannot destructure or Array.from reliably -- the same
// trap set_control() documents.
window.robospaceMetaworldAct = (ax, ay, az, agrip) => {
  const a = [ax, ay, az, agrip].map(Number);
  if (a.some((v) => !Number.isFinite(v))) {
    throw new Error(`action must be 4 finite numbers, got [${[ax, ay, az, agrip]}]`);
  }
  const sim = demo.simulation;
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  for (let i = 0; i < 3; i++) {
    sim.mocap_pos[i] = clamp(sim.mocap_pos[i] + clamp(a[i], -1, 1) * MW_ACTION_SCALE,
                             MW_BOUNDS.low[i], MW_BOUNDS.high[i]);
  }
  sim.ctrl[0] = a[3];
  sim.ctrl[1] = -a[3];
  for (let k = 0; k < MW_FRAME_SKIP; k++) sim.step();
  demo.simClock?.advance(MW_FRAME_SKIP, demo.model.getOptions?.().timestep ?? 0);
};

// Reduce a captured frame to an 8x8 luma grid, so the Python side can compare
// what this renderer produced against what the inference board produced without
// shipping an image or an image library. Catches the failures that matter -- a
// wrong camera, a scene rendering unlit, materials lost with their textures --
// while being indifferent to anti-aliasing and shading detail.
window.robospaceLumaSignature = async (dataUrl, grid = 8) => {
  const img = new Image();
  await new Promise((res, rej) => {
    img.onload = res;
    img.onerror = () => rej(new Error('could not decode the captured frame'));
    img.src = dataUrl;
  });
  const c = document.createElement('canvas');
  c.width = grid; c.height = grid;
  const ctx = c.getContext('2d', { willReadFrequently: true });
  // drawImage does the box filter for us, which is exactly the downsample the
  // board-side signature uses (reshape to 8x8 tiles and take the mean).
  ctx.drawImage(img, 0, 0, grid, grid);
  const { data } = ctx.getImageData(0, 0, grid, grid);
  const out = [];
  for (let i = 0; i < grid * grid; i++) {
    out.push((data[i * 4] + data[i * 4 + 1] + data[i * 4 + 2]) / 3);
  }
  return out;
};

// What MuJoCo's rasteriser clears the Meta-World frame to, read off the board's
// corner4 render. three.js has no equivalent default, so it has to be stated.
const MUJOCO_CLEAR_COLOR = new THREE.Color(127 / 255, 126 / 255, 122 / 255);

// What is actually lighting and clearing the scene, for comparing a browser
// capture against the board's MuJoCo render. Reported rather than inferred,
// because the two terms with no three.js equivalent -- MuJoCo's camera-attached
// headlight and its flat clear colour -- are exactly the ones a scene pack can
// silently lose, and an aggregate luma difference cannot tell you which.
window.robospaceVisualInfo = () => {
  const m = demo.model;
  if (!m) return null;
  let headlight;
  try {
    const h = m.vis.headlight;
    headlight = {
      active: Number(h.active),
      ambient: [h.ambient[0], h.ambient[1], h.ambient[2]],
      diffuse: [h.diffuse[0], h.diffuse[1], h.diffuse[2]],
      specular: [h.specular[0], h.specular[1], h.specular[2]],
    };
  } catch (err) {
    // m.vis is an embind handle; a build that does not expose it throws here
    // rather than returning undefined, and that is itself the finding.
    headlight = { error: String((err && err.message) || err) };
  }
  const lights = [];
  for (let i = 0; i < (m.nlight || 0); i++) {
    lights.push({
      diffuse: [m.light_diffuse[i * 3], m.light_diffuse[i * 3 + 1], m.light_diffuse[i * 3 + 2]],
      directional: m.light_directional ? Number(m.light_directional[i]) : null,
    });
  }
  const bg = demo.scene && demo.scene.background;
  return { headlight, nlight: m.nlight || 0, lights,
           background: bg ? [bg.r, bg.g, bg.b] : null };
};

// corner4's MJCF orientation leaves MuJoCo's raw render upside down, and the
// board corrects it with [::-1, ::-1] before the policy or the training data
// ever sees a frame (vla/metaworld.py FLIP, applied in render_frame). three.js
// reproduces that same camera faithfully, and captureImage's vertical flip only
// undoes WebGL's bottom-to-top framebuffer order -- it does not undo the
// camera's roll. So a browser capture arrives 180 degrees off from every frame
// this checkpoint was trained on.
//
// Measured against the board's 8x8 luma grid: 56.0 as-is versus 25.9 under
// rot180, with every other orientation of the dihedral group at 30.5 or worse
// (rot90 38.9, rot270 50.1, fliplr 48.6, flipud 41.4, transpose 30.5). A
// comment in pythonIntegration.js previously asserted that captureImage
// "returns the view already upright". It does not, and that assumption is what
// made the renderer check fail while every other link measured clean.
window.robospaceRotate180 = async (dataUrl) => {
  const img = new Image();
  await new Promise((res, rej) => {
    img.onload = res;
    img.onerror = () => rej(new Error('could not decode the captured frame'));
    img.src = dataUrl;
  });
  const c = document.createElement('canvas');
  c.width = img.width;
  c.height = img.height;
  const ctx = c.getContext('2d');
  // Rotate about the centre rather than scaling by -1 on both axes: equivalent
  // here, and it stays correct if the frame is ever non-square.
  ctx.translate(c.width / 2, c.height / 2);
  ctx.rotate(Math.PI);
  ctx.drawImage(img, -c.width / 2, -c.height / 2);
  return c.toDataURL('image/jpeg', 0.85);
};

window.robospaceLoadMetaworld = async (packId = 'metaworld_drawer') => {
  const { writeGeneratedScene } = await import(versioned('./utils/sceneWriter.js'));
  const { ROBOT_MANIFESTS } = await import(versioned('./utils/robotPacks.js'));
  const manifest = Object.prototype.hasOwnProperty.call(ROBOT_MANIFESTS, packId)
    ? ROBOT_MANIFESTS[packId] : null;
  if (!manifest || !manifest.entry) {
    say(`Unknown Meta-World pack "${packId}".`, 'error');
    return null;
  }
  say(`Loading ${packId}: ${manifest.files.length} files, ${(manifest.totalBytes / 1048576).toFixed(1)} MB`);
  const started = performance.now();
  const result = await writeGeneratedScene(demo, {
    sceneName: packId,
    robotPack: packId,
    files: [],
    entryXmlPath: manifest.entry,       // the pack entry IS the scene
  });
  for (const p of result.patched) say(`  patched ${p.path}: ${p.notes.join('; ')}`, 'warn');
  // MuJoCo's offscreen renderer clears to a flat grey; this app defaults to a
  // dark blue. The policy is shown the capture, not the viewport, so that
  // difference is distribution shift rather than decoration. Measured on the
  // board's own corner4 frame: the background is 27.3% of the pixels, and
  // recolouring it to this app's blue moves the 8x8 luma signature by mean 16.7
  // and worst 61.3 of 255 -- against metaworld_selftest()'s 25.0 threshold, on
  // its own most of the budget. The value is the board's measured clear colour,
  // uniform to std 2.16 over the top-right 80x80 block of that frame.
  //
  // Set here rather than globally so every other scene keeps its own look, and
  // restored by loadSceneFromURL on the next load.
  demo.scene.background = MUJOCO_CLEAR_COLOR.clone();
  if (demo.scene.fog) demo.scene.fog.color.copy(MUJOCO_CLEAR_COLOR);
  const reset = await window.robospaceMetaworldReset(19);
  const st = reset.state.map((v) => v.toFixed(4)).join(', ');
  say(`Loaded in ${((performance.now() - started) / 1000).toFixed(1)}s — weld patched (${reset.welds}), hand at [${st}]`);
  return { ...result, tasks: manifest.tasks || [], state: reset.state };
};

// Author a whole scene, rather than standing a robot on the default floor:
//   await robospaceLoadScene('<mujoco>…</mujoco>', 'franka_panda', 'pick')
//
// Positional arguments on purpose — Pyodide wraps a Python dict as a PyProxy that
// this side cannot destructure, the same trap set_control() documents.
//
// Same writeGeneratedScene path as robospaceLoadRobot and APPLY_SCENE, so a scene
// built here behaves exactly like one the agent produces.
window.robospaceLoadScene = async (xml, robotPack = null, sceneName = 'python_scene') => {
  if (typeof xml !== 'string' || !xml.trim()) throw new Error('load_scene needs the scene XML as a string.');
  const pack = robotPack || null;      // Python None arrives as '' or undefined
  const { writeGeneratedScene } = await import(versioned('./utils/sceneWriter.js'));

  // <include> must be the FIRST element. applyHomePose writes the leading
  // qpos/ctrl slots, and those only belong to the robot if its bodies were
  // created first. Get this wrong and the home pose is silently applied to
  // whatever the scene declared instead — no error, just a robot in a strange
  // pose and a cube that teleports.
  if (pack) {
    const body = xml.replace(/<!--[\s\S]*?-->/g, '');
    const open = body.indexOf('<mujoco');
    const after = open < 0 ? '' : body.slice(body.indexOf('>', open) + 1);
    const first = /<\s*([A-Za-z_][\w.-]*)/.exec(after);
    if (first && first[1] !== 'include') {
      say(`<include> should be the first element inside <mujoco>, but found <${first[1]}>. `
        + "The robot's home pose may be applied to the wrong joints.", 'warn');
    }
  }

  let lastLogged = 0;
  const started = performance.now();
  try {
    const result = await writeGeneratedScene(demo, {
      sceneName,
      robotPack: pack,
      files: [{ path: 'scene.xml', content: xml }],
      onProgress: ({ done, total, bytes, totalBytes }) => {
        if (bytes - lastLogged < totalBytes / 5 && done !== total) return;
        lastLogged = bytes;
        say(`  ${done}/${total} files, ${(bytes / 1048576).toFixed(1)}/${(totalBytes / 1048576).toFixed(1)} MB`);
      },
    });
    say(`Scene "${sceneName}" loaded in ${((performance.now() - started) / 1000).toFixed(1)}s`);
    for (const p of result.patched) say(`  patched ${p.path}: ${p.notes.join('; ')}`, 'warn');
    return result;
  } catch (err) {
    say(`Failed to load scene "${sceneName}": ${err.message}`, 'error');
    throw err;
  }
};
