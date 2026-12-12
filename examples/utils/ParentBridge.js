// examples/utils/ParentBridge.js
//
// Bridges this standalone simulator to a parent window (e.g. the robospace-nextjs
// dashboard) over postMessage. When loaded directly at demo.robospace.app with no
// parent, the bridge waits 1500 ms for a HELLO; if none arrives, it stays dormant
// and the simulator continues using its existing localStorage-based persistence.
//
// Protocol envelope: { source: "robospace", v: 1, type, id, payload }
//   Parent → child: HELLO, LOAD_PROJECT, NEW_PROJECT, REQUEST_SNAPSHOT, PING,
//                   APPLY_SCENE, READ_SCENE
//
// Most traffic is parent→child request/response. VLA_ACT inverts that: the child
// asks the parent to run a vision-language-action inference, because the parent
// is same-origin with the API route that holds the server token. See request().
//   Child  → parent: READY, LOAD_PROJECT_OK, SNAPSHOT, DIRTY, THUMBNAIL, ERROR, PONG,
//                    SCENE_OK, SCENE_TEXT, SCENE_PROGRESS

import { resolveEntryXmlPath, snapshotSceneDir, assertSafePackId, safeRelativePath } from './safePath.js';
import { fetchBytesWithRetry } from './fetchRetry.js';
import { validateBlockProgram } from './blockProgram.js';
import { freshEditorState } from './starterProgram.js';
import { normalizeLabTarget } from './labTargetMarker.js';
import { entryForStagePath } from './stageScene.js';
import { trueState } from './motionRunner.js';

// 'environments': the simulator can place the loaded robot in a room (Environment
// dropdown, Python load_environment). The room and robot persist through the
// ordinary snapshot: the composed scene's files are inlined and robospace_env.json
// beside them records which room and which robot.
/** A pack's own pin. Most share MENAGERIE_COMMIT; a few newer robots pin later. */
const packCommitOf = (robotPacks, id) => (typeof robotPacks.packCommit === 'function'
  ? robotPacks.packCommit(id)
  : robotPacks.MENAGERIE_COMMIT);

const READY_CAPABILITIES = ['snapshot', 'thumbnail', 'sim_state', 'vla', 'editor_state', 'block_program', 'lab_target', 'lab_path', 'lab_ui', 'environments'];

const PROTOCOL_VERSION = 1;
const HELLO_TIMEOUT_MS = 1500;
const DIRTY_DEBOUNCE_MS = 750;
const THUMBNAIL_W = 320;
const THUMBNAIL_H = 200;

// A cold Stretch 3 fetch fires onProgress ~97 times in a few seconds. Every one
// is a structured clone across an origin boundary, so coalesce them; the last
// file always reports regardless, so the bar still finishes at 100%.
const PROGRESS_THROTTLE_MS = 120;
// Inference is ~0.6s on the NPU, but the request also queues behind other users
// and crosses a tunnel, so allow generous headroom before giving up.
const REQUEST_TIMEOUT_MS = 20000;

// Parent origins we trust. The first allowed origin we see in a HELLO becomes
// the locked-in counterparty for the rest of the session.
//
// This allowlist is the ENTIRE framing control. The demo is served from GitHub
// Pages, so there is no way to send X-Frame-Options or frame-ancestors, and any
// page on the internet can put demo.robospace.app in an iframe. Whatever gets past
// this check can drive APPLY_SCENE, READ_SCENE and REQUEST_SNAPSHOT — i.e. read the
// user's scene files and Python script straight out of MEMFS, and write new ones.
//
// It previously contained /^https:\/\/.*\.vercel\.app$/, which is not a restriction:
// anyone can deploy to a *.vercel.app subdomain for free. localhost and 127.0.0.1
// were also live in production, which a malicious local process could use.
const PRODUCTION_HOST = 'demo.robospace.app';

const PARENT_ORIGIN_ALLOWLIST = [
  'https://app.robospace.app',
  'https://robospace.app',
];

// Dev/preview origins, permitted only when this page is NOT the production deploy.
//
// The private-network entries are for running the app on `next dev`'s Network URL
// rather than localhost — testing on a phone, or just using the LAN address the
// dev server prints. They are deliberately pinned to the RFC1918 ranges
// (10/8, 172.16/12, 192.168/16) and NOT written as a general
// /^http:\/\/\d+\.\d+\.\d+\.\d+:\d+$/, which would trust any *public* IP — i.e.
// any page a stranger can host. Same trust level as localhost, same dev-only gate.
const DEV_ORIGIN_ALLOWLIST = [
  /^http:\/\/localhost:\d+$/,
  /^http:\/\/127\.0\.0\.1:\d+$/,
  /^http:\/\/10(?:\.\d{1,3}){3}:\d+$/,
  /^http:\/\/192\.168(?:\.\d{1,3}){2}:\d+$/,
  /^http:\/\/172\.(?:1[6-9]|2\d|3[01])(?:\.\d{1,3}){2}:\d+$/,
];

// Preview deploys, which have an unpredictable origin. These are NOT a trust
// decision on their own: a vercel.app subdomain is free to register, so this
// pattern matches a stranger's deploy exactly as well as ours. Membership here
// only means "may present a nonce" — originAllowed() refuses these unless the
// HELLO echoes the bridgeNonce from our own URL, which only the page that framed
// us can know. That is precisely the trade expectedNonce() was introduced to
// make, and keeping the wildcard in DEV_ORIGIN_ALLOWLIST quietly un-made it:
// a page carrying no nonce fell through to the origin check alone.
const NONCE_REQUIRED_ORIGIN_ALLOWLIST = [
  /^https:\/\/[a-z0-9-]+\.vercel\.app$/,
];

function isProductionDeploy() {
  try {
    return window.location.hostname === PRODUCTION_HOST;
  } catch (_) {
    return true;   // fail closed
  }
}

function originAllowed(origin, nonceVerified = false) {
  const test = (entry) => (typeof entry === 'string' ? entry === origin : entry.test(origin));
  if (PARENT_ORIGIN_ALLOWLIST.some(test)) return true;
  if (isProductionDeploy()) return false;
  if (DEV_ORIGIN_ALLOWLIST.some(test)) return true;
  // Free-to-register origins: allowed only on proof the parent framed this page.
  return nonceVerified && NONCE_REQUIRED_ORIGIN_ALLOWLIST.some(test);
}

/**
 * Reads the nonce this page was framed with, if any.
 *
 * A Vercel preview deploy has an unpredictable origin, so it cannot be allowlisted
 * without a wildcard — and the wildcard is what made this exploitable. Instead the
 * parent generates a random nonce, puts it in the iframe URL it builds, and echoes
 * it in HELLO. Only a parent that could set this page's own URL knows it, which is
 * exactly the property we need: a stranger who frames us cannot guess it.
 *
 * When the page carries no nonce (direct visit, or an older parent), the origin
 * allowlist alone decides — so this strengthens preview deploys without breaking
 * the production origins above.
 */
function expectedNonce() {
  try {
    return new URLSearchParams(window.location.search).get('bridgeNonce');
  } catch (_) {
    return null;
  }
}

function uint8ToBase64(bytes) {
  let binary = '';
  const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) {
    binary += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk));
  }
  return btoa(binary);
}

function base64ToUint8(b64) {
  const binary = atob(b64);
  const bytes = new Uint8Array(binary.length);
  for (let i = 0; i < binary.length; i++) bytes[i] = binary.charCodeAt(i);
  return bytes;
}

function isTextFile(path) {
  return /\.(xml|txt|json)$/i.test(path);
}

export class ParentBridge {
  /**
   * @param {RoboSpaceDemo} demo
   * @param {object} [opts]
   * @param {(specifier: string) => string} [opts.versioned]
   *   main.js's cache-buster. The agent modules (sceneWriter → robotPacks →
   *   robotManifests) are imported lazily so a page that never runs the agent
   *   does not pay for them, and lazy imports need the ?v=N or they serve stale.
   */
  constructor(demo, opts = {}) {
    this.demo = demo;
    this.standalone = false;
    this.parentOrigin = null;
    this.projectId = null;
    this.labUiActive = false;
    this.suppressCameraReset = false;
    this._dirtyTimer = null;
    this._handlers = new Map();
    this._versioned = opts.versioned || ((s) => s);

    // The robot pack backing the current scene, once one has been written:
    // { id, commit, sceneDir, paths }. `paths` is what keeps a snapshot small —
    // see serializeSnapshot.
    this.robotPack = null;
    // Which pack was written into each Menagerie folder this session. main.js
    // reloads an already-written robot straight from MEMFS without coming through
    // here, so robotPack can name the previous robot; a snapshot of the current one
    // must not reference that. MEMFS starts empty on every page load, so every
    // folder a scene can come from is recorded here first.
    this._packsByDir = new Map();
    // The same, by Menagerie path. A maker folder can hold two packs (Panda's arm and
    // its gripper are both franka_emika_panda/), so the folder alone can name the
    // wrong one; a save looks here first.
    this._packsByPath = new Map();

    // In-flight scene work. Both kinds must be single-flight, but they want opposite
    // treatment on collision — see _handleApplyScene and the LOAD_PROJECT case.
    this._applyInFlight = false;
    this._loadInFlight = null;

    // Defensive: read projectId from query string so DIRTY events emitted
    // before a LOAD_PROJECT can still be tagged correctly.
    try {
      const params = new URLSearchParams(window.location.search);
      const qp = params.get('projectId');
      if (qp) this.projectId = qp;
    } catch (_) {}

    // Fired once the handshake completes / times out. Analytics uses these to
    // drain or drop its queue: events are emitted at module top level, long
    // before this object exists, so something has to tell it when the wire is
    // live. See utils/analytics.js.
    this._onConnectedCbs = [];
    this._onStandaloneCbs = [];
    /** @type {Map<string, {resolve: Function, reject: Function, timer: number}>} */
    this._pending = new Map();

    this._onMessage = this._onMessage.bind(this);
    window.addEventListener('message', this._onMessage);

    this._helloTimer = setTimeout(() => {
      if (!this.parentOrigin) {
        this.standalone = true;
        this._fire(this._onStandaloneCbs);
        if (window.parent === window) return;
      }
    }, HELLO_TIMEOUT_MS);
  }

  // ─── postMessage I/O ──────────────────────────────────────────────────

  _send(type, payload, replyToId) {
    if (!this.parentOrigin) return;
    const msg = {
      source: 'robospace',
      v: PROTOCOL_VERSION,
      type,
      id: replyToId || `m_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 8)}`,
      payload: payload || {},
    };
    try {
      window.parent.postMessage(msg, this.parentOrigin);
    } catch (e) {
      console.warn('[ParentBridge] postMessage failed:', e);
    }
  }

  /**
   * Ask the parent for something and await its reply.
   *
   * This is the mirror image of the parent→child flow in simBridge.js: we mint
   * an id, park a promise against it, and the parent echoes that id back on
   * `<TYPE>_RESULT` or `<TYPE>_ERROR`.
   *
   * It exists because the child cannot hold a server credential — anything
   * shipped to the browser from GitHub Pages is public — so network calls that
   * need one are delegated to the parent, which is same-origin with its own API
   * routes.
   *
   * @param {string} type
   * @param {object} payload
   * @param {number} [timeoutMs]
   * @returns {Promise<object>}
   */
  request(type, payload, timeoutMs = REQUEST_TIMEOUT_MS) {
    if (!this.parentOrigin) {
      return Promise.reject(new Error(
        'Not connected to a parent window. This feature needs the simulator to be ' +
        'embedded in the RoboSpace app.'));
    }
    const id = `r_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 8)}`;
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        this._pending.delete(id);
        reject(new Error(`${type} timed out after ${timeoutMs} ms`));
      }, timeoutMs);
      this._pending.set(id, { resolve, reject, timer });
      this._send(type, payload, id);
    });
  }

  /** Reject every in-flight request. Called on Stop so a pending fetch cannot
   *  resume a loop the user has already halted. */
  cancelRequests(reason = 'cancelled') {
    for (const [, p] of this._pending) {
      clearTimeout(p.timer);
      p.reject(new Error(reason));
    }
    this._pending.clear();
  }

  /** @param {() => void} cb */
  onConnected(cb) {
    if (this.parentOrigin) { cb(); return; }
    this._onConnectedCbs.push(cb);
  }

  /** @param {() => void} cb */
  onStandalone(cb) {
    if (this.standalone) { cb(); return; }
    this._onStandaloneCbs.push(cb);
  }

  _fire(list) {
    for (const cb of list.splice(0)) {
      try { cb(); } catch (e) { console.warn('[ParentBridge] callback threw:', e); }
    }
  }

  /**
   * Relay one analytics event to the parent, which owns the GA4 tag.
   *
   * @returns {boolean} false when there is no parent yet, so the caller can keep
   *          the event queued rather than losing it.
   */
  sendAnalytics(name, params) {
    if (!this.parentOrigin) return false;
    this._send('ANALYTICS_EVENT', { name, params: params || {} });
    return true;
  }

  _onMessage(event) {
    const data = event.data;
    if (!data || data.source !== 'robospace' || typeof data.type !== 'string') return;

    // Only our embedder may speak to us. Without this, any same-origin-allowlisted
    // window — an opener, or another frame in the same tab — could impersonate the
    // parent, since event.origin says nothing about which window sent the message.
    if (event.source !== window.parent) return;

    if (!this.parentOrigin) {
      if (data.type !== 'HELLO') return;
      // Resolve the nonce first: for a free-to-register preview origin it is not
      // an extra check on top of the allowlist, it IS the check. See expectedNonce().
      const nonce = expectedNonce();
      const nonceVerified = Boolean(nonce) && data.payload?.bridgeNonce === nonce;
      if (!originAllowed(event.origin, nonceVerified)) {
        console.warn('[ParentBridge] HELLO from disallowed origin:', event.origin);
        return;
      }
      // If this page was framed with a nonce, HELLO must echo it — for every
      // origin, not just the ones that require one to be listed at all.
      if (nonce && !nonceVerified) {
        console.warn('[ParentBridge] HELLO did not present the expected bridgeNonce; ignoring.');
        return;
      }
      this.parentOrigin = event.origin;
      clearTimeout(this._helloTimer);
      this.standalone = false;
      this._fire(this._onConnectedCbs);
      this._send('READY', {
        protocolVersion: PROTOCOL_VERSION,
        capabilities: READY_CAPABILITIES,
      });
      return;
    }

    // After lock-in, only accept messages from the locked origin.
    if (event.origin !== this.parentOrigin) return;

    // Replies to our own request() calls, matched by the id we minted.
    if (data.id && this._pending.has(data.id)) {
      const pending = this._pending.get(data.id);
      this._pending.delete(data.id);
      clearTimeout(pending.timer);
      if (data.type.endsWith('_ERROR')) {
        pending.reject(new Error(data.payload?.message || 'request failed'));
      } else {
        pending.resolve(data.payload || {});
      }
      return;
    }

    switch (data.type) {
      case 'HELLO': {
        // A parent may recreate its bridge after a React refresh. Re-advertise
        // capabilities only to the same locked parent, with the original nonce.
        const nonce = expectedNonce();
        if (nonce && data.payload?.bridgeNonce !== nonce) return;
        this._send('READY', {
          protocolVersion: PROTOCOL_VERSION,
          capabilities: READY_CAPABILITIES,
        });
        break;
      }
      case 'PING':
        this._send('PONG', { uptimeMs: performance.now() }, data.id);
        break;
      case 'SET_LAB_UI': {
        const payload = data.payload || {};
        if (!this.projectId?.startsWith('lab:') || payload.projectId !== this.projectId) {
          this._send('ERROR', { code: 'INVALID_LAB_UI', message: 'Lab session mismatch' }, data.id);
          break;
        }
        this._setLabUi(payload);
        this._send('LAB_UI_OK', { projectId: this.projectId }, data.id);
        break;
      }
      case 'NEW_PROJECT':
        this.projectId = data.payload?.projectId || null;
        this._handleNewProject(data.payload || {})
          .then(() => {
            this._send('LOAD_PROJECT_OK', { projectId: this.projectId }, data.id);
            setTimeout(() => this.emitThumbnail(), 1200);
          })
          .catch((err) => this._send(
            'ERROR',
            { code: 'NEW_PROJECT_FAILED', message: String(err?.message || err), recoverable: true },
            data.id,
          ));
        break;
      case 'LOAD_PROJECT':
        this.projectId = data.payload?.projectId || this.projectId;
        this._handleLoadProject(data.payload || {})
          .then(() => {
            this._send('LOAD_PROJECT_OK', { projectId: this.projectId }, data.id);
            setTimeout(() => this.emitThumbnail(), 1200);
          })
          .catch((err) => this._send(
            'ERROR',
            { code: 'LOAD_PROJECT_FAILED', message: String(err?.message || err), recoverable: true },
            data.id,
          ));
        break;
      case 'REQUEST_SNAPSHOT': {
        const includeThumb = data.payload?.includeThumbnail !== false;
        try {
          const snapshot = this.serializeSnapshot();
          const thumbnailDataUrl = includeThumb ? this._captureThumbnail() : undefined;
          // heapBytes rides on the message envelope, deliberately NOT inside
          // `snapshot` — that object is persisted to Storage and its shape is a
          // schema, so a diagnostic has no business in it.
          this._send('SNAPSHOT', {
            projectId: this.projectId,
            snapshot,
            thumbnailDataUrl,
            heapBytes: this.demo.heapBytes ?? null,
          }, data.id);
        } catch (err) {
          this._send(
            'ERROR',
            { code: 'SNAPSHOT_FAILED', message: String(err?.message || err), recoverable: true },
            data.id,
          );
        }
        break;
      }
      case 'APPLY_SCENE':
        // The agent's main tool. Every failure here is reported rather than
        // thrown, because a compile error is the *expected* case in a repair
        // loop: the diagnostic is what the model uses to fix its own MJCF.
        this._handleApplyScene(data.payload || {}, data.id)
          .then((result) => this._send('SCENE_OK', result, data.id))
          .catch((err) => this._send('ERROR', {
            code: err?.code || 'APPLY_SCENE_FAILED',
            message: String(err?.message || err),
            // '' when MuJoCo compiled-and-failed silently, which is common in
            // this build — see compileModel() in mujocoUtils.js.
            mujocoDiagnostic: err?.mujocoDiagnostic ?? null,
            recoverable: true,
          }, data.id));
        break;
      case 'READ_SCENE':
        this._handleReadScene(data.payload || {})
          .then((result) => this._send('SCENE_TEXT', result, data.id))
          .catch((err) => this._send('ERROR', {
            code: 'READ_SCENE_FAILED',
            message: String(err?.message || err),
            recoverable: true,
          }, data.id));
        break;
      case 'LOAD_MENAGERIE_ROBOT':
        this._handleLoadMenagerieRobot(data.payload || {}, data.id)
          .then((result) => {
            this._send('MENAGERIE_ROBOT_OK', result, data.id);
            this.emitDirty('menagerie_robot_loaded');
            setTimeout(() => this.emitThumbnail(), 1200);
          })
          .catch((err) => this._send('ERROR', {
            code: 'LOAD_MENAGERIE_ROBOT_FAILED',
            message: String(err?.message || err),
            recoverable: true,
          }, data.id));
        break;
      case 'TOGGLE_CAMERA': {
        const { visible, camera } = data.payload || {};
        if (visible === true) this.demo.cameraViewer?.show(camera);
        else if (visible === false) this.demo.cameraViewer?.hide();
        else this.demo.cameraViewer?.toggle();
        this._send('CAMERA_STATUS', {
          visible: !!this.demo.cameraViewer?.visible,
          activeCamera: this.demo.cameraViewer?.activeCamera?.name || null,
          cameras: this.demo.cameraViewer?.cameras?.map((c) => c.name) || [],
        }, data.id);
        break;
      }
      case 'SET_LAB_TARGET': {
        try {
          const target = normalizeLabTarget(data.payload);
          this.demo.setLabTarget?.(target);
          this._send('LAB_TARGET_OK', { projectId: this.projectId, target }, data.id);
        } catch (err) {
          this._send('ERROR', {
            code: 'INVALID_LAB_TARGET',
            message: String(err?.message || err),
            recoverable: true,
          }, data.id);
        }
        break;
      }
      default:
        // Unknown but well-formed message — ignore.
        break;
    }
  }

  // ─── outbound events ──────────────────────────────────────────────────

  _setLabUi(payload) {
    const panel = document.getElementById('lab-panel');
    if (!panel) return;
    if (!this.labUiActive) {
      for (const action of ['reset', 'save', 'next']) {
        document.getElementById(`lab-${action}`)?.addEventListener('click', () => {
          this._send('LAB_UI_ACTION', { projectId: this.projectId, action });
        });
      }
      document.getElementById('lab-view-toggle')?.addEventListener('click', (event) => {
        const open = document.body.classList.toggle('lab-view-open');
        event.currentTarget.setAttribute('aria-expanded', String(open));
      });
      const downloadCode = document.getElementById('save-python');
      if (downloadCode) {
        downloadCode.textContent = '↓ Download code';
        downloadCode.title = 'Download script as .py';
      }
      this.labUiActive = true;
    }
    document.getElementById('lab-goal').textContent = payload.goal || '';
    const feedback = document.getElementById('lab-feedback');
    feedback.textContent = payload.feedback || '';
    feedback.dataset.status = payload.status || 'idle';
    document.getElementById('lab-hint-text').textContent = payload.hint || '';
    document.getElementById('lab-solution').textContent = payload.solution || '';
    document.getElementById('lab-reset').disabled = !!payload.busy;
    document.getElementById('lab-save').disabled = !!payload.busy;
    const next = document.getElementById('lab-next');
    next.hidden = !payload.nextLabel;
    if (payload.nextLabel) next.textContent = `Next: ${payload.nextLabel}`;
    panel.hidden = false;
    document.body.classList.add('lab-mode');
    this.demo.onWindowResize?.();
  }

  emitDirty(reason) {
    if (this.standalone || !this.parentOrigin) return;
    clearTimeout(this._dirtyTimer);
    this._dirtyTimer = setTimeout(() => {
      this._send('DIRTY', { projectId: this.projectId, reason });
    }, DIRTY_DEBOUNCE_MS);
  }

  emitThumbnail() {
    if (this.standalone || !this.parentOrigin) return;
    const dataUrl = this._captureThumbnail();
    if (dataUrl) this._send('THUMBNAIL', { projectId: this.projectId, thumbnailDataUrl: dataUrl });
  }

  emitRunComplete(report = {}) {
    if (this.standalone || !this.parentOrigin) return;
    const { siteName, sitePos, siteZAxis, sitePath, bodies, bodyMaxZ } = this._readEndEffectorSite();
    this._send('RUN_COMPLETE', {
      projectId: this.projectId,
      ok: Boolean(report.ok),
      stopped: Boolean(report.stopped),
      mode: report.mode === 'blocks' ? 'blocks' : 'python',
      scene: this.demo?.params?.scene || null,
      siteName,
      sitePos,
      siteZAxis,
      sitePath,
      bodies,
      bodyMaxZ,
      simTime: this.demo?.simClock?.time ?? null,
      error: report.error ? String(report.error).slice(0, 300) : null,
    });
  }

  _readEndEffectorSite() {
    const model = this.demo?.model;
    const sim = this.demo?.simulation;
    if (!model || !sim) {
      return { siteName: null, sitePos: null, siteZAxis: null, sitePath: [], bodies: {}, bodyMaxZ: {} };
    }
    const decoder = new TextDecoder('utf-8');
    const decodeName = (buf, adrArr, i, fallback) => {
      if (!buf || !adrArr) return fallback;
      const start = adrArr[i];
      let end = start;
      while (end < buf.length && buf[end] !== 0) end++;
      return end > start ? decoder.decode(buf.subarray(start, end)) : fallback;
    };

    const hasSites = Boolean(sim.site_xpos && model.nsite > 0);
    let chosenIdx = 0;
    let chosenName = hasSites ? 'site_0' : null;
    if (hasSites && model.names && model.name_siteadr) {
      for (let i = 0; i < model.nsite; i++) {
        const decoded = decodeName(model.names, model.name_siteadr, i, `site_${i}`);
        if (i === 0) chosenName = decoded;
        if (decoded === 'attachment_site') {
          chosenIdx = i;
          chosenName = decoded;
          break;
        }
      }
    }

    // Collect named non-world bodies (capped at 32) so manipulation labs such as
    // Panda pick-and-place can check object placement and peak lift height.
    const namedBodies = [];
    if (model.nbody > 1 && model.names && model.name_bodyadr) {
      for (let b = 1; b < model.nbody && namedBodies.length < 32; b++) {
        const name = decodeName(model.names, model.name_bodyadr, b, '');
        if (name && name !== 'world') namedBodies.push([b, name]);
      }
    }

    const base = chosenIdx * 3;
    const matBase = chosenIdx * 9;
    const readCurrentPos = () => {
      if (!hasSites || base + 2 >= sim.site_xpos.length) return null;
      const p = [sim.site_xpos[base], sim.site_xpos[base + 1], sim.site_xpos[base + 2]];
      return p.every((v) => Number.isFinite(v)) ? p : null;
    };
    const readCurrentZAxis = () => {
      if (!hasSites || !sim.site_xmat || matBase + 8 >= sim.site_xmat.length) return null;
      // Row-major 3x3 rotation matrix: column 2 is local +Z in world frame.
      const z = [sim.site_xmat[matBase + 2], sim.site_xmat[matBase + 5], sim.site_xmat[matBase + 8]];
      const len = Math.hypot(z[0], z[1], z[2]);
      if (!Number.isFinite(len) || !(len > 1e-6)) return null;
      return [z[0] / len, z[1] / len, z[2] / len];
    };
    const recordBodyMaxZ = (maxMap) => {
      if (!sim.xpos) return;
      for (const [b, name] of namedBodies) {
        const z = sim.xpos[b * 3 + 2];
        if (Number.isFinite(z) && (maxMap[name] === undefined || z > maxMap[name])) {
          maxMap[name] = z;
        }
      }
    };
    const readCurrentBodies = () => {
      const out = {};
      if (!sim.xpos) return out;
      for (const [b, name] of namedBodies) {
        const bi = b * 3;
        if (bi + 2 >= sim.xpos.length) continue;
        const p = [sim.xpos[bi], sim.xpos[bi + 1], sim.xpos[bi + 2]];
        if (p.every((v) => Number.isFinite(v))) out[name] = p;
      }
      return out;
    };

    // Synchronous motion queues kinematic replay frames; the simulation holds the true
    // post-script state (motionRunner.js). Sample the trajectory (up to 64 evenly spaced
    // frames) and the exact final pose, then restore sim.qpos so ongoing replay is
    // untouched. Only this script's frames: a script started while the last one's motion
    // was still replaying appends to that recording, and its report must not claim the
    // earlier script's path (labs grade on it). The Run handler notes where it started.
    const playback = this.demo?.playback;
    const finalQpos = playback ? trueState(this.demo)?.qpos : null;
    const runStart = this.demo?.runStart;
    const ownFrom = playback && runStart && runStart.playback === playback ? runStart.frames : 0;
    const frames = Array.isArray(playback?.frames) ? playback.frames.slice(ownFrom) : null;
    const canRestoreQpos = Boolean(sim.qpos && typeof sim.qpos.set === 'function');
    let savedQpos = null;
    try {
      const sitePath = [];
      const bodyMaxZ = {};
      if (canRestoreQpos && (finalQpos || (frames && frames.length > 0))) {
        savedQpos = Float64Array.from(sim.qpos);
      }

      if (savedQpos && frames && frames.length > 0 && typeof sim.kinematics === 'function') {
        const MAX_SAMPLES = 64;
        const step = Math.max(1, Math.ceil(frames.length / MAX_SAMPLES));
        for (let i = 0; i < frames.length; i += step) {
          const q = frames[i];
          if (q && q.length === sim.qpos.length) {
            sim.qpos.set(q);
            sim.kinematics();
            const p = readCurrentPos();
            if (p) sitePath.push(p);
            recordBodyMaxZ(bodyMaxZ);
          }
        }
      }

      if (savedQpos && finalQpos && finalQpos.length === sim.qpos.length) {
        sim.qpos.set(finalQpos);
      }
      try {
        if (typeof sim.kinematics === 'function') sim.kinematics();
      } catch (_) {}

      const sitePos = readCurrentPos();
      const siteZAxis = readCurrentZAxis();
      const bodies = readCurrentBodies();
      recordBodyMaxZ(bodyMaxZ);
      if (sitePos) {
        const last = sitePath[sitePath.length - 1];
        if (!last || Math.hypot(last[0] - sitePos[0], last[1] - sitePos[1], last[2] - sitePos[2]) > 1e-5) {
          sitePath.push(sitePos);
        }
      }
      return { siteName: chosenName, sitePos, siteZAxis, sitePath, bodies, bodyMaxZ };
    } finally {
      if (savedQpos && sim.qpos) {
        try {
          sim.qpos.set(savedQpos);
          // All derived quantities, not just poses: contacts and sensors read after this
          // must describe the true state too. forward() does not change a trajectory.
          if (typeof sim.forward === 'function') sim.forward();
          else if (typeof sim.kinematics === 'function') sim.kinematics();
        } catch (_) {}
      }
    }
  }

  _captureThumbnail() {
    const demo = this.demo;
    const renderer = demo?.renderer;
    const scene = demo?.scene;
    const camera = demo?.camera;
    if (!renderer || !renderer.domElement || !scene || !camera) return undefined;
    try {
      // Force a synchronous render pass so the WebGL drawing buffer contains active 3D pixels
      if (typeof demo.render === 'function') {
        demo.render();
      } else {
        renderer.render(scene, camera);
      }

      const off = document.createElement('canvas');
      off.width = THUMBNAIL_W;
      off.height = THUMBNAIL_H;
      const ctx = off.getContext('2d');
      ctx.drawImage(renderer.domElement, 0, 0, THUMBNAIL_W, THUMBNAIL_H);

      // Validate that captured image is not blank/transparent
      const imgData = ctx.getImageData(0, 0, THUMBNAIL_W, THUMBNAIL_H);
      const data = imgData.data;
      let nonZeroAlpha = 0;
      let nonBlackPixels = 0;
      for (let i = 0; i < data.length; i += 64) {
        const r = data[i];
        const g = data[i + 1];
        const b = data[i + 2];
        const a = data[i + 3];
        if (a > 20) nonZeroAlpha++;
        if (r > 15 || g > 15 || b > 15) nonBlackPixels++;
      }

      if (nonZeroAlpha < 10 && nonBlackPixels < 10) {
        console.warn('[ParentBridge] Captured thumbnail canvas is blank/transparent, skipping.');
        return undefined;
      }

      return off.toDataURL('image/png', 0.85);
    } catch (e) {
      console.warn('[ParentBridge] thumbnail capture failed:', e);
      return undefined;
    }
  }

  // ─── snapshot serialize / apply ───────────────────────────────────────

  serializeSnapshot() {
    const demo = this.demo;
    const entryXmlPath = demo.params.scene;
    const files = [];
    let robotPack = null;

    if (entryXmlPath) {
      if (entryXmlPath.startsWith('custom_scenes/')) {
        const sceneDir = entryXmlPath.split('/').slice(0, 2).join('/');
        const sceneRoot = `/working/${sceneDir}`;
        const packPaths = this._packPathsFor(sceneDir);
        if (packPaths.size) robotPack = this._packReference();

        this._walkFS(sceneRoot, (full) => {
          const rel = full.replace(/^\/working\//, '');
          if (packPaths.has(rel.slice(sceneDir.length + 1))) return;
          const isText = isTextFile(full);
          const content = isText
            ? demo.mujoco.FS.readFile(full, { encoding: 'utf8' })
            : uint8ToBase64(demo.mujoco.FS.readFile(full));
          files.push({ path: rel, encoding: isText ? 'utf8' : 'base64', content });
        });
      } else if (entryXmlPath.includes('/') && entryXmlPath !== 'universal_robots_ur5e/scene.xml') {
        const dir = entryXmlPath.split('/')[0];
        const known = this._packsByPath.get(entryForStagePath(entryXmlPath) || entryXmlPath) || this._packsByDir.get(dir);
        robotPack = known
          ? { id: known.id, commit: known.commit }
          : (this.robotPack?.sceneDir === dir ? this._packReference() : { id: dir, commit: 'main' });
      }
    }

    const pendingEditor = window.__robospacePendingEditorState;
    if (!pendingEditor && typeof window.getPythonScript !== 'function') throw new Error('The editor is still loading. Try saving again in a moment.');
    const script = pendingEditor ? pendingEditor.script : window.getPythonScript();
    const editor = pendingEditor?.editor || (typeof window.getEditorState === 'function' ? window.getEditorState() : { mode: 'python', python: script, workspace: null });
    let splitRatio = 0.6;
    try { splitRatio = parseFloat(localStorage.getItem('robospace_split_ratio')) || 0.6; } catch (_) {}

    const sceneName = entryXmlPath ? entryXmlPath.split('/').slice(-2, -1)[0] || entryXmlPath.split('/')[0] : 'scene';

    return {
      schemaVersion: 3,
      sceneName,
      entryXmlPath,
      robotPack,
      files,
      script,
      editor,
      camera: {
        position: demo.camera.position.toArray(),
        target: demo.controls.target.toArray(),
      },
      sim: this._serializeSim(),
      ui: {
        // A pause a fault imposed is not the user's choice, and is lifted by the next
        // load; saving it would reopen the project frozen.
        paused: !!demo.params.paused && demo.pausedBy !== 'fault',
        splitRatio,
      },
    };
  }

  _serializeSim() {
    const sim = this.demo?.simulation;
    if (!sim) return null;
    const safeArr = (a) => (a && a.length != null) ? Array.from(a) : null;
    // The true state, never a replayed pose: an autosave lands about 4 s after Run, often
    // mid-replay, and once stored a mid-motion pose with every velocity zero.
    const real = trueState(this.demo);
    return {
      qpos: safeArr(real?.qpos),
      qvel: safeArr(real?.qvel),
      ctrl: safeArr(sim.ctrl),
    };
  }

  async applySnapshot(snap) {
    if (window._pythonIsRunning) throw new Error('Stop the Python program before restoring a checkpoint or loading another project.');
    const demo = this.demo;
    if (!snap || !snap.entryXmlPath) throw new Error('snapshot missing entryXmlPath');

    let sceneDir = snapshotSceneDir(snap.entryXmlPath);
    // A Menagerie scene lives in its maker folder ("franka_emika_panda/scene.xml"),
    // and that folder is NOT the pack id for the curated packs ("franka_panda").
    // Deriving the directory from the pack id wrote Panda's files to
    // /working/franka_panda and then compiled /working/franka_emika_panda/scene.xml.
    const menagerieDir = (
      snap.entryXmlPath &&
      snap.entryXmlPath.includes('/') &&
      !snap.entryXmlPath.startsWith('custom_scenes/') &&
      snap.entryXmlPath !== 'universal_robots_ur5e/scene.xml'
    ) ? snap.entryXmlPath.split('/')[0] : null;
    const rawPackId = snap.robotPack?.id || menagerieDir;

    // snapshotSceneDir only guards the custom_scenes/ branch; it returns null for
    // everything else, and that is exactly the branch whose directory comes from
    // the snapshot's own robotPack.id or the first segment of entryXmlPath. Both
    // are caller-controlled and both became sceneDir unvalidated, so a packId of
    // ".." aimed the _rmrf below at /working/.. — the MEMFS root. Validate before
    // anything is deleted, not after.
    const packId = rawPackId === null ? null : assertSafePackId(rawPackId);

    if (!sceneDir && packId) {
      sceneDir = menagerieDir ? assertSafePackId(menagerieDir) : packId;
    }

    if (sceneDir) {
      this._rmrf(`/working/${sceneDir}`);
      this._ensureDir(`/working/${sceneDir}`);
    }

    this._send('SCENE_PROGRESS', { projectId: this.projectId, phase: 'load', done: 0, total: 1 });

    let homePose = null;
    if (packId && sceneDir) {
      const { robotPacks } = await this._agentModules();
      const isKnown = !robotPacks.ROBOT_MANIFESTS || Object.prototype.hasOwnProperty.call(robotPacks.ROBOT_MANIFESTS, packId);
      if (isKnown) {
        let lastProgressAt = 0;
        const pack = await robotPacks.ensureRobotPack(demo.mujoco, packId, sceneDir, {
          // A Menagerie scene needs the pack's own scene wrapper (floor, lights);
          // a custom_scenes/ scene brings its own.
          includeScene: !sceneDir.startsWith('custom_scenes/'),
          onProgress: (p) => {
            const now = (typeof performance !== 'undefined' ? performance.now() : Date.now());
            if (p.done !== p.total && now - lastProgressAt < PROGRESS_THROTTLE_MS) return;
            lastProgressAt = now;
            this._send('SCENE_PROGRESS', { projectId: this.projectId, phase: 'assets', ...p });
          },
        });
        homePose = pack.homePose;
        this.robotPack = {
          id: packId,
          commit: packCommitOf(robotPacks, packId),
          sceneDir,
          paths: pack.paths,
        };
        if (!sceneDir.startsWith('custom_scenes/')) this._packsByDir.set(sceneDir, this.robotPack);
      } else {
        const result = await this._fetchAndWriteMenagerieRobot(sceneDir, snap.entryXmlPath, (p) => {
          this._send('SCENE_PROGRESS', { projectId: this.projectId, phase: 'assets', ...p });
        });
        homePose = result.homePose;
        this.robotPack = null;
      }
    } else {
      this.robotPack = null;
    }

    if (Array.isArray(snap.files) && sceneDir && sceneDir.startsWith('custom_scenes/')) {
      for (const f of snap.files) {
        const rel = resolveEntryXmlPath(f.path, sceneDir);
        const full = `/working/${rel}`;
        this._ensureParentDirs(full);
        const data = f.encoding === 'base64' ? base64ToUint8(f.content) : f.content;
        demo.mujoco.FS.writeFile(full, data);
      }
    }

    let entryXmlPath = (sceneDir && sceneDir.startsWith('custom_scenes/'))
      ? resolveEntryXmlPath(snap.entryXmlPath, sceneDir)
      : snap.entryXmlPath;

    // A floorless entry saved on its stage: the stage is generated, not part of the
    // pack, so it is written again here. A save made before stages existed names the
    // bare entry, and gets one too. The Robot picker shows the entry itself.
    const stagedEntry = entryForStagePath(entryXmlPath);
    let stageFor = stagedEntry;
    if (!stageFor && this.robotPack && packId && !(sceneDir || '').startsWith('custom_scenes/')) {
      const { robotPacks } = await this._agentModules();
      if (robotPacks.ROBOT_MANIFESTS?.[packId]?.entryIsScene) stageFor = entryXmlPath;
    }
    let pickerValue = entryXmlPath;
    if (stageFor) {
      pickerValue = stageFor;
      let stage = null;
      try {
        const { sceneWriter } = await this._agentModules();
        stage = sceneWriter.writeStageScene(demo, stageFor, homePose);
      } catch (err) {
        console.warn('[RoboSpace] could not rebuild the stage, loading the bare model:', err);
      }
      entryXmlPath = stage || stageFor;
    }
    if (this.robotPack && !sceneDir?.startsWith('custom_scenes/')) this._packsByPath.set(pickerValue, this.robotPack);

    // A composed environment is shown as its robot in the Robot picker and its room in
    // the Environment picker (environmentUI.refresh does both after the reload), never
    // as a "Custom: environment" entry.
    const isEnvironment = /\/robospace_environment\.xml$/.test(entryXmlPath);
    if (!isEnvironment) {
      this._ensureSceneOption(snap.sceneName || packId, pickerValue);
      const sceneSelector = document.getElementById('scene-selector');
      if (sceneSelector) sceneSelector.value = pickerValue;
    }

    // How the load is finished (main.js _finishOptions), said explicitly rather than
    // left to the record kept for this path: two robots can share a path (the room
    // folders alternate), and the record may be the other one's.
    //   a room: fitted to its robot already, so settled but never snapped
    //   a library robot (a pack, a Menagerie pick, or a generated scene with a pack)
    //     leads the scene: posed, snapped if it floats, settled
    //   someone's own scene (an upload, load_scene without a robot): as written
    const authored = (sceneDir || '').startsWith('custom_scenes/');
    const robotLeads = isEnvironment || !!this.robotPack || !authored;
    const finishOpts = {
      homePose: homePose || null,
      route: 'snapshot',
      snap: robotLeads && !isEnvironment,
      settle: robotLeads ? {} : 0,
    };

    this.suppressCameraReset = true;
    demo.playback = null;
    try {
      // Finished with the pack's home pose, so the spawn Reset returns to is the
      // robot at home even when the saved state below then puts it somewhere else.
      await demo.reloadScene(entryXmlPath, finishOpts);
    } finally {
      this.suppressCameraReset = false;
    }
    demo.environments?.refresh();

    let restoredSim = false;
    if (snap.sim && demo.simulation) {
      try {
        // Every length must match before anything is written. TypedArray.set throws
        // only for a longer array: a shorter one (a pack bump that removed a joint)
        // writes a prefix silently, which shifts every later slot, props' quaternions
        // included. A partial write (qpos fitted, ctrl did not: a pack bump changed nu)
        // would leave a pose that is half saved and half not. Back to the spawn instead.
        const sim = demo.simulation;
        for (const k of ['qpos', 'qvel', 'ctrl']) {
          const v = snap.sim[k];
          if (v && v.length !== sim[k].length) {
            throw new Error(`saved ${k} has ${v.length} values, the model has ${sim[k].length}`);
          }
        }
        if (snap.sim.qpos) sim.qpos.set(snap.sim.qpos);
        if (snap.sim.qvel) sim.qvel.set(snap.sim.qvel);
        if (snap.sim.ctrl) sim.ctrl.set(snap.sim.ctrl);
        sim.forward();
        restoredSim = true;
      } catch (e) {
        console.warn('[ParentBridge] failed to restore sim state (size mismatch?):', e);
        if (typeof demo.resetToSpawn === 'function') demo.resetToSpawn();
      }
    }

    // The saved state is the better pose when we have it — it is where the user
    // actually left the scene. The home pose is the fallback, and it matters:
    // robotPacks strips the <keyframe> that used to carry it (it aborts
    // mj_makeData once a scene adds any joint), so without one of the two the
    // robot spawns at qpos0 with its arm out and visibly sags.
    // (Without a saved state the load above already posed it: reloadScene finishes
    // every load with the home pose.)

    if (snap.camera && demo.camera && demo.controls) {
      if (snap.camera.position && snap.camera.position.length === 3) {
        demo.camera.position.fromArray(snap.camera.position);
      }
      if (snap.camera.target && snap.camera.target.length === 3) {
        demo.controls.target.fromArray(snap.camera.target);
      }
      demo.controls.update();
    }

    if (typeof snap.script === 'string') {
      const editor = snap.editor || { mode: 'python', python: snap.script, workspace: null };
      if (typeof window.restoreEditorState === 'function') { window.restoreEditorState(editor, { silent: true }); delete window.__robospacePendingEditorState; }
      else if (typeof window.setPythonScript === 'function' && !snap.editor) window.setPythonScript(snap.script, { silent: true });
      else window.__robospacePendingEditorState = { editor, script: snap.script };
    }

    if (snap.ui) {
      if (typeof snap.ui.paused === 'boolean') {
        if (typeof demo.setPaused === 'function') demo.setPaused(snap.ui.paused, 'user');
        else demo.params.paused = snap.ui.paused;
      }
      if (typeof snap.ui.splitRatio === 'number') {
        try { localStorage.setItem('robospace_split_ratio', snap.ui.splitRatio.toFixed(4)); } catch (_) {}
      }
    }
  }

  // ─── handlers for parent commands ─────────────────────────────────────

  /**
   * Coalesced rather than rejected, which is the opposite of APPLY_SCENE.
   *
   * React 18 StrictMode double-effects and fast refresh can legitimately fire this
   * twice for one project, and the second caller wants the same outcome as the first
   * — so returning the in-flight promise is right. Running applySnapshot twice
   * concurrently would rmrf the scene directory out from under the first.
   */
  async _handleLoadProject(payload) {
    if (this._loadInFlight) return this._loadInFlight;
    this._loadInFlight = this._loadProject(payload);
    try {
      return await this._loadInFlight;
    } finally {
      this._loadInFlight = null;
    }
  }

  async _loadProject(payload) {
    let snapshot = payload.snapshot;
    if (!snapshot && payload.snapshotUrl) {
      const res = await fetch(payload.snapshotUrl);
      if (!res.ok) throw new Error(`snapshot fetch failed: ${res.status}`);
      snapshot = await res.json();
    }
    if (!snapshot) throw new Error('LOAD_PROJECT missing snapshot or snapshotUrl');
    await this.applySnapshot(snapshot);
  }

  async _handleNewProject(payload) {
    // Reset to the default built-in scene + default script (or lab starter script).
    const defaultScene = 'universal_robots_ur5e/scene.xml';
    this.demo.params.scene = defaultScene;
    this._ensureSceneOption('Universal Robots UR5e', defaultScene);

    this.suppressCameraReset = false;
    await this.demo.reloadScene(undefined, { route: 'new_project' });

    // A new project always starts small, including when Python is still booting.
    const editor = freshEditorState();
    if (typeof payload?.script === 'string' && payload.script.length <= 32768) {
      editor.python = payload.script;
    }
    window.__robospacePendingEditorState = { script: editor.python, editor };
    if (typeof window.restoreEditorState === 'function') {
      window.restoreEditorState(editor);
      delete window.__robospacePendingEditorState;
    }


    // A fresh project is not backed by a robot pack until one is applied, and has
    // no room around its robot.
    this.robotPack = null;
    this.demo.environments?.reset();
  }

  // ─── agent scene authoring ────────────────────────────────────────────

  /** Lazily pulls in sceneWriter → robotPacks → robotManifests, which are ~30 KB
   *  of manifest that a page never running the agent should not download. Cached
   *  so a repair loop's later iterations do not re-resolve the graph. */
  _agentModules() {
    return (this._agentModulesPromise ||= (async () => ({
      sceneWriter: await import(this._versioned('./sceneWriter.js')),
      robotPacks: await import(this._versioned('./robotPacks.js')),
    }))());
  }

  /**
   * APPLY_SCENE — write a generated scene into MEMFS, compile it, settle it.
   *
   * Two shapes, because two agent tools land here:
   *   { sceneName, robotPack?, files, entryXmlPath?, script? } → full scene write
   *   { script }                                               → controller only
   *
   * The script-only form deliberately does not recompile. write_script runs after
   * a successful apply_scene, and reloading the scene would throw away the settled
   * state the user is already looking at — and pay for settling a second time.
   *
   * Everything is delegated to sceneWriter.writeGeneratedScene, which is also what
   * window.robospaceLoadRobot() calls. That shared path is deliberate: it is the
   * only way a by-hand browser check exercises the same code as the agent,
   * including rendering, which no Node test covers.
   */
  async _handleApplyScene(payload, requestId) {
    if (window._pythonIsRunning) throw new Error('Stop the Python program before applying a proposal.');
    const { sceneName, robotPack = null, files, script, blocks, entryXmlPath, settle } = payload;
    const blockProgram = blocks == null ? null : validateBlockProgram(blocks);
    if (blockProgram && typeof script === 'string') throw new Error('Choose a Python or blocks proposal, not both.');
    const hasFiles = Array.isArray(files) && files.length > 0;

    // Reject rather than queue. writeGeneratedScene begins with rmrf of the scene
    // directory, so two concurrent applies delete each other's files: the first then
    // either compiles the second's scene or dies with "entry file was not written",
    // and demo.params.scene / this.robotPack become last-writer-wins. Queueing would
    // also hand the caller a diagnostic about a scene it can no longer reason about.
    // Overlap is likely rather than theoretical, because sendApplyScene's timeout is
    // idle-based and a cold pack makes a single apply take minutes.
    if (hasFiles && this._applyInFlight) {
      const err = new Error('A scene is already being applied. Wait for it to finish and retry.');
      err.code = 'SCENE_BUSY';
      throw err;
    }
    if (hasFiles) this._applyInFlight = true;
    try {
      return await this._applyScene({ sceneName, robotPack, files, script, blockProgram, entryXmlPath, settle, hasFiles }, requestId);
    } finally {
      if (hasFiles) this._applyInFlight = false;
    }
  }

  async _applyScene({ sceneName, robotPack, files, script, blockProgram, entryXmlPath, settle, hasFiles }, requestId) {

    if (!hasFiles) {
      if (blockProgram) {
        if (typeof window.applyBlockProgram !== 'function') throw new Error('The blocks editor is not ready.');
        window.applyBlockProgram(blockProgram);
        this.emitDirty('agent-blocks');
        return { projectId: this.projectId, blocksOnly: true, entryXmlPath: this.demo.params.scene };
      }
      if (typeof script !== 'string') {
        throw new Error('APPLY_SCENE needs files[] to build a scene, or script to set the controller.');
      }
      if (!this._setScript(script)) {
        throw new Error('The Python editor is not ready yet, so the script was not saved.');
      }
      this.emitDirty('agent-script');
      return {
        projectId: this.projectId,
        scriptOnly: true,
        entryXmlPath: this.demo.params.scene,
        modelStats: await this._currentModelStats(),
      };
    }

    const { sceneWriter, robotPacks } = await this._agentModules();

    let lastProgressAt = 0;
    const onProgress = (p) => {
      const now = (typeof performance !== 'undefined' ? performance.now() : Date.now());
      if (p.done !== p.total && now - lastProgressAt < PROGRESS_THROTTLE_MS) return;
      lastProgressAt = now;
      // Sent WITHOUT replyToId on purpose. simBridge resolves any inbound message
      // whose id matches a pending request, so echoing requestId here would settle
      // the APPLY_SCENE promise early with a progress payload and the real result
      // would arrive with nowhere to go. Correlate in the body instead.
      this._send('SCENE_PROGRESS', { projectId: this.projectId, requestId, phase: 'assets', ...p });
    };

    const result = await sceneWriter.writeGeneratedScene(this.demo, {
      sceneName, robotPack, files, entryXmlPath, settle, onProgress,
    });

    // Remember the pack so snapshots can reference it instead of inlining it.
    this.robotPack = robotPack
      ? {
        id: robotPack,
        commit: packCommitOf(robotPacks, robotPack),
        sceneDir: result.sceneDir,
        paths: result.packPaths,
      }
      : null;

    this._ensureSceneOption(sceneName, result.entryXmlPath);
    const sceneSelector = document.getElementById('scene-selector');
    if (sceneSelector) sceneSelector.value = result.entryXmlPath;

    if (blockProgram) {
      if (typeof window.applyBlockProgram !== 'function') throw new Error('The blocks editor is not ready.');
      window.applyBlockProgram(blockProgram);
    }
    if (typeof script === 'string' && !this._setScript(script)) {
      // On cold boot, APPLY_SCENE can finish before setupPythonIDE registers
      // window.setPythonScript; queue the editor state so startup restores it.
      const editor = { ...freshEditorState(), python: script };
      window.__robospacePendingEditorState = { script, editor };
    }

    // Hands the result to the parent's existing DIRTY → autosave chain; the agent
    // needs no save path of its own.
    this.emitDirty('agent');

    return {
      projectId: this.projectId,
      entryXmlPath: result.entryXmlPath,
      modelStats: result.modelStats,
      patched: result.patched,
      settled: result.settled,
      robotPack: this._packReference(),
      // This build never frees mjModel/mjData, so the heap only grows — roughly
      // 55 MB per reload. Reporting it lets the agent's repair loop notice it is
      // approaching the 2 GB cap instead of dying at an uncatchable abort.
      heapBytes: this.demo.heapBytes ?? null,
    };
  }

  /**
   * READ_SCENE — the current scene's XML, for refinement turns.
   *
   * Reads demo.params.scene rather than a caller-supplied path. The agent has no
   * legitimate reason to name a different file (it just applied this one), and
   * accepting a path here would add a second model-controlled MEMFS path to
   * validate for no gain — see the entryXmlPath notes in sceneWriter.
   *
   * `files` lists only what the agent authored. The pack's ~97 meshes are excluded:
   * they are not the agent's to rewrite, and listing them buries the scene.
   */
  async _handleReadScene(_payload) {
    const demo = this.demo;
    const entryXmlPath = demo.params.scene;
    if (!entryXmlPath) throw new Error('No scene is currently loaded.');

    const FS = demo.mujoco.FS;
    const full = `/working/${entryXmlPath}`;
    if (!FS.analyzePath(full).exists) {
      throw new Error(`Scene file ${entryXmlPath} is not present in the simulator filesystem.`);
    }
    const content = FS.readFile(full, { encoding: 'utf8' });

    const files = [];
    if (entryXmlPath.startsWith('custom_scenes/')) {
      const sceneDir = entryXmlPath.split('/').slice(0, 2).join('/');
      const packPaths = this._packPathsFor(sceneDir);
      this._walkFS(`/working/${sceneDir}`, (path) => {
        const rel = path.slice(`/working/${sceneDir}/`.length);
        if (!packPaths.has(rel)) files.push(rel);
      });
    }

    return {
      projectId: this.projectId,
      entryXmlPath,
      content,
      files,
      robotPack: this._packReference(),
    };
  }

  /**
   * LOAD_MENAGERIE_ROBOT — dynamic on-demand loading of any MuJoCo Menagerie robot model.
   */
  async _handleLoadMenagerieRobot(payload, requestId) {
    const model = payload.robot || payload;
    const robotId = model.robotId || model.id;
    const name = model.name;
    const xml_path = model.xml_path;
    const makerDir = model.dir || model.maker_folder || (xml_path ? xml_path.split('/')[0] : null);

    if (!xml_path || !makerDir) {
      throw new Error('LOAD_MENAGERIE_ROBOT requires xml_path and dir in payload.');
    }

    // Both branches below build /working/<makerDir> from this value — the pack
    // branch passes it to ensureRobotPack as the scene dir, the fallback branch
    // into URLs and _rmrf. Validate once, here, so neither can be reached with a
    // path segment. The payload is whatever the parent sent us.
    assertSafePackId(makerDir);

    const { sceneWriter, robotPacks } = await this._agentModules();
    const demo = this.demo;

    this._send('SCENE_PROGRESS', { projectId: this.projectId, requestId, phase: 'load', done: 0, total: 1 });

    let entryXmlPath = xml_path;
    let homePose = null;

    // Every robot in the Robot picker is a commit-pinned pack, found by its Menagerie
    // path. The payload carries no robotId, so using the maker folder as the pack
    // id matched only robotstudio_so101 and sent Panda and Stretch through the
    // unpinned crawler below — which now remains only for old snapshots.
    const packId = robotPacks.packIdForMenageriePath?.(xml_path) || robotId || makerDir;
    if (Object.prototype.hasOwnProperty.call(robotPacks.ROBOT_MANIFESTS, packId)) {
      const pack = await robotPacks.ensureRobotPack(demo.mujoco, packId, makerDir, {
        includeScene: true,
        onProgress: (p) => {
          this._send('SCENE_PROGRESS', { projectId: this.projectId, requestId, phase: 'assets', ...p });
        },
      });
      homePose = pack.homePose;
      // Menagerie's own scene (floor, lights, the robot standing on it), not the
      // bare robot file: SO-101's bare file has no floor, so it fell forever.
      entryXmlPath = `${makerDir}/${pack.scene || pack.entry}`;
      this.robotPack = {
        id: packId,
        commit: packCommitOf(robotPacks, packId),
        sceneDir: makerDir,
        paths: pack.paths,
      };
      this._packsByDir.set(makerDir, this.robotPack);
      this._packsByPath.set(entryXmlPath, this.robotPack);
    } else {
      const result = await this._fetchAndWriteMenagerieRobot(makerDir, xml_path, (p) => {
        this._send('SCENE_PROGRESS', { projectId: this.projectId, requestId, phase: 'assets', ...p });
        if (typeof window.pythonOutput === 'function') {
          window.pythonOutput(`[RoboSpace] Downloading asset ${p.done}/${p.total}: ${p.path}`);
        }
      });
      homePose = result.homePose;
      entryXmlPath = xml_path;
      this.robotPack = null;
    }

    this._ensureSceneOption(name || makerDir, entryXmlPath);
    const sceneSelector = document.getElementById('scene-selector');
    if (sceneSelector) sceneSelector.value = entryXmlPath;

    // Three entries are a bare model with no floor or light (two grippers and a
    // camera). They load on a generated stage beside the model; the picker keeps
    // showing the entry (stageScene.js).
    let loadPath = entryXmlPath;
    if (this.robotPack && robotPacks.ROBOT_MANIFESTS[packId]?.entryIsScene) {
      try {
        loadPath = sceneWriter.writeStageScene(demo, entryXmlPath, homePose) || entryXmlPath;
      } catch (err) {
        console.warn('[RoboSpace] could not build a stage, loading the bare model:', err);
      }
    }

    this.suppressCameraReset = false;
    // The home pose goes in with the load, which records it for this scene path so a
    // later reload by any route (E, re-picking the robot) poses it too, then snaps,
    // settles and records the spawn Reset returns to (spawnState.finishSceneLoad).
    await demo.reloadScene(loadPath, { homePose: homePose || null, route: 'robot_picker' });
    if (typeof window.pythonOutput === 'function') {
      window.pythonOutput(`✓ [RoboSpace] Loaded robot "${name || makerDir}" successfully.`);
    }

    // Only if the editor still holds untouched starter content. This used to be
    // unconditional, which made picking a robot from the Scene dropdown overwrite
    // the user's script in the editor, in localStorage, and — via emitDirty and the
    // parent's autosave — in Firestore. That is permanent loss of saved work, and it
    // was intermittent: the branch at main.js:472 is `FS.analyzePath(...).exists`, so
    // only the FIRST selection of a given robot per session took this path. MEMFS is
    // empty on every page load, so it recurred every session.
    if (typeof window.resetPythonScript === 'function') {
      window.resetPythonScript({ onlyIfUntouched: true });
    }

    return {
      projectId: this.projectId,
      entryXmlPath: loadPath,
      name: name || makerDir,
      modelStats: await this._currentModelStats(),
    };
  }

  async _fetchAndWriteMenagerieRobot(makerDir, xmlRelPath, onProgress) {
    const { robotPacks } = await this._agentModules();
    const demo = this.demo;
    const FS = demo.mujoco.FS;

    // makerDir arrives from LOAD_MENAGERIE_ROBOT's payload.model.dir and from
    // applySnapshot's packId. It is interpolated into both the upstream URLs and
    // /working/<makerDir>, so an unvalidated "../.." walked the GitHub URL up to
    // an arbitrary repository (whose XML then gets compiled) and pointed _rmrf at
    // the MEMFS root. This is the guard that pins the fetch to mujoco_menagerie.
    assertSafePackId(makerDir);

    const entryFileName = safeRelativePath(
      xmlRelPath.includes('/') ? xmlRelPath.split('/').slice(1).join('/') : xmlRelPath,
    );

    const fetchedFiles = new Map();
    const pendingXmls = [entryFileName];
    const visitedXmls = new Set();
    const assetFiles = new Set();
    let homePose = null;

    const cache = robotPacks.createIdbCache();

    const fetchBytes = async (rawRelPath) => {
      // Guarded at the sink. relPath comes from `file=` attributes inside fetched
      // XML (include, mesh, skin, hfield) and from meshdir/assetdir joined onto
      // them, so it is model-controlled. It lands in a URL *and* in a MEMFS path;
      // confining it here covers the fetch, and the write loop below repeats the
      // check because it is a second sink, not the same one.
      const relPath = safeRelativePath(rawRelPath);
      const cacheKey = `menagerie/${makerDir}/${relPath}`;
      try {
        const cached = await cache.get(cacheKey);
        if (cached) return cached;
      } catch (_) {}

      const githubUrl = `https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/${makerDir}/${relPath}`;
      const cdnUrl = `https://cdn.jsdelivr.net/gh/google-deepmind/mujoco_menagerie@main/${makerDir}/${relPath}`;
      const localUrl = `/menagerie/${makerDir}/${relPath}`;
      const parentUrl = this.parentOrigin ? `${this.parentOrigin}/menagerie/${makerDir}/${relPath}` : null;

      const attempts = [githubUrl, cdnUrl];
      if (parentUrl) attempts.push(parentUrl);
      attempts.push(localUrl);

      // Same treatment as robotPacks: a stall timeout and retries. One attempt per
      // URL with no deadline meant a socket that opened and then delivered nothing
      // left this await pending forever, taking the whole robot load with it.
      let bytes;
      try {
        bytes = await fetchBytesWithRetry(fetch, attempts);
      } catch (e) {
        throw new Error(`Could not fetch asset ${makerDir}/${relPath}: ${e.message}`);
      }
      try { await cache.set(cacheKey, bytes); } catch (_) { /* cache write is optional */ }
      return bytes;
    };

    while (pendingXmls.length > 0) {
      const xmlFile = pendingXmls.shift();
      if (visitedXmls.has(xmlFile)) continue;
      visitedXmls.add(xmlFile);

      const bytes = await fetchBytes(xmlFile);
      const rawText = new TextDecoder('utf-8').decode(bytes);

      const patchedTex = robotPacks.stripFileTextures(rawText);
      const patchedKf = robotPacks.extractAndStripKeyframes(patchedTex.xml);
      if (patchedKf.homePose && !homePose) {
        homePose = patchedKf.homePose;
      }

      fetchedFiles.set(xmlFile, new TextEncoder().encode(patchedKf.xml));

      const parser = new DOMParser();
      const doc = parser.parseFromString(rawText, 'text/xml');

      const includes = doc.querySelectorAll('include');
      for (const inc of includes) {
        const fileAttr = inc.getAttribute('file');
        if (fileAttr && !visitedXmls.has(fileAttr)) {
          pendingXmls.push(fileAttr);
        }
      }

      let meshDir = '';
      const compiler = doc.querySelector('compiler');
      if (compiler) {
        meshDir = compiler.getAttribute('meshdir') || compiler.getAttribute('assetdir') || '';
      }

      const resolveAssetPath = (fileAttr) => {
        if (!fileAttr) return null;
        if (meshDir && !fileAttr.startsWith(meshDir)) {
          return `${meshDir}/${fileAttr}`.replace(/\/+/g, '/');
        }
        return fileAttr;
      };

      const meshes = doc.querySelectorAll('mesh');
      for (const m of meshes) {
        const f = resolveAssetPath(m.getAttribute('file'));
        if (f) assetFiles.add(f);
      }

      const skins = doc.querySelectorAll('skin');
      for (const s of skins) {
        const f = resolveAssetPath(s.getAttribute('file'));
        if (f) assetFiles.add(f);
      }

      const hfields = doc.querySelectorAll('hfield');
      for (const h of hfields) {
        const f = resolveAssetPath(h.getAttribute('file'));
        if (f) assetFiles.add(f);
      }
    }

    let doneCount = visitedXmls.size;
    const totalCount = visitedXmls.size + assetFiles.size;

    // Bounded parallelism (8 workers) for ultra-fast asset downloading
    const CONCURRENCY = 8;
    const queue = Array.from(assetFiles);
    // Failures are collected rather than swallowed. They used to go to console.warn
    // only, so the crawl "succeeded" with a mesh missing and MuJoCo then failed to
    // compile -- handing the user a diagnostic about an unresolvable asset reference
    // when the actual event was a failed download. Two very different fixes, and the
    // message pointed at the wrong one.
    const failedAssets = [];
    const workers = Array.from({ length: Math.min(CONCURRENCY, queue.length) }, async () => {
      for (;;) {
        const assetFile = queue.shift();
        if (!assetFile) return;
        try {
          const data = await fetchBytes(assetFile);
          fetchedFiles.set(assetFile, data);
        } catch (e) {
          failedAssets.push({ path: assetFile, message: String(e && e.message ? e.message : e) });
          console.warn(`[ParentBridge] could not fetch asset ${makerDir}/${assetFile}:`, e);
        }
        doneCount++;
        if (onProgress) {
          onProgress({ done: doneCount, total: totalCount, path: assetFile });
        }
      }
    });
    await Promise.all(workers);

    if (failedAssets.length) {
      const shown = failedAssets.slice(0, 3).map((f) => f.path).join(', ');
      const more = failedAssets.length > 3 ? `, and ${failedAssets.length - 3} more` : '';
      throw new Error(
        `${failedAssets.length} of ${totalCount} asset(s) failed to download for ${makerDir} `
        + `(${shown}${more}). The model was not loaded. This is a network problem, not a problem `
        + `with the model: check your connection and try again. First error: ${failedAssets[0].message}`,
      );
    }

    const rootDir = `/working/${makerDir}`;
    this._rmrf(rootDir);
    this._ensureDir(rootDir);

    for (const [relPath, fileData] of fetchedFiles.entries()) {
      // Second sink, second check — see fetchBytes. A map key that reached this
      // loop without passing safeRelativePath would write outside rootDir.
      const fullPath = `${rootDir}/${safeRelativePath(relPath)}`;
      this._ensureParentDirs(fullPath);
      FS.writeFile(fullPath, fileData);
    }

    return { homePose };
  }


  /** The snapshot-sized view of the active pack: an id and a commit, never bytes. */
  _packReference() {
    return this.robotPack ? { id: this.robotPack.id, commit: this.robotPack.commit } : null;
  }

  /** Pack-owned paths (relative to sceneDir) for the scene dir being asked about,
   *  or an empty set if the active pack belongs to some other scene. */
  _packPathsFor(sceneDir) {
    const pack = this.robotPack;
    if (!pack || pack.sceneDir !== sceneDir) return new Set();
    return new Set(pack.paths);
  }

  _setScript(script) {
    if (typeof window.setPythonScript !== 'function') return false;
    if (typeof window.applyPythonProposal === 'function') return window.applyPythonProposal(script);
    return window.setPythonScript(script) !== false;
  }

  async _currentModelStats() {
    if (!this.demo.model) return null;
    try {
      const { sceneWriter } = await this._agentModules();
      return sceneWriter.readModelStats(this.demo.model);
    } catch (e) {
      console.warn('[ParentBridge] could not read model stats:', e);
      return null;
    }
  }

  // ─── MEMFS helpers ────────────────────────────────────────────────────

  _walkFS(dir, onFile) {
    const FS = this.demo.mujoco.FS;
    if (!FS.analyzePath(dir).exists) return;
    const entries = FS.readdir(dir).filter((n) => n !== '.' && n !== '..');
    for (const name of entries) {
      const full = `${dir}/${name}`;
      const stat = FS.stat(full);
      if (FS.isDir(stat.mode)) this._walkFS(full, onFile);
      else onFile(full);
    }
  }

  _rmrf(dir) {
    const FS = this.demo.mujoco.FS;
    if (!FS.analyzePath(dir).exists) return;
    const entries = FS.readdir(dir).filter((n) => n !== '.' && n !== '..');
    for (const name of entries) {
      const full = `${dir}/${name}`;
      const stat = FS.stat(full);
      if (FS.isDir(stat.mode)) {
        this._rmrf(full);
        try { FS.rmdir(full); } catch (_) {}
      } else {
        try { FS.unlink(full); } catch (_) {}
      }
    }
  }

  _ensureDir(path) {
    const FS = this.demo.mujoco.FS;
    if (!path || path === '/' || FS.analyzePath(path).exists) return;
    const parent = path.substring(0, path.lastIndexOf('/'));
    if (parent && parent !== path) this._ensureDir(parent);
    try { FS.mkdir(path); } catch (e) {
      if (!FS.analyzePath(path).exists) throw e; // re-throw if it really failed
    }
  }

  _ensureParentDirs(path) {
    const lastSlash = path.lastIndexOf('/');
    if (lastSlash <= 0) return;
    this._ensureDir(path.substring(0, lastSlash));
  }

  _ensureSceneOption(sceneName, xmlPath) {
    const sceneSelector = document.getElementById('scene-selector');
    if (!sceneSelector) return;

    let existingOption = sceneSelector.querySelector(`option[value="${CSS.escape(xmlPath)}"]`);
    if (existingOption) {
      sceneSelector.value = xmlPath;
      return;
    }

    // Extract robot name from XML if possible
    let robotName = null;
    try {
      const FS = this.demo.mujoco.FS;
      const fullXmlPath = `/working/${xmlPath.replace(/^\/+/, '')}`;
      if (FS.analyzePath(fullXmlPath).exists) {
        const xmlContent = FS.readFile(fullXmlPath, { encoding: 'utf8' });
        const parser = new DOMParser();
        const xmlDoc = parser.parseFromString(xmlContent, 'text/xml');
        const mujocoElement = xmlDoc.querySelector('mujoco');
        if (mujocoElement && mujocoElement.getAttribute('model')) {
          robotName = mujocoElement.getAttribute('model').trim();
        }
      }
    } catch (e) {
      console.warn('[ParentBridge] failed to parse XML for robot name:', e);
    }

    if (!robotName) {
      robotName = xmlPath.startsWith('custom_scenes/') ? `Custom: ${sceneName}` : sceneName;
    }

    let customGroup = sceneSelector.querySelector('optgroup[label="Uploaded / Custom"]');
    if (!customGroup) {
      customGroup = document.createElement('optgroup');
      customGroup.label = 'Uploaded / Custom';
      sceneSelector.appendChild(customGroup);
    }

    const option = document.createElement('option');
    option.value = xmlPath;
    option.textContent = robotName;
    customGroup.appendChild(option);
    sceneSelector.value = xmlPath;
  }
}
