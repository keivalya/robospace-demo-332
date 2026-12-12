// The agent's tool surface: APPLY_SCENE / READ_SCENE, and snapshot schema v2.
//
//   npm run test:bridge
//
// This drives the real ParentBridge through real postMessage envelopes — the
// handlers are reached by delivering a message to the listener the constructor
// registered, not by calling them directly, so the dispatch, origin lock-in and
// reply-id plumbing are all under test.
//
// What is faked and why:
//   • MEMFS and the demo — stand-ins for Emscripten and three.js, not for logic
//     that lives in this repo.
//   • robotPacks.ensureRobotPack, in the two tests that need a pack — the real
//     one fetches 33-73 MB from a CDN. The real pack path is covered by
//     `npm run test:packs`, and the real compile path by `npm run test:scene`.
// Everywhere else the real sceneWriter runs, so path confinement, the entry-file
// check and compile-error propagation are exercised as shipped.
//
// Rendering is not covered here and cannot be: check APPLY_SCENE by hand with
// `await robospaceLoadRobot('stretch_3')`, which goes through the same
// writeGeneratedScene call.

// ─── browser stubs, installed before ParentBridge is imported ───────────────

const PARENT_ORIGIN = 'https://app.robospace.app';
const messageListeners = new Set();
let sent = [];

globalThis.window = {
  // `hostname` gates the dev-origin allowlist and `search` carries the bridge nonce,
  // so both are read by ParentBridge and both are mutated by the tests below.
  location: { search: '', origin: 'https://demo.robospace.app', hostname: 'localhost' },
  addEventListener: (type, fn) => { if (type === 'message') messageListeners.add(fn); },
  removeEventListener: (type, fn) => messageListeners.delete(fn),
  parent: { postMessage: (msg, origin) => sent.push({ msg, origin }) },
};
globalThis.document = { getElementById: () => null };
window.getPythonScript = () => 'print_model()';

const { ParentBridge } = await import('../examples/utils/ParentBridge.js');
const realSceneWriter = await import('../examples/utils/sceneWriter.js');
const { STARTER_SCRIPT } = await import('../examples/utils/starterProgram.js');

// ─── assertions ─────────────────────────────────────────────────────────────

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const eq = (got, want, m) => check(
  JSON.stringify(got) === JSON.stringify(want),
  `${m}${JSON.stringify(got) === JSON.stringify(want) ? '' : ` — got ${JSON.stringify(got)}, want ${JSON.stringify(want)}`}`,
);

// ─── fake MEMFS ─────────────────────────────────────────────────────────────
// Enough of the Emscripten FS surface for ParentBridge and sceneWriter.

function createFakeFS() {
  const files = new Map();
  const dirs = new Set(['/', '/working']);
  return {
    files,
    dirs,
    analyzePath: (p) => ({ exists: files.has(p) || dirs.has(p) }),
    mkdir: (p) => { dirs.add(p); },
    rmdir: (p) => { dirs.delete(p); },
    unlink: (p) => { files.delete(p); },
    writeFile: (p, data) => {
      files.set(p, typeof data === 'string' ? new TextEncoder().encode(data) : data);
    },
    readFile: (p, opts) => {
      const bytes = files.get(p);
      if (!bytes) throw new Error(`ENOENT: ${p}`);
      return opts?.encoding === 'utf8' ? new TextDecoder().decode(bytes) : bytes;
    },
    readdir: (p) => {
      const prefix = p.endsWith('/') ? p : `${p}/`;
      const names = new Set(['.', '..']);
      for (const key of [...files.keys(), ...dirs]) {
        if (!key.startsWith(prefix) || key === p) continue;
        names.add(key.slice(prefix.length).split('/')[0]);
      }
      return [...names];
    },
    stat: (p) => ({ mode: dirs.has(p) ? 0o040000 : 0o100000 }),
    isDir: (mode) => (mode & 0o170000) === 0o040000,
  };
}

// ─── fake model / simulation ────────────────────────────────────────────────

function fakeModel({ actuators = ['shoulder_pan', 'elbow'], joints = ['j0', 'j1'] } = {}) {
  // model.names is one packed buffer of NUL-terminated strings indexed by the
  // name_*adr tables — the layout readModelNames actually decodes.
  const bytes = [];
  const pack = (list) => list.map((name) => {
    const at = bytes.length;
    for (const b of new TextEncoder().encode(name)) bytes.push(b);
    bytes.push(0);
    return at;
  });
  const name_actuatoradr = pack(actuators);
  const name_jntadr = pack(joints);
  return {
    nq: 7, nv: 7, nu: actuators.length, nbody: 3, ngeom: 4, njnt: joints.length,
    names: new Uint8Array(bytes),
    name_actuatoradr,
    name_jntadr,
    getOptions: () => ({ timestep: 0.002 }),
  };
}

function fakeSimulation(model) {
  return {
    qpos: new Float64Array(model.nq),
    qvel: new Float64Array(model.nv),
    ctrl: new Float64Array(model.nu),
    step() {},
    forward() {},
    free() {},
  };
}

function createFakeDemo() {
  const fs = createFakeFS();
  const model = fakeModel();
  const demo = {
    mujoco: { FS: fs },
    params: { scene: 'universal_robots_ur5e/scene.xml', paused: false },
    model,
    simulation: fakeSimulation(model),
    mujoco_time: 0,
    camera: { position: { toArray: () => [1, 2, 3], fromArray() {} } },
    controls: { target: { toArray: () => [0, 0, 0], fromArray() {} }, update() {} },
    reloadScene: null,
    // test knobs
    compileError: null,
    reloadCount: 0,
  };
  // Mirrors main.js's reloadScene: the scene is captured from the argument when given
  // (callers used to pre-set params.scene and let the queued job read it later, which
  // meant an overlapping reload could load someone else's scene), and params.scene is
  // updated only once the load has actually succeeded.
  //
  // Like main.js it takes { homePose }: the load is finished with that pose
  // (spawnState.finishSceneLoad). This double writes the pose into qpos, as
  // applyHomePose does, records it as homePoseApplied, keeps the resulting state as the
  // spawn (spawnQpos) and the finishing options it was given (finishOpts), and
  // resetToSpawn() writes the spawn back, so tests assert the pose that results, not
  // only the argument that was passed.
  demo.homePoseApplied = null;
  demo.finishOpts = null;
  demo.spawnQpos = null;
  demo.resetToSpawn = () => {
    if (!demo.simulation || !demo.spawnQpos) return false;
    demo.simulation.qpos.set(demo.spawnQpos);
    return true;
  };
  demo.reloadScene = async (sceneOverride, opts = {}) => {
    const scene = sceneOverride ?? demo.params.scene;
    demo.reloadCount += 1;
    if (demo.compileError) {
      // Mirrors loadSceneFromURL on failure: the model is left null.
      demo.model = null;
      demo.simulation = null;
      const err = new Error(demo.compileError.message);
      err.code = 'MJCF_COMPILE_ERROR';
      err.mujocoDiagnostic = demo.compileError.diagnostic;
      throw err;
    }
    demo.model = fakeModel();
    demo.simulation = fakeSimulation(demo.model);
    demo.params.scene = scene;
    demo.finishOpts = opts;
    if (opts.homePose) {
      demo.homePoseApplied = opts.homePose;
      demo.simulation.qpos.set(opts.homePose.qpos);
    }
    demo.spawnQpos = Float64Array.from(demo.simulation.qpos);
  };
  return demo;
}

// ─── message plumbing ───────────────────────────────────────────────────────

let idCounter = 0;
const nextId = () => `t_${++idCounter}`;

/**
 * `source` defaults to window.parent because that is what a real browser sets for a
 * message posted by the embedder, and ParentBridge requires it: event.origin says
 * nothing about *which* window sent a message, so without the source check any other
 * frame on an allowlisted origin could impersonate the parent. Omitting it here
 * silently dropped every message and failed 43 assertions.
 */
function deliver(type, payload, { origin = PARENT_ORIGIN, id = nextId(), source = window.parent } = {}) {
  const event = { origin, source, data: { source: 'robospace', v: 1, type, id, payload } };
  for (const fn of messageListeners) fn(event);
  return id;
}

const repliesTo = (id) => sent.filter((s) => s.msg.id === id).map((s) => s.msg);
const typed = (type) => sent.filter((s) => s.msg.type === type).map((s) => s.msg);

async function waitForReply(id, { timeoutMs = 5000 } = {}) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    const hit = repliesTo(id)[0];
    if (hit) return hit;
    await new Promise((r) => setTimeout(r, 2));
  }
  return null;
}

/** Fresh bridge + demo, already past the HELLO handshake. */
let lastBridge = null;
function newBridge() {
  // DIRTY is debounced by 750 ms. Without this, a previous test's pending timer
  // fires into *this* test's buffer and makes DIRTY counts nondeterministic.
  if (lastBridge?._dirtyTimer) clearTimeout(lastBridge._dirtyTimer);
  messageListeners.clear();
  sent = [];
  const demo = createFakeDemo();
  const bridge = new ParentBridge(demo);
  deliver('HELLO', { parentOrigin: PARENT_ORIGIN, protocolVersion: 1 });
  lastBridge = bridge;
  return { bridge, demo };
}

const SCENE_XML = '<mujoco model="t"><worldbody><geom type="box" size="1 1 1"/></worldbody></mujoco>';

// ════════════════════════════════════════════════════════════════════════════

console.log('handshake');
{
  const { bridge } = newBridge();
  check(typed('READY').length === 1, 'HELLO from an allowed origin gets READY');
  check(bridge.parentOrigin === PARENT_ORIGIN, 'parent origin is locked in');
  sent = [];
  deliver('HELLO', { protocolVersion: 1 });
  check(typed('READY').length === 1, 'recreated parent bridge receives READY again');
  check(typed('READY')[0].payload.capabilities.includes('editor_state'), 'reconnect advertises editor state');
  sent = [];
  deliver('HELLO', {}, { origin: 'https://stranger.example' });
  check(typed('READY').length === 0, 'reconnect cannot change locked origin');
  window.location.search = '?bridgeNonce=reconnect_secret';
  deliver('HELLO', { bridgeNonce: 'wrong' });
  check(typed('READY').length === 0, 'reconnect still requires the original framing nonce');
  deliver('HELLO', { bridgeNonce: 'reconnect_secret' });
  check(typed('READY').length === 1, 'matching nonce reconnects the locked parent');
  window.location.search = '';
  bridge.robotPack = null;
}

{
  // Origin lock-in has to cover the new messages too, not just the old ones.
  const { bridge } = newBridge();
  sent = [];
  const id = deliver('APPLY_SCENE', { sceneName: 'x', files: [{ path: 'scene.xml', content: SCENE_XML }] },
    { origin: 'https://evil.example.com' });
  await new Promise((r) => setTimeout(r, 50));
  check(repliesTo(id).length === 0, 'APPLY_SCENE from a non-locked origin is ignored');
  bridge.robotPack = null;
}

// ─── framing controls ───────────────────────────────────────────────────────
// This allowlist is the ENTIRE framing control: the demo is served from GitHub
// Pages, so it cannot send frame-ancestors and any page may embed it. Whatever gets
// past these checks can read the user's scene files and Python script out of MEMFS.

console.log('\nframing controls');
{
  // Private-network dev origins. The negative case below is the one that matters --
  // a public IP must never be trusted -- so it sits next to a positive control on
  // the same code path, or it would pass for any reason at all (see the note in
  // CLAUDE.md about assertions that can only ever pass).
  for (const origin of [
    'http://10.0.0.237:3002',
    'http://192.168.1.14:3000',
    'http://172.16.5.9:3000',
    'http://172.31.255.255:80',
  ]) {
    messageListeners.clear();
    sent = [];
    const bridge = new ParentBridge(createFakeDemo());
    deliver('HELLO', { parentOrigin: origin }, { origin });
    check(typed('READY').length === 1, `HELLO from LAN origin ${origin} gets READY`);
    check(bridge.parentOrigin === origin, `${origin} is locked in`);
  }

  for (const origin of [
    'http://93.184.216.34:3002',   // public
    'http://172.15.0.1:3000',      // just below the 172.16/12 range
    'http://172.32.0.1:3000',      // just above it
    'http://11.0.0.1:3000',        // adjacent to 10/8
    'http://192.169.1.1:3000',     // adjacent to 192.168/16
    'https://10.0.0.237:3002',     // https is not a dev origin
  ]) {
    messageListeners.clear();
    sent = [];
    new ParentBridge(createFakeDemo());
    deliver('HELLO', { parentOrigin: origin }, { origin });
    check(typed('READY').length === 0, `HELLO from non-private origin ${origin} is refused`);
  }
}

{
  // event.origin identifies an origin, not a window. Another frame or an opener on
  // an allowlisted origin must not be able to pose as our embedder.
  messageListeners.clear();
  sent = [];
  const bridge = new ParentBridge(createFakeDemo());
  deliver('HELLO', { parentOrigin: PARENT_ORIGIN }, { source: { postMessage() {} } });
  await new Promise((r) => setTimeout(r, 20));
  check(typed('READY').length === 0, 'HELLO from a window that is not window.parent is ignored');
  check(bridge.parentOrigin === null, 'and no origin gets locked in');
}

{
  // A *.vercel.app preview has an unpredictable origin, so it cannot be allowlisted
  // without a wildcard — and a wildcard is not a restriction, since anyone can deploy
  // there. The nonce lives only in the URL we were framed with, so only our real
  // embedder knows it.
  window.location.search = '?bridgeNonce=secret123';
  try {
    messageListeners.clear();
    sent = [];
    const bridge = new ParentBridge(createFakeDemo());
    deliver('HELLO', { parentOrigin: PARENT_ORIGIN });
    await new Promise((r) => setTimeout(r, 20));
    check(typed('READY').length === 0, 'HELLO without the expected nonce is rejected');
    check(bridge.parentOrigin === null, 'and the origin stays unlocked');

    deliver('HELLO', { parentOrigin: PARENT_ORIGIN, bridgeNonce: 'wrong' });
    await new Promise((r) => setTimeout(r, 20));
    check(typed('READY').length === 0, 'HELLO with the wrong nonce is rejected');

    deliver('HELLO', { parentOrigin: PARENT_ORIGIN, bridgeNonce: 'secret123' });
    await new Promise((r) => setTimeout(r, 20));
    check(typed('READY').length === 1, 'HELLO with the right nonce is accepted');
  } finally {
    window.location.search = '';
  }
}

{
  // localhost and 127.0.0.1 were live in the production allowlist.
  window.location.hostname = 'demo.robospace.app';
  try {
    for (const origin of ['http://localhost:3000', 'http://127.0.0.1:8080', 'https://anyone.vercel.app']) {
      messageListeners.clear();
      sent = [];
      const bridge = new ParentBridge(createFakeDemo());
      deliver('HELLO', { parentOrigin: origin }, { origin });
      await new Promise((r) => setTimeout(r, 20));
      check(typed('READY').length === 0 && bridge.parentOrigin === null,
        `production rejects ${origin}`);
    }
    // The real parent origins must still work in production.
    messageListeners.clear();
    sent = [];
    const bridge = new ParentBridge(createFakeDemo());
    deliver('HELLO', { parentOrigin: PARENT_ORIGIN });
    await new Promise((r) => setTimeout(r, 20));
    check(typed('READY').length === 1 && bridge.parentOrigin === PARENT_ORIGIN,
      'production still accepts https://app.robospace.app');
  } finally {
    window.location.hostname = 'localhost';
  }
}

{
  // A *.vercel.app subdomain is free to register, so matching that pattern cannot
  // by itself be a trust decision — the nonce is what distinguishes our preview
  // deploy from a stranger's. Previously the wildcard sat in DEV_ORIGIN_ALLOWLIST,
  // where a parent presenting NO nonce was accepted on the origin check alone.
  const PREVIEW = 'https://robospace-git-feat-abc.vercel.app';

  messageListeners.clear();
  sent = [];
  const noNonce = new ParentBridge(createFakeDemo());
  deliver('HELLO', { parentOrigin: PREVIEW }, { origin: PREVIEW });
  await new Promise((r) => setTimeout(r, 20));
  check(typed('READY').length === 0 && noNonce.parentOrigin === null,
    'a vercel.app origin with no nonce is refused even off production');

  // Positive control: the same origin WITH the nonce must still connect, or this
  // has simply broken preview deploys rather than secured them.
  window.location.search = '?bridgeNonce=preview-secret';
  try {
    messageListeners.clear();
    sent = [];
    const withNonce = new ParentBridge(createFakeDemo());
    deliver('HELLO', { parentOrigin: PREVIEW, bridgeNonce: 'preview-secret' }, { origin: PREVIEW });
    await new Promise((r) => setTimeout(r, 20));
    check(typed('READY').length === 1 && withNonce.parentOrigin === PREVIEW,
      'and is accepted when it echoes the nonce from our URL');

    messageListeners.clear();
    sent = [];
    const wrongNonce = new ParentBridge(createFakeDemo());
    deliver('HELLO', { parentOrigin: PREVIEW, bridgeNonce: 'guessed' }, { origin: PREVIEW });
    await new Promise((r) => setTimeout(r, 20));
    check(typed('READY').length === 0 && wrongNonce.parentOrigin === null,
      'a wrong nonce from a vercel.app origin is refused');
  } finally {
    window.location.search = '';
  }
}

{
  // Off production, localhost must still connect or local development stops working.
  messageListeners.clear();
  sent = [];
  const bridge = new ParentBridge(createFakeDemo());
  deliver('HELLO', { parentOrigin: 'http://localhost:8001' }, { origin: 'http://localhost:8001' });
  await new Promise((r) => setTimeout(r, 20));
  check(typed('READY').length === 1, 'localhost is accepted when not the production deploy');
  check(bridge.parentOrigin === 'http://localhost:8001', 'and locks in as the counterparty');
}

console.log('\nAPPLY_SCENE — scene write');
{
  const { bridge, demo } = newBridge();
  const id = deliver('APPLY_SCENE', {
    sceneName: 'kitchen',
    files: [{ path: 'scene.xml', content: SCENE_XML }],
  });
  const reply = await waitForReply(id);
  check(reply?.type === 'SCENE_OK', 'valid scene replies SCENE_OK');
  eq(reply?.payload?.entryXmlPath, 'custom_scenes/kitchen/scene.xml', 'entryXmlPath defaults to scene.xml');
  eq(demo.params.scene, 'custom_scenes/kitchen/scene.xml', 'demo.params.scene points at the new scene');
  check(demo.mujoco.FS.files.has('/working/custom_scenes/kitchen/scene.xml'), 'scene.xml written to MEMFS');
  eq(reply?.payload?.modelStats?.nu, 2, 'modelStats carries nu');
  eq(reply?.payload?.modelStats?.actuatorNames, ['shoulder_pan', 'elbow'], 'modelStats carries actuator names');
  eq(reply?.payload?.robotPack, null, 'no robotPack reference when none was requested');
  bridge.robotPack = null;
}

{
  // The whole point of the repair loop: a compile failure must come back as a
  // reportable diagnostic, and must not leave the simulator unusable.
  const { bridge, demo } = newBridge();
  demo.compileError = { message: 'size 1 must have 3 values', diagnostic: 'Error: geom size' };
  const badId = deliver('APPLY_SCENE', {
    sceneName: 'kitchen',
    files: [{ path: 'scene.xml', content: '<mujoco/>' }],
  });
  const failure = await waitForReply(badId);
  check(failure?.type === 'ERROR', 'a broken scene replies ERROR');
  eq(failure?.payload?.code, 'MJCF_COMPILE_ERROR', 'error code is MJCF_COMPILE_ERROR');
  check(/size 1 must have 3 values/.test(failure?.payload?.message || ''), 'MuJoCo message reaches the parent');
  eq(failure?.payload?.mujocoDiagnostic, 'Error: geom size', 'raw diagnostic is forwarded');
  eq(failure?.payload?.recoverable, true, 'compile failures are marked recoverable');
  check(typed('DIRTY').length === 0, 'a failed apply does not mark the project dirty');

  demo.compileError = null;
  const goodId = deliver('APPLY_SCENE', {
    sceneName: 'kitchen',
    files: [{ path: 'scene.xml', content: SCENE_XML }],
  });
  const repaired = await waitForReply(goodId);
  check(repaired?.type === 'SCENE_OK', 'the next apply after a failure still succeeds (repair loop survives)');
  bridge.robotPack = null;
}

{
  // Untrusted paths are sceneWriter's job; what is asserted here is that the
  // bridge turns the refusal into an ERROR reply instead of an unhandled throw.
  const { bridge } = newBridge();
  const cases = [
    ['..', [{ path: 'scene.xml', content: SCENE_XML }], undefined, 'sceneName ".."'],
    ['ok', [{ path: '../../evil.xml', content: 'x' }], undefined, 'file path escaping the scene dir'],
    ['ok', [{ path: 'scene.xml', content: SCENE_XML }], '/etc/passwd', 'absolute entryXmlPath'],
    ['ok', [{ path: 'scene.xml', content: SCENE_XML }], 'nope.xml', 'entryXmlPath that was never written'],
  ];
  for (const [sceneName, files, entryXmlPath, label] of cases) {
    const id = deliver('APPLY_SCENE', { sceneName, files, entryXmlPath });
    const reply = await waitForReply(id);
    check(reply?.type === 'ERROR', `${label} → ERROR`);
    eq(reply?.payload?.code, 'APPLY_SCENE_FAILED', `${label} → APPLY_SCENE_FAILED`);
  }
  bridge.robotPack = null;
}

{
  const { bridge } = newBridge();
  const id = deliver('APPLY_SCENE', {});
  const reply = await waitForReply(id);
  check(reply?.type === 'ERROR', 'APPLY_SCENE with neither files nor script → ERROR');
  bridge.robotPack = null;
}

console.log('\nAPPLY_SCENE — script only');
{
  const { bridge, demo } = newBridge();
  let written = null;
  window.setPythonScript = (s) => { written = s; };
  const before = demo.reloadCount;
  const id = deliver('APPLY_SCENE', { script: 'print("hi")' });
  const reply = await waitForReply(id);
  check(reply?.type === 'SCENE_OK', 'script-only apply replies SCENE_OK');
  eq(reply?.payload?.scriptOnly, true, 'reply is flagged scriptOnly');
  eq(written, 'print("hi")', 'script reaches the Python editor');
  eq(demo.reloadCount, before, 'script-only apply does not recompile');
  check(reply?.payload?.modelStats?.nu === 2, 'script-only reply still reports modelStats');
  delete window.setPythonScript;
  bridge.robotPack = null;
}

{
  const { bridge } = newBridge();
  delete window.setPythonScript;
  const id = deliver('APPLY_SCENE', { script: 'x = 1' });
  const reply = await waitForReply(id);
  check(reply?.type === 'ERROR', 'script-only apply fails loudly when the editor is not ready');
  bridge.robotPack = null;
}

console.log('\nREAD_SCENE');
{
  const { bridge } = newBridge();
  const applyId = deliver('APPLY_SCENE', {
    sceneName: 'kitchen',
    files: [{ path: 'scene.xml', content: SCENE_XML }, { path: 'notes.txt', content: 'hello' }],
  });
  await waitForReply(applyId);

  const id = deliver('READ_SCENE', {});
  const reply = await waitForReply(id);
  check(reply?.type === 'SCENE_TEXT', 'READ_SCENE replies SCENE_TEXT');
  eq(reply?.payload?.content, SCENE_XML, 'READ_SCENE returns the scene XML verbatim');
  eq(reply?.payload?.entryXmlPath, 'custom_scenes/kitchen/scene.xml', 'READ_SCENE reports the entry path');
  eq([...(reply?.payload?.files || [])].sort(), ['notes.txt', 'scene.xml'], 'READ_SCENE lists generated files');

  // Pack files belong to the robot, not the agent; they must not be listed.
  bridge.robotPack = { id: 'stretch_3', commit: 'deadbeef', sceneDir: 'custom_scenes/kitchen', paths: ['notes.txt'] };
  const id2 = deliver('READ_SCENE', {});
  const reply2 = await waitForReply(id2);
  eq(reply2?.payload?.files, ['scene.xml'], 'READ_SCENE excludes robot-pack files');
  bridge.robotPack = null;
}

{
  const { bridge, demo } = newBridge();
  demo.params.scene = 'custom_scenes/gone/scene.xml';
  const id = deliver('READ_SCENE', {});
  const reply = await waitForReply(id);
  check(reply?.type === 'ERROR', 'READ_SCENE on a missing file replies ERROR');
  eq(reply?.payload?.code, 'READ_SCENE_FAILED', 'error code is READ_SCENE_FAILED');
  bridge.robotPack = null;
}

console.log('\nSCENE_PROGRESS');
{
  // Regression guard. simBridge resolves any inbound message whose id matches a
  // pending request, so a progress message echoing the request id would settle
  // the APPLY_SCENE promise early with a progress payload.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    robotPacks: { MENAGERIE_COMMIT: 'c0ffee', ensureRobotPack: async () => ({}) },
    sceneWriter: {
      ...realSceneWriter,
      writeGeneratedScene: async (d, spec) => {
        for (let i = 1; i <= 3; i++) {
          spec.onProgress({ done: i, total: 3, bytes: i * 10, totalBytes: 30, path: `a${i}.obj` });
        }
        d.params.scene = 'custom_scenes/kitchen/scene.xml';
        return {
          entryXmlPath: 'custom_scenes/kitchen/scene.xml',
          sceneDir: 'custom_scenes/kitchen',
          modelStats: realSceneWriter.readModelStats(d.model),
          patched: [], homePose: null, settled: { steps: 0, seconds: 0, atRest: true },
          robotPack: spec.robotPack, packPaths: ['stretch.xml', 'assets/base.obj'],
        };
      },
    },
  });

  const id = deliver('APPLY_SCENE', {
    sceneName: 'kitchen', robotPack: 'stretch_3',
    files: [{ path: 'scene.xml', content: SCENE_XML }],
  });
  const reply = await waitForReply(id);
  const progress = typed('SCENE_PROGRESS');
  check(progress.length > 0, 'progress is reported during a pack fetch');
  check(progress.every((m) => m.id !== id), 'SCENE_PROGRESS never reuses the request id');
  eq(progress.map((m) => m.payload.requestId).filter((r) => r === id).length, progress.length,
    'SCENE_PROGRESS correlates via payload.requestId');
  eq(progress.at(-1)?.payload?.done, 3, 'the final file always reports, throttling notwithstanding');
  check(reply?.type === 'SCENE_OK', 'the real reply still arrives after progress');
  eq(reply?.payload?.robotPack, { id: 'stretch_3', commit: 'c0ffee' },
    'SCENE_OK carries the pack reference');
  eq(bridge.robotPack?.paths, ['stretch.xml', 'assets/base.obj'], 'bridge remembers the pack file list');
  void demo;
}

console.log('\nDIRTY');
{
  const { bridge } = newBridge();
  const id = deliver('APPLY_SCENE', {
    sceneName: 'kitchen', files: [{ path: 'scene.xml', content: SCENE_XML }],
  });
  await waitForReply(id);
  // DIRTY is debounced by 750 ms; this is what hands the result to autosave.
  await new Promise((r) => setTimeout(r, 900));
  const dirty = typed('DIRTY');
  check(dirty.length === 1, 'a successful apply emits DIRTY for the existing autosave chain');
  eq(dirty[0]?.payload?.reason, 'agent', 'DIRTY is tagged "agent"');
  bridge.robotPack = null;
}

console.log('\nsnapshot v2 — serialize');
{
  const { bridge, demo } = newBridge();
  const FS = demo.mujoco.FS;
  demo.params.scene = 'custom_scenes/kitchen/scene.xml';
  FS.dirs.add('/working/custom_scenes');
  FS.dirs.add('/working/custom_scenes/kitchen');
  FS.dirs.add('/working/custom_scenes/kitchen/assets');
  FS.writeFile('/working/custom_scenes/kitchen/scene.xml', SCENE_XML);
  FS.writeFile('/working/custom_scenes/kitchen/stretch.xml', '<mujoco/>');
  FS.writeFile('/working/custom_scenes/kitchen/assets/base.obj', new Uint8Array([1, 2, 3]));

  const snapNoPack = bridge.serializeSnapshot();
  eq(snapNoPack.schemaVersion, 3, 'snapshots are written at schemaVersion 3');
  demo.params.paused = true; demo.pausedBy = 'user';
  eq(bridge.serializeSnapshot().ui?.paused, true, 'a pause the user chose is saved (control)');
  demo.pausedBy = 'fault';
  eq(bridge.serializeSnapshot().ui?.paused, false, 'a pause a fault imposed is not saved: the project would reopen frozen');
  demo.params.paused = false; demo.pausedBy = null;
  eq(snapNoPack.robotPack, null, 'no pack reference when no pack is active');
  eq(snapNoPack.files.length, 3, 'without a pack every file is inlined, as in v1');

  bridge.robotPack = {
    id: 'stretch_3', commit: 'abc123', sceneDir: 'custom_scenes/kitchen',
    paths: ['stretch.xml', 'assets/base.obj'],
  };
  const snap = bridge.serializeSnapshot();
  eq(snap.robotPack, { id: 'stretch_3', commit: 'abc123' }, 'the pack is stored as a reference');
  eq(snap.files.map((f) => f.path), ['custom_scenes/kitchen/scene.xml'],
    'pack files are excluded — this is what keeps the snapshot from being 73 MB');

  // Stale-reference guard: the user switched away to another scene.
  demo.params.scene = 'custom_scenes/other/scene.xml';
  FS.dirs.add('/working/custom_scenes/other');
  FS.writeFile('/working/custom_scenes/other/scene.xml', SCENE_XML);
  const other = bridge.serializeSnapshot();
  eq(other.robotPack, null, 'a pack from a different scene dir is not referenced');
  eq(other.files.length, 1, 'and its files are not excluded from the new scene');
  bridge.robotPack = null;
}

console.log('\nsingle-flight');
{
  // writeGeneratedScene starts with rmrf of the scene dir, so a second concurrent
  // apply deletes the first's files. Reject rather than queue.
  const { bridge } = newBridge();
  let release;
  const gate = new Promise((r) => { release = r; });
  bridge._agentModulesPromise = Promise.resolve({
    robotPacks: { MENAGERIE_COMMIT: 'c0ffee', ensureRobotPack: async () => ({}) },
    sceneWriter: {
      ...realSceneWriter,
      writeGeneratedScene: async (d) => {
        await gate;
        return {
          entryXmlPath: 'custom_scenes/kitchen/scene.xml', sceneDir: 'custom_scenes/kitchen',
          modelStats: realSceneWriter.readModelStats(d.model),
          patched: [], homePose: null, settled: { steps: 0, seconds: 0, atRest: true },
          robotPack: null, packPaths: [],
        };
      },
    },
  });

  const firstId = deliver('APPLY_SCENE', { sceneName: 'kitchen', files: [{ path: 'scene.xml', content: SCENE_XML }] });
  await new Promise((r) => setTimeout(r, 20));
  const secondId = deliver('APPLY_SCENE', { sceneName: 'kitchen', files: [{ path: 'scene.xml', content: SCENE_XML }] });
  const rejected = await waitForReply(secondId);
  check(rejected?.type === 'ERROR', 'a concurrent APPLY_SCENE is refused');
  eq(rejected?.payload?.code, 'SCENE_BUSY', 'refusal is tagged SCENE_BUSY, not a compile error');
  eq(rejected?.payload?.recoverable, true, 'and marked recoverable so the caller retries');

  release();
  const first = await waitForReply(firstId);
  check(first?.type === 'SCENE_OK', 'the first apply still completes');

  // The lock must clear, or one busy apply wedges the bridge forever.
  const thirdId = deliver('APPLY_SCENE', { sceneName: 'kitchen', files: [{ path: 'scene.xml', content: SCENE_XML }] });
  const third = await waitForReply(thirdId);
  check(third?.type === 'SCENE_OK', 'a later apply succeeds once the lock clears');
  bridge.robotPack = null;
}

{
  // A script-only apply touches no files, so it must not be blocked by the lock.
  const { bridge } = newBridge();
  window.setPythonScript = () => {};
  bridge._applyInFlight = true;
  const id = deliver('APPLY_SCENE', { script: 'x = 1' });
  const reply = await waitForReply(id);
  check(reply?.type === 'SCENE_OK', 'a script-only apply is not gated by the scene lock');
  delete window.setPythonScript;
  bridge._applyInFlight = false;
  bridge.robotPack = null;
}

console.log('\nsnapshot path confinement');
{
  // applySnapshot was the one MEMFS write path that bypassed sceneWriter's guards.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: { MENAGERIE_COMMIT: 'abc123', ensureRobotPack: async () => ({}) },
  });

  const rejects = async (snap, label) => {
    let threw = false;
    try { await bridge.applySnapshot(snap); } catch (_) { threw = true; }
    check(threw, label);
  };

  // `custom_scenes/..` used to become the rmrf target — i.e. all of /working.
  await rejects({
    schemaVersion: 2, sceneName: 'x', entryXmlPath: 'custom_scenes/../evil.xml', files: [],
  }, 'entryXmlPath escaping via ".." is refused before anything is deleted');
  await rejects({
    schemaVersion: 2, sceneName: 'x', entryXmlPath: 'custom_scenes/./scene.xml', files: [],
  }, 'entryXmlPath with a "." segment is refused');
  await rejects({
    schemaVersion: 2, sceneName: 'x', entryXmlPath: 'custom_scenes/kitchen', files: [],
  }, 'entryXmlPath with no filename is refused');
  // files[].path stripped only leading slashes, so ".." passed straight through.
  await rejects({
    schemaVersion: 2, sceneName: 'kitchen', entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    files: [{ path: 'custom_scenes/kitchen/../../evil.xml', encoding: 'utf8', content: 'x' }],
  }, 'a file path escaping the scene dir is refused');
  await rejects({
    schemaVersion: 2, sceneName: 'kitchen', entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    files: [{ path: '/etc/passwd', encoding: 'utf8', content: 'x' }],
  }, 'an absolute file path is refused');

  check(!demo.mujoco.FS.files.has('/working/evil.xml'), 'nothing was written outside the scene dir');

  // And the ordinary shape still loads.
  await bridge.applySnapshot({
    schemaVersion: 2, sceneName: 'kitchen', entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
    sim: null,
  });
  check(demo.mujoco.FS.files.has('/working/custom_scenes/kitchen/scene.xml'),
    'a well-formed snapshot still applies');
  eq(demo.params.scene, 'custom_scenes/kitchen/scene.xml', 'and selects its scene');
}

console.log('\npack id confinement');
{
  // snapshotSceneDir() only ever guarded the custom_scenes/ branch — it returns
  // null for everything else, and THAT is the branch whose directory came from
  // snap.robotPack.id or entryXmlPath.split('/')[0]. Neither was validated, so a
  // packId of ".." made the rmrf below target /working/.., the MEMFS root.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ROBOT_MANIFESTS: { franka_panda: {} },
      ensureRobotPack: async () => ({ homePose: null, paths: [] }),
    },
  });

  // Positive control first. Without it, every assertion below would pass just as
  // happily if applySnapshot had started throwing on everything.
  await bridge.applySnapshot({
    schemaVersion: 2, sceneName: 'panda', entryXmlPath: 'franka_panda/scene.xml',
    robotPack: { id: 'franka_panda', commit: 'abc123' }, files: [], sim: null,
  });
  eq(demo.params.scene, 'franka_panda/scene.xml', 'a legitimate pack id still loads');

  const rejects = async (snap, label) => {
    let threw = false;
    try { await bridge.applySnapshot(snap); } catch (_) { threw = true; }
    check(threw, label);
  };

  await rejects({
    schemaVersion: 2, sceneName: 'x', entryXmlPath: 'anything/scene.xml',
    robotPack: { id: '..' }, files: [],
  }, 'a robotPack.id of ".." is refused before anything is deleted');
  await rejects({
    schemaVersion: 2, sceneName: 'x', entryXmlPath: '../evil/scene.xml', files: [],
  }, 'a packId derived from a ".." entryXmlPath segment is refused');
  await rejects({
    schemaVersion: 2, sceneName: 'x', entryXmlPath: 'anything/scene.xml',
    robotPack: { id: 'a/b' }, files: [],
  }, 'a robotPack.id containing a slash is refused');
}

{
  // makerDir reaches both _rmrf and the raw.githubusercontent URL, so "../.." there
  // walked the fetch up to an arbitrary repository whose XML then gets compiled.
  const { bridge } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: { MENAGERIE_COMMIT: 'abc', ROBOT_MANIFESTS: {}, createIdbCache: () => ({ get: async () => null, set: async () => {} }) },
  });

  for (const dir of ['..', '../../attacker/evil/main', 'a/b']) {
    let threw = false;
    try { await bridge._fetchAndWriteMenagerieRobot(dir, 'scene.xml', null); } catch (_) { threw = true; }
    check(threw, `_fetchAndWriteMenagerieRobot refuses a maker dir of "${dir}"`);
  }
}

{
  // LOAD_PROJECT coalesces instead of rejecting: StrictMode legitimately doubles it.
  const { bridge } = newBridge();
  let calls = 0;
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: { MENAGERIE_COMMIT: 'abc123', ensureRobotPack: async () => ({}) },
  });
  const snap = {
    schemaVersion: 2, sceneName: 'kitchen', entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
    sim: null,
  };
  const realApply = bridge.applySnapshot.bind(bridge);
  bridge.applySnapshot = async (s) => { calls++; return realApply(s); };

  const a = deliver('LOAD_PROJECT', { projectId: 'p', snapshot: snap });
  const b = deliver('LOAD_PROJECT', { projectId: 'p', snapshot: snap });
  const [ra, rb] = [await waitForReply(a), await waitForReply(b)];
  eq(ra?.type, 'LOAD_PROJECT_OK', 'the first LOAD_PROJECT succeeds');
  eq(rb?.type, 'LOAD_PROJECT_OK', 'the concurrent duplicate also succeeds');
  eq(calls, 1, 'but the snapshot was applied only once');
  check(typed('SCENE_PROGRESS').length > 0,
    'a progress beat is emitted even on a cache hit, so the idle timeout re-arms');
}

console.log('\nsnapshot v2 — apply');
{
  // v1 snapshots predate the registry and must keep loading untouched.
  const { bridge, demo } = newBridge();
  let packCalls = 0;
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: { MENAGERIE_COMMIT: 'abc123', ensureRobotPack: async () => { packCalls++; return {}; } },
  });

  await bridge.applySnapshot({
    schemaVersion: 1,
    sceneName: 'legacy',
    entryXmlPath: 'custom_scenes/legacy/scene.xml',
    files: [{ path: 'custom_scenes/legacy/scene.xml', encoding: 'utf8', content: SCENE_XML }],
    script: '',
    sim: null,
  });
  eq(packCalls, 0, 'a v1 snapshot never calls ensureRobotPack');
  check(demo.mujoco.FS.files.has('/working/custom_scenes/legacy/scene.xml'), 'v1 files are written');
  eq(demo.params.scene, 'custom_scenes/legacy/scene.xml', 'v1 snapshot selects its scene');
  eq(bridge.robotPack, null, 'v1 leaves no pack reference');
}

{
  const { bridge, demo } = newBridge();
  const order = [];
  let seenArgs = null;
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ensureRobotPack: async (mujoco, packId, sceneDir) => {
        order.push('pack');
        seenArgs = { packId, sceneDir };
        // The pack ships its own robot XML into the scene dir.
        mujoco.FS.writeFile(`/working/${sceneDir}/stretch.xml`, '<mujoco/>');
        return { entry: 'stretch.xml', paths: ['stretch.xml'], patched: [], homePose: { qpos: [0.5], ctrl: [] } };
      },
    },
  });

  const originalWrite = demo.mujoco.FS.writeFile;
  demo.mujoco.FS.writeFile = (p, d) => {
    if (p.endsWith('scene.xml')) order.push('files');
    return originalWrite(p, d);
  };

  await bridge.applySnapshot({
    schemaVersion: 2,
    sceneName: 'kitchen',
    entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    robotPack: { id: 'stretch_3', commit: 'abc123' },
    files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
    script: '',
    sim: null,
  });

  eq(seenArgs, { packId: 'stretch_3', sceneDir: 'custom_scenes/kitchen' },
    'v2 re-fetches the pack into the scene dir');
  eq(order, ['pack', 'files'], 'the pack lands before files[], so a generated file wins a collision');
  eq(bridge.robotPack?.id, 'stretch_3', 'the restored pack is remembered for the next snapshot');
  eq(bridge.robotPack?.paths, ['stretch.xml'], 'and so is its file list');
  eq(demo.homePoseApplied, { qpos: [0.5], ctrl: [] },
    'with no saved sim state the pack home pose is applied (the keyframe was stripped at fetch)');
  check(demo.mujoco.FS.files.has('/working/custom_scenes/kitchen/stretch.xml'), 'pack files are present again');
}

{
  // A Menagerie robot lives in its maker folder, which is not its pack id for the
  // curated packs. Restoring used to derive the folder from the pack id: Panda's
  // files went to /working/franka_panda and the compile read franka_emika_panda/.
  const { bridge, demo } = newBridge();
  let seen = null;
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ROBOT_MANIFESTS: { franka_panda: {} },
      packCommit: () => 'abc123',
      ensureRobotPack: async (mujoco, packId, sceneDir, opts) => {
        seen = { packId, sceneDir, includeScene: !!opts?.includeScene };
        mujoco.FS.writeFile(`/working/${sceneDir}/scene.xml`, SCENE_XML);
        return { entry: 'panda.xml', scene: 'scene.xml', paths: ['panda.xml', 'scene.xml'], patched: [], homePose: null };
      },
    },
  });
  await bridge.applySnapshot({
    schemaVersion: 3, sceneName: 'franka_emika_panda', entryXmlPath: 'franka_emika_panda/scene.xml',
    robotPack: { id: 'franka_panda', commit: 'abc123' }, files: [], script: '', sim: null,
  });
  eq(seen, { packId: 'franka_panda', sceneDir: 'franka_emika_panda', includeScene: true },
    'a Menagerie scene restores its pack into the maker folder, with Menagerie\'s own scene');
  eq(demo.params.scene, 'franka_emika_panda/scene.xml', 'and loads the scene it saved');
  eq(bridge.serializeSnapshot().robotPack, { id: 'franka_panda', commit: 'abc123' },
    'saving it again references the same pack');

  // main.js reloads an already-written robot without coming through the bridge, so
  // robotPack can name the previous robot. The snapshot must follow the folder.
  bridge.robotPack = { id: 'stretch_3', commit: 'def456', sceneDir: 'hello_robot_stretch_3', paths: [] };
  demo.params.scene = 'franka_emika_panda/scene.xml';
  eq(bridge.serializeSnapshot().robotPack, { id: 'franka_panda', commit: 'abc123' },
    'a stale robotPack from another robot is not saved with this one');
  demo.params.scene = 'unitree_go2/scene.xml';
  eq(bridge.serializeSnapshot().robotPack, { id: 'unitree_go2', commit: 'main' },
    'a folder never loaded through a pack keeps the old crawler reference');

  let refused = false;
  try {
    await bridge.applySnapshot({ schemaVersion: 3, entryXmlPath: '../scene.xml', robotPack: { id: 'franka_panda' }, files: [] });
  } catch (_) { refused = true; }
  check(refused, 'a maker folder of ".." is refused before anything is deleted');
}

{
  // Saved state beats the home pose — it is where the user actually left off. The
  // load is still finished in the home pose, because that is the spawn Reset returns
  // to; the saved state is written over it afterwards.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ensureRobotPack: async () => ({ entry: 'stretch.xml', paths: [], patched: [], homePose: { qpos: [0.5], ctrl: [] } }),
    },
  });

  await bridge.applySnapshot({
    schemaVersion: 2,
    sceneName: 'kitchen',
    entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    robotPack: { id: 'stretch_3', commit: 'abc123' },
    files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
    sim: { qpos: Array(7).fill(0.25), qvel: Array(7).fill(0), ctrl: [0, 0] },
  });
  eq(demo.homePoseApplied, { qpos: [0.5], ctrl: [] }, 'the load is finished in the home pose (the spawn Reset returns to)');
  eq(demo.spawnQpos[0], 0.5, 'and the spawn recorded is that pose');
  eq(demo.simulation.qpos[0], 0.25, 'saved sim state takes precedence over the home pose: saved qpos is restored');
  eq([demo.finishOpts.snap, demo.finishOpts.settle], [true, {}],
    'a generated scene a pack leads is finished as one: snapped if it floats, settled');
}

{
  // A snapshot whose state no longer fits the model used to leave the robot at
  // qpos0; now it falls back to the home pose.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ensureRobotPack: async () => ({ entry: 'stretch.xml', paths: [], patched: [], homePose: { qpos: [0.5], ctrl: [] } }),
    },
  });

  // The size mismatch is the point of this test, so the warning it logs is
  // expected output — capture it rather than letting a stack trace print as if
  // something had gone wrong.
  const realWarn = console.warn;
  let warned = 0;
  console.warn = () => { warned++; };
  try {
    await bridge.applySnapshot({
      schemaVersion: 2,
      sceneName: 'kitchen',
      entryXmlPath: 'custom_scenes/kitchen/scene.xml',
      robotPack: { id: 'stretch_3', commit: 'abc123' },
      files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
      sim: { qpos: Array(999).fill(0.25) },   // oversized: .set() throws
    });
  } finally {
    console.warn = realWarn;
  }
  check(warned > 0, 'a mismatched saved state is reported, not swallowed');
  eq(demo.simulation.qpos[0], 0.5, 'a mismatched saved state degrades to the home pose rather than qpos0');
}

{
  // The partial case: qpos fits, ctrl does not (a pack bump changed nu). The saved
  // qpos is written before ctrl throws, so without a fallback the robot is left half
  // in the saved state. It goes back to the spawn instead.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ensureRobotPack: async () => ({ entry: 'stretch.xml', paths: [], patched: [], homePose: { qpos: [0.5], ctrl: [] } }),
    },
  });
  const realWarn = console.warn;
  console.warn = () => {};
  try {
    await bridge.applySnapshot({
      schemaVersion: 2,
      sceneName: 'kitchen',
      entryXmlPath: 'custom_scenes/kitchen/scene.xml',
      robotPack: { id: 'stretch_3', commit: 'abc123' },
      files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
      sim: { qpos: Array(7).fill(0.25), ctrl: Array(999).fill(0) },
    });
  } finally {
    console.warn = realWarn;
  }
  eq(demo.simulation.qpos[0], 0.5, 'a saved state that fails halfway is not left half written: back to the spawn');
}

for (const [len, fits] of [[5, false], [7, true]]) {
  // A saved qpos SHORTER than the model: TypedArray.set does not throw for that, it
  // writes a prefix and shifts nothing else, so the model's later slots keep values
  // that belong to other joints. It must be refused like the longer case. The control
  // (the right length) must restore.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ensureRobotPack: async () => ({ entry: 'stretch.xml', paths: [], patched: [], homePose: { qpos: [0.5], ctrl: [] } }),
    },
  });
  const realWarn = console.warn;
  let warned = 0;
  console.warn = () => { warned++; };
  try {
    await bridge.applySnapshot({
      schemaVersion: 2,
      sceneName: 'kitchen',
      entryXmlPath: 'custom_scenes/kitchen/scene.xml',
      robotPack: { id: 'stretch_3', commit: 'abc123' },
      files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
      sim: { qpos: Array(len).fill(0.25) },
    });
  } finally {
    console.warn = realWarn;
  }
  if (fits) {
    eq(demo.simulation.qpos[0], 0.25, 'control: a saved qpos of the right length is restored');
  } else {
    check(warned > 0 && demo.simulation.qpos[0] === 0.5,
      'a saved qpos shorter than the model is refused, not written as a prefix: back to the spawn');
  }
}

{
  // A pack with no home pose (25 of 70 have none) is restored with homePose: null
  // said out loud. Left out, main.js would fall back to the pose recorded for this
  // scene path, which may be another robot's: the room folders alternate between
  // robots. Someone's own scene (no pack) starts as written: no snap, no settle.
  const { bridge, demo } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ensureRobotPack: async () => ({ entry: 'so101.xml', paths: [], patched: [], homePose: null }),
    },
  });
  await bridge.applySnapshot({
    schemaVersion: 2,
    sceneName: 'kitchen',
    entryXmlPath: 'custom_scenes/kitchen/scene.xml',
    robotPack: { id: 'robotstudio_so101', commit: 'abc123' },
    files: [{ path: 'custom_scenes/kitchen/scene.xml', encoding: 'utf8', content: SCENE_XML }],
  });
  check(Object.prototype.hasOwnProperty.call(demo.finishOpts, 'homePose') && demo.finishOpts.homePose === null,
    'a pack without a home pose is restored with homePose: null, explicitly');

  const own = newBridge();
  await own.bridge.applySnapshot({
    schemaVersion: 2,
    sceneName: 'drop',
    entryXmlPath: 'custom_scenes/drop/scene.xml',
    robotPack: null,
    files: [{ path: 'custom_scenes/drop/scene.xml', encoding: 'utf8', content: SCENE_XML }],
  });
  eq([own.demo.finishOpts.homePose, own.demo.finishOpts.snap, own.demo.finishOpts.settle], [null, false, 0],
    'someone\'s own scene (no pack) is restored as written: no pose, no snap, no settle');
}

console.log('\nrobot load must not destroy the user script');
{
  // Picking a robot from the Scene dropdown used to call resetPythonScript()
  // unconditionally. That overwrote the editor, localStorage, and — because
  // setCode fires emitDirty, which the parent's dirty subscription turns into an
  // autosave — the saved project in Firestore. Permanent loss of saved work.
  const { bridge } = newBridge();
  bridge._agentModulesPromise = Promise.resolve({
    sceneWriter: realSceneWriter,
    robotPacks: {
      MENAGERIE_COMMIT: 'abc123',
      ROBOT_MANIFESTS: { franka_panda: {} },
      ensureRobotPack: async () => ({ homePose: null, paths: [], entry: 'scene.xml' }),
    },
  });

  const DEFAULT = 'import time\n# starter script\n';
  let currentScript = DEFAULT;
  const resetCalls = [];
  globalThis.window = globalThis.window || {};
  globalThis.window.getPythonScript = () => currentScript;
  globalThis.window.setPythonScript = (s) => { currentScript = s; };
  // Stands in for pythonIntegration's real implementation, honouring the flag the
  // same way: refuse when the editor holds anything but untouched starter content.
  globalThis.window.resetPythonScript = (options = {}) => {
    resetCalls.push(options);
    if (options?.onlyIfUntouched && currentScript.trim() !== DEFAULT.trim()) return false;
    currentScript = DEFAULT;
    return true;
  };

  const loadRobot = async () => {
    const id = deliver('LOAD_MENAGERIE_ROBOT', {
      robot: { robotId: 'franka_panda', dir: 'franka_panda', xml_path: 'franka_panda/scene.xml' },
    });
    await waitForReply(id);
  };

  // POSITIVE CONTROL. Without this, every assertion below would pass just as
  // happily if the handler had stopped calling resetPythonScript at all — or
  // stopped running entirely.
  await loadRobot();
  eq(resetCalls.length, 1, 'loading a robot still calls resetPythonScript');
  eq(resetCalls[0]?.onlyIfUntouched, true, 'and asks it to spare edited content');
  eq(currentScript, DEFAULT, 'an untouched starter script is still reset');

  // The regression itself.
  const userScript = 'robot.arm.move_to([0.4, 0.0, 0.25])  # my work';
  currentScript = userScript;
  await loadRobot();
  eq(currentScript, userScript, 'a user-edited script SURVIVES loading a robot');

  // A cold editor queues a minimal fresh state, without changing saved user work.
  const freshId = deliver('NEW_PROJECT', { projectId: 'fresh' });
  await waitForReply(freshId);
  eq(window.__robospacePendingEditorState.editor.python, STARTER_SCRIPT, 'cold new project queues the short UR5e IK starter');
  ok(STARTER_SCRIPT.startsWith('print("Hello, RoboSpace!")\n'), 'starter greets the user first');
  ok(STARTER_SCRIPT.includes('robot.arm.move_to('), 'starter demonstrates an IK arm move');
  eq(window.__robospacePendingEditorState.editor.mode, 'python', 'new projects start in Python mode');
  eq(currentScript, userScript, 'cold reset does not touch the prior editor buffer');
  let restoredFresh;
  window.restoreEditorState = state => { restoredFresh = state; };
  const warmId = deliver('NEW_PROJECT', { projectId: 'fresh-warm' });
  await waitForReply(warmId);
  eq(restoredFresh.python, STARTER_SCRIPT, 'warm new project restores the same minimal starter');
  eq(window.__robospacePendingEditorState, undefined, 'warm reset clears queued editor state');
  delete window.restoreEditorState;

  delete globalThis.window.resetPythonScript;
  delete globalThis.window.getPythonScript;
  delete globalThis.window.setPythonScript;
}

console.log('\nstructured blocks and editor state');
{
  const { demo, bridge } = newBridge();
  delete window.__robospacePendingEditorState;
  let applied = null;
  window.applyBlockProgram = program => { applied = program; };
  const program = { version: 1, statements: [{ type: 'robospace_sleep', fields: { SECONDS: 0.2 } }] };
  const id = deliver('APPLY_SCENE', { blocks: program });
  await waitForReply(id);
  eq(repliesTo(id)[0]?.type, 'SCENE_OK', 'valid block proposal is accepted');
  eq(applied, program, 'the structured workspace reaches the editor');
  eq(repliesTo(id)[0]?.payload.blocksOnly, true, 'block proposal does not recompile or execute a controller');
  const previous = applied;
  const invalid = deliver('APPLY_SCENE', { blocks: { version: 1, statements: [{ type: 'unsupported' }] } });
  await waitForReply(invalid);
  eq(repliesTo(invalid)[0]?.type, 'ERROR', 'unsupported blocks are refused');
  eq(applied, previous, 'a refused proposal preserves the prior blocks');
  const state = { mode: 'blocks', python: '# separate Python', workspace: { blocks: { languageVersion: 0, blocks: [] } } };
  window.getEditorState = () => state;
  window.getPythonScript = () => "generated()";
  const snapshot = bridge.serializeSnapshot();
  eq(snapshot.editor, state, 'snapshot preserves workspace, mode and separate Python buffer');
  let restored;
  window.restoreEditorState = editor => { restored = editor; };
  await bridge.applySnapshot({ schemaVersion: 3, entryXmlPath: 'universal_robots_ur5e/scene.xml', script: 'generated()', editor: state });
  eq(restored, state, 'schema-v3 restore restores editable blocks');
  window._pythonIsRunning = true;
  let refused = false;
  try { await bridge.applySnapshot(snapshot); } catch { refused = true; }
  check(refused, 'restore refuses to replace a running controller');
  window._pythonIsRunning = false;
  delete window.getEditorState; delete window.restoreEditorState; delete window.applyBlockProgram;
}

console.log('\nguided lab target marker and run completion');
{
  const { demo, bridge } = newBridge();
  const readyMsg = sent.find((entry) => entry.msg.type === 'READY');
  check(readyMsg?.msg.payload?.capabilities?.includes('lab_target'), 'READY advertises lab_target capability');
  check(readyMsg?.msg.payload?.capabilities?.includes('lab_ui'), 'READY advertises lab_ui capability');

  const labIds = ['lab-panel', 'lab-goal', 'lab-feedback', 'lab-hint-text', 'lab-solution', 'lab-reset', 'lab-save', 'lab-next', 'lab-view-toggle'];
  const labElements = new Map(labIds.map((id) => [id, {
    hidden: true,
    disabled: false,
    dataset: {},
    addEventListener(type, fn) { this[type] = fn; },
    setAttribute(name, value) { this[name] = value; },
  }]));
  const originalGetElementById = document.getElementById;
  const originalBody = document.body;
  document.getElementById = (id) => labElements.get(id) || null;
  document.body = { classList: { add() {}, toggle() { return true; } } };
  bridge.projectId = 'lab:ur5e-target';
  const uiId = deliver('SET_LAB_UI', {
    projectId: bridge.projectId,
    goal: 'Reach the target',
    feedback: 'Ready',
    hint: 'Change Y',
    solution: 'run(0.6)',
  });
  eq(repliesTo(uiId)[0]?.type, 'LAB_UI_OK', 'lab UI acknowledges configuration');
  eq(labElements.get('lab-goal').textContent, 'Reach the target', 'lab goal appears in editor');
  labElements.get('lab-save').click();
  eq(sent.at(-1)?.msg?.payload?.action, 'save', 'lab save emits parent action');
  const wrongUiId = deliver('SET_LAB_UI', { projectId: 'lab:other', goal: 'Wrong lab' });
  eq(repliesTo(wrongUiId)[0]?.type, 'ERROR', 'lab UI rejects mismatched project');
  eq(labElements.get('lab-goal').textContent, 'Reach the target', 'mismatched project cannot change lab goal');
  document.getElementById = originalGetElementById;
  document.body = originalBody;

  const markerCalls = [];
  demo.setLabTarget = (spec) => { markerCalls.push(spec); };

  // Positive control: valid target sets the 3D marker and replies LAB_TARGET_OK.
  const setId = deliver('SET_LAB_TARGET', { pos: [0.4, 0.25, 0.35], radius: 0.04, reached: false });
  await waitForReply(setId);
  eq(repliesTo(setId)[0]?.type, 'LAB_TARGET_OK', 'SET_LAB_TARGET replies LAB_TARGET_OK');
  eq(markerCalls[0], { pos: [0.4, 0.25, 0.35], radius: 0.04, reached: false }, 'normalized target reaches demo.setLabTarget');

  // Clearing the marker with pos: null succeeds cleanly.
  const clearId = deliver('SET_LAB_TARGET', { pos: null });
  await waitForReply(clearId);
  eq(repliesTo(clearId)[0]?.type, 'LAB_TARGET_OK', 'clearing lab target replies LAB_TARGET_OK');
  eq(markerCalls[1], null, 'clearing passes null to demo.setLabTarget');

  // Malformed payload is rejected with INVALID_LAB_TARGET and does not touch the marker.
  const badId = deliver('SET_LAB_TARGET', { pos: [0.4, Number.NaN, 0.35] });
  await waitForReply(badId);
  eq(repliesTo(badId)[0]?.type, 'ERROR', 'non-finite target coordinates are rejected');
  eq(repliesTo(badId)[0]?.payload?.code, 'INVALID_LAB_TARGET', 'rejection carries INVALID_LAB_TARGET code');
  eq(markerCalls.length, 2, 'rejected payload does not call demo.setLabTarget');

  // NEW_PROJECT accepts an optional custom starter script without breaking default calls.
  delete window.__robospacePendingEditorState;
  const customScript = 'robot.arm.move_to([0.4, 0.0, 0.35])\nrun(0.6)\n';
  const labNewId = deliver('NEW_PROJECT', { projectId: 'lab:ur5e-target', script: customScript });
  await waitForReply(labNewId);
  eq(window.__robospacePendingEditorState?.editor?.python, customScript, 'NEW_PROJECT queues custom lab starter script when provided');

  // RUN_COMPLETE decodes attachment_site and reports raw MuJoCo coordinates.
  const siteNamesBytes = new TextEncoder().encode('other_site\0attachment_site\0');
  demo.model = {
    ...demo.model,
    nsite: 2,
    names: siteNamesBytes,
    name_siteadr: [0, 11],
  };
  demo.simulation.site_xpos = new Float64Array([0.1, 0.2, 0.3, 0.402, 0.249, 0.348]);
  demo.simClock = { time: 1.6 };
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  const runMsg = sent.find((entry) => entry.msg.type === 'RUN_COMPLETE');
  check(Boolean(runMsg), 'emitRunComplete posts RUN_COMPLETE to locked parent');
  eq(runMsg?.msg.payload?.siteName, 'attachment_site', 'RUN_COMPLETE selects attachment_site over earlier sites');
  eq(runMsg?.msg.payload?.sitePos, [0.402, 0.249, 0.348], 'RUN_COMPLETE sends raw MuJoCo site coordinates');
  eq(runMsg?.msg.payload?.ok, true, 'RUN_COMPLETE reports ok status');

  // While a recording replays, the simulation holds the true state between frames (the
  // render loop borrows it only to draw a frame, motionRunner.js). RUN_COMPLETE reports
  // that state, samples sitePath along the recording, reports siteZAxis from site_xmat,
  // and leaves the true state live afterwards.
  demo.simulation.qpos = new Float64Array([0.4, 0.25]);
  demo.simulation.kinematics = () => {
    demo.simulation.site_xpos = new Float64Array([
      0, 0, 0,
      demo.simulation.qpos[0], demo.simulation.qpos[1], 0.35,
    ]);
    // Site 0 identity, site 1 rotated so local +Z points along +X ([1, 0, 0])
    demo.simulation.site_xmat = new Float64Array([
      1, 0, 0, 0, 1, 0, 0, 0, 1,
      0, 0, 1, 0, 1, 0, -1, 0, 0,
    ]);
  };
  demo.simulation.forward = demo.simulation.kinematics;
  demo.playback = {
    frames: [
      new Float64Array([0.4, -0.15]),
      new Float64Array([0.4, 0.05]),
      new Float64Array([0.4, 0.25]),
    ],
    index: 1,
    borrowed: null,
  };
  demo.runStart = { playback: demo.playback, frames: 0 };
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  const playbackRunMsg = sent.find((entry) => entry.msg.type === 'RUN_COMPLETE');
  eq(playbackRunMsg?.msg.payload?.sitePos, [0.4, 0.25, 0.35], 'RUN_COMPLETE reports the true state while a replay is active');
  eq(playbackRunMsg?.msg.payload?.siteZAxis, [1, 0, 0], 'RUN_COMPLETE reports normalized local +Z axis from site_xmat');
  eq(playbackRunMsg?.msg.payload?.sitePath, [
    [0.4, -0.15, 0.35],
    [0.4, 0.05, 0.35],
    [0.4, 0.25, 0.35],
  ], 'RUN_COMPLETE samples sitePath across playback frames');
  eq(Array.from(demo.simulation.qpos), [0.4, 0.25], 'RUN_COMPLETE leaves the true state live after sampling');

  // A script started while an earlier one's motion was still replaying appends its frames
  // to that recording. Its report covers its own frames only: labs grade on the path, so
  // the earlier script's lift must not count for this one.
  const earlier = demo.playback;
  demo.runStart = { playback: earlier, frames: 2 };       // frames 0-1 were the last script's
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  eq(sent.find((e) => e.msg.type === 'RUN_COMPLETE')?.msg.payload?.sitePath, [[0.4, 0.25, 0.35]],
    "a script's report leaves out the frames of the script before it");
  demo.runStart = { playback: earlier, frames: 3 };       // this script moved nothing
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  eq(sent.find((e) => e.msg.type === 'RUN_COMPLETE')?.msg.payload?.sitePath, [[0.4, 0.25, 0.35]],
    'a script that moved nothing reports only where it ended');
  demo.runStart = { playback: { frames: [] }, frames: 2 };   // that replay ended; this one is new
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  eq(sent.find((e) => e.msg.type === 'RUN_COMPLETE')?.msg.payload?.sitePath?.length, 3,
    'control: a recording the script started itself is reported whole');

  // A state written after the last motion is what is live, and what is reported.
  demo.simulation.qpos = new Float64Array([0.1, 0.2]);
  demo.playback = {
    frames: [new Float64Array([0.4, -0.15]), new Float64Array([0.4, 0.25])],
    index: 0,
    borrowed: null,
  };
  demo.runStart = { playback: demo.playback, frames: 0 };
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  const writtenMsg = sent.find((entry) => entry.msg.type === 'RUN_COMPLETE');
  eq(writtenMsg?.msg.payload?.sitePos, [0.1, 0.2, 0.35], 'RUN_COMPLETE reports a state written after the last motion');
  eq(Array.from(demo.simulation.qpos), [0.1, 0.2], 'and leaves it live');

  // A save stores the true state. Between frames that is what the simulation holds; if a
  // save ever ran inside a draw it would find the pose borrowed and use the true one.
  demo.simulation.qvel = new Float64Array([0.5, -0.5]);
  eq(bridge._serializeSim()?.qpos, [0.1, 0.2], 'a save between frames stores the live, true state');
  demo.playback.borrowed = { qpos: new Float64Array([0.7, 0.8]), qvel: new Float64Array([1, 2]) };
  const inDraw = bridge._serializeSim();
  eq([inDraw?.qpos, inDraw?.qvel], [[0.7, 0.8], [1, 2]], 'a save during a draw stores the borrowed true state, not the drawn pose');
  demo.playback = null;
  demo.runStart = null;

  // Multi-waypoint and orientation-arrow SET_LAB_TARGET normalization.
  check(readyMsg?.msg.payload?.capabilities?.includes('lab_path'), 'READY advertises lab_path capability');
  const wpId = deliver('SET_LAB_TARGET', {
    waypoints: [
      { pos: [0.4, -0.15, 0.35], radius: 0.05, reached: true },
      { pos: [0.4, 0.25, 0.30], radius: 0.05, reached: false },
    ],
    reached: false,
  });
  await waitForReply(wpId);
  eq(repliesTo(wpId)[0]?.type, 'LAB_TARGET_OK', 'multi-waypoint SET_LAB_TARGET replies LAB_TARGET_OK');
  eq(markerCalls[markerCalls.length - 1]?.waypoints?.length, 2, 'normalized waypoints reach demo.setLabTarget');

  const orientId = deliver('SET_LAB_TARGET', {
    pos: [0.42, 0.1, 0.35],
    radius: 0.04,
    axisDir: [2, 0, 0],
    reached: false,
  });
  await waitForReply(orientId);
  eq(repliesTo(orientId)[0]?.type, 'LAB_TARGET_OK', 'axisDir SET_LAB_TARGET replies LAB_TARGET_OK');
  eq(markerCalls[markerCalls.length - 1]?.axisDir, [1, 0, 0], 'axisDir is normalized to a unit vector');

  const badAxisId = deliver('SET_LAB_TARGET', { pos: [0.42, 0.1, 0.35], axisDir: [0, 0, 0] });
  await waitForReply(badAxisId);
  eq(repliesTo(badAxisId)[0]?.payload?.code, 'INVALID_LAB_TARGET', 'zero-length axisDir is rejected');

  // Named body positions & peak lift Z are reported even on site-less models (like Franka Panda).
  const bodyNamesBytes = new TextEncoder().encode('world\0cube\0');
  demo.model = {
    ...demo.model,
    nsite: 0,
    nbody: 2,
    names: bodyNamesBytes,
    name_bodyadr: [0, 6],
  };
  demo.simulation.site_xpos = new Float64Array(0);
  demo.simulation.qpos = new Float64Array([0.5, 0.0, 0.025]);
  demo.simulation.kinematics = () => {
    demo.simulation.xpos = new Float64Array([
      0, 0, 0,
      demo.simulation.qpos[0], demo.simulation.qpos[1], demo.simulation.qpos[2],
    ]);
  };
  demo.playback = {
    frames: [
      new Float64Array([0.5, 0.0, 0.025]),
      new Float64Array([0.45, 0.12, 0.22]),
      new Float64Array([0.4, 0.25, 0.025]),
    ],
    index: 0,
    borrowed: null,
  };
  demo.simulation.qpos = new Float64Array([0.4, 0.25, 0.025]);    // the true state, live
  sent.length = 0;
  bridge.emitRunComplete({ ok: true, stopped: false, mode: 'python', error: null });
  const bodyRunMsg = sent.find((entry) => entry.msg.type === 'RUN_COMPLETE');
  eq(bodyRunMsg?.msg.payload?.bodies?.cube, [0.4, 0.25, 0.025], 'RUN_COMPLETE reports named body final position');
  eq(bodyRunMsg?.msg.payload?.bodyMaxZ?.cube, 0.22, 'RUN_COMPLETE tracks peak lift Z across playback frames');
  demo.playback = null;

  // Cold APPLY_SCENE with files + script queues pending editor state when editor is not ready yet.
  const prevSetScript = window.setPythonScript;
  delete window.setPythonScript;
  delete window.__robospacePendingEditorState;
  const coldApplyId = deliver('APPLY_SCENE', {
    sceneName: 'cold_lab_scene',
    files: [{ path: 'scene.xml', content: SCENE_XML }],
    script: '# cold lab starter\nprint("hi")\n',
    settle: false,
  });
  await waitForReply(coldApplyId);
  eq(repliesTo(coldApplyId)[0]?.type, 'SCENE_OK', 'cold APPLY_SCENE with script succeeds');
  eq(window.__robospacePendingEditorState?.editor?.python, '# cold lab starter\nprint("hi")\n', 'cold APPLY_SCENE queues script for IDE startup');
  window.setPythonScript = prevSetScript;
  delete window.__robospacePendingEditorState;

  // Standalone bridge stays silent.
  sent.length = 0;
  bridge.standalone = true;
  bridge.emitRunComplete({ ok: true, mode: 'python' });
  eq(sent.length, 0, 'emitRunComplete is a no-op in standalone mode');
}

console.log(`\n${failures} failure(s)`);
process.exit(failures ? 1 : 0);
