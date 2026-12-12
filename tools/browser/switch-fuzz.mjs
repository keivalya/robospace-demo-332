// Switch-sequence harness: drives the real simulator page in headless Chrome and checks,
// after every switch, the invariants users broke by switching robots and rooms.
//
//   npm run test:browser:switch                       (this checkout)
//   npm run test:browser:switch -- --root <dir>       (another checkout, e.g. the base
//                                                      branch, as a positive control)
//   npm run test:browser:switch -- --only reset,room  (some sequences)
//
// Needs Google Chrome and the network (Pyodide, three.js and robot packs come from
// CDNs; packs are cached in .cache/switch-fuzz/chrome-profile between runs). Writes
// .cache/switch-fuzz/report.md, report.json and one screenshot per step.
//
// HOW IT MEASURES
//
// The page is served by a small static server here, which also serves this checkout's
// examples/utils/ under /__harness/. The harness imports sceneHealth.js from there into
// the page, so the measurement code is the same whichever checkout is under test —
// including one that predates the module, which is how the positive control works.
//
// Measurements that matter are taken synchronously with the action they judge. Reset is
// clicked and the robot measured in one Runtime.evaluate, so no frame can run between
// them and let a hovering robot fall before it is seen. A reload is awaited through the
// page's own load queue, and measured in the continuation of that same await.
//
// Checks per step (each a must-hold; the report lists every failure):
//   C1  no uncaught exceptions and no render faults since the step began
//   C2  paused exactly when the harness paused it
//   C3  a floating robot is on its support when the step completes (|gap| bands from
//       spawnState.js measurements), unless its own pose hovers by design (skydio_x2)
//   C4  any replaying recording matches the model's nq
//   C5  sceneHealth.checkScene reports no errors after the robot has had time to land
//   C6  the state is finite

import http from 'node:http';
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const REPO = path.resolve(HERE, '../..');
const args = process.argv.slice(2);
const arg = (name, fallback) => {
  const i = args.indexOf(`--${name}`);
  return i >= 0 ? args[i + 1] : fallback;
};
const ROOT = path.resolve(arg('root', REPO));
const OUT = path.resolve(arg('out', path.join(REPO, '.cache/switch-fuzz', path.basename(ROOT) === path.basename(REPO) ? 'current' : path.basename(ROOT))));
const PORT = Number(arg('port', 8795));
const CDP_PORT = Number(arg('cdp-port', 9335));
const ONLY = (arg('only', '') || '').split(',').filter(Boolean);
const CHROME = arg('chrome', '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome');
const PROFILE = path.join(REPO, '.cache/switch-fuzz/chrome-profile');
const HOVER = 0.004;       // m: above this, a robot is hovering (sceneHealth.HOVER_LIMIT)
const SINK = -0.03;        // m: below this, it is inside its support

fs.mkdirSync(path.join(OUT, 'shots'), { recursive: true });
fs.mkdirSync(PROFILE, { recursive: true });

// ─── static server ──────────────────────────────────────────────────────────

const TYPES = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.mjs': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8', '.json': 'application/json', '.wasm': 'application/wasm', '.xml': 'text/xml',
  '.png': 'image/png', '.webp': 'image/webp', '.svg': 'image/svg+xml', '.jpg': 'image/jpeg', '.py': 'text/plain',
};
const server = http.createServer((req, res) => {
  const url = new URL(req.url, 'http://x');
  let file;
  if (url.pathname.startsWith('/__harness/')) {
    file = path.join(REPO, 'examples/utils', path.normalize(url.pathname.slice('/__harness/'.length)));
    if (!file.startsWith(path.join(REPO, 'examples/utils'))) { res.writeHead(403).end(); return; }
  } else {
    file = path.join(ROOT, path.normalize(decodeURIComponent(url.pathname)));
    if (!file.startsWith(ROOT)) { res.writeHead(403).end(); return; }
    if (url.pathname === '/') file = path.join(ROOT, 'index.html');
  }
  fs.readFile(file, (err, data) => {
    if (err) { res.writeHead(404).end(); return; }
    res.writeHead(200, { 'Content-Type': TYPES[path.extname(file)] || 'application/octet-stream', 'Cache-Control': 'no-store' });
    res.end(data);
  });
});
await new Promise((r) => server.listen(PORT, '127.0.0.1', r));

// ─── Chrome over the DevTools protocol ──────────────────────────────────────

const chrome = spawn(CHROME, [
  '--headless=new', `--remote-debugging-port=${CDP_PORT}`, `--user-data-dir=${PROFILE}`,
  '--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--no-first-run', '--no-default-browser-check',
  'about:blank',
], { stdio: 'ignore' });
const cleanup = () => { try { chrome.kill('SIGKILL'); } catch (_) {} try { server.close(); } catch (_) {} };
process.on('exit', cleanup);
process.on('SIGINT', () => { cleanup(); process.exit(130); });

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let targets = null;
for (let i = 0; i < 60 && !targets; i++) {
  try { targets = await (await fetch(`http://127.0.0.1:${CDP_PORT}/json/list`)).json(); } catch (_) { await sleep(250); }
}
if (!targets) { console.error('Chrome did not start'); process.exit(2); }
const ws = new WebSocket(targets.find((t) => t.type === 'page').webSocketDebuggerUrl);
await new Promise((r, j) => { ws.addEventListener('open', r, { once: true }); ws.addEventListener('error', j, { once: true }); });
let msgId = 0;
const pending = new Map();
const events = [];
ws.addEventListener('message', (e) => {
  const m = JSON.parse(e.data);
  if (m.id && pending.has(m.id)) { pending.get(m.id)(m); pending.delete(m.id); return; }
  if (m.method === 'Runtime.exceptionThrown') {
    events.push({ kind: 'exception', text: m.params.exceptionDetails.exception?.description || m.params.exceptionDetails.text });
  } else if (m.method === 'Runtime.consoleAPICalled' && (m.params.type === 'error')) {
    events.push({ kind: 'console.error', text: m.params.args.map((a) => a.value ?? a.description ?? '').join(' ').slice(0, 400) });
  }
});
const send = (method, params = {}, timeoutMs = 120000) => new Promise((res, rej) => {
  const i = ++msgId;
  const t = setTimeout(() => { pending.delete(i); rej(new Error(`${method} timed out`)); }, timeoutMs);
  pending.set(i, (m) => { clearTimeout(t); m.error ? rej(new Error(m.error.message)) : res(m.result); });
  ws.send(JSON.stringify({ id: i, method, params }));
});
const ev = async (expr, timeoutMs = 120000) => {
  const r = await send('Runtime.evaluate', { expression: expr, awaitPromise: true, returnByValue: true }, timeoutMs);
  if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text);
  return r.result.value;
};
const until = async (what, expr, ms = 180000) => {
  const t0 = Date.now();
  while (Date.now() - t0 < ms) {
    try { if (await ev(expr, 10000)) return true; } catch (_) { /* page busy or navigating */ }
    await sleep(400);
  }
  throw new Error(`timed out waiting for ${what}`);
};

await send('Runtime.enable');
await send('Page.enable');
await send('Emulation.setDeviceMetricsOverride', { width: 1280, height: 800, deviceScaleFactor: 1, mobile: false });

// ─── in-page helpers ────────────────────────────────────────────────────────

const PAGE = `http://127.0.0.1:${PORT}/index.html`;
async function boot() {
  await send('Page.navigate', { url: PAGE });
  await until('boot', `window.__robospaceBootStage === 'ready'`, 240000);
  await ev(`(async () => { window.__h = await import('/__harness/sceneHealth.js'); window.__s = await import('/__harness/spawnState.js'); return true; })()`);
  await until('Python', `typeof window.pyodide?.runPythonAsync === 'function' && typeof window.robospaceListRobots === 'function' && !!window.pyodide.globals.get('run')`, 240000);
}

// Measured in the page, synchronously: support gap, pause, playback, faults, health.
const MEASURE = `(() => {
  const d = window._roboDemo;
  const m = d.model && d.simulation ? window.__s.measureSupport(d.model, d.simulation) : null;
  const r = window.__h.checkScene(d);
  const q = d.simulation ? Array.from(d.simulation.qpos) : [];
  return {
    scene: d.params.scene, nq: d.model?.nq ?? null,
    gap: m ? m.gap : null, support: m ? m.support : null, floating: !!m,
    paused: !!d.params.paused, pausedBy: d.pausedBy ?? null,
    playbackLen: d.playback?.frames?.[0]?.length ?? null,
    renderFaults: d._renderFaults ?? 0,
    finite: q.every(Number.isFinite),
    spawnGap: d.spawnState && d.spawnState.model === d.model ? (d.spawnState.gap ?? null) : null,
    spawnPosed: d.spawnState && d.spawnState.model === d.model ? !!d.spawnState.posed : null,
    issues: r.issues.map((i) => ({ code: i.code, severity: i.severity })),
    simTime: d.simClock?.time ?? null,
  };
})()`;

const idle = `(() => { const d = window._roboDemo; const el = document.getElementById('sim-status');
  return !!d.model && el && el.classList.contains('ready') && !(d.environments && d.environments.busy); })()`;

async function settleUi() {
  await until('the page to be idle', idle, 240000);
}

// A switch is complete when a different compiled model is live and the page is idle.
// Not when params.scene changes: the picker sets it before the download even starts.
const MARK = `(() => { window.__prevModel = window._roboDemo.model; return true; })()`;
const SWAPPED = `window._roboDemo.model && window._roboDemo.model !== window.__prevModel`;

/** Choose a robot the way the Robot picker does: set the select, fire change. */
async function pickRobot(xmlPath) {
  await ev(MARK);
  await ev(`(() => { const s = document.getElementById('scene-selector');
    if (![...s.options].some((o) => o.value === ${JSON.stringify(xmlPath)})) { const o = document.createElement('option'); o.value = ${JSON.stringify(xmlPath)}; o.textContent = ${JSON.stringify(xmlPath)}; s.appendChild(o); }
    s.value = ${JSON.stringify(xmlPath)}; s.dispatchEvent(new Event('change', { bubbles: true })); return true; })()`);
  await until(`${xmlPath} to load`, `${SWAPPED} && ${idle}`, 300000);
}

/** Choose a room the way the Environment picker does. */
async function pickRoom(envId) {
  await ev(MARK);
  await ev(`(() => { const s = document.getElementById('environment-selector'); s.value = ${JSON.stringify(envId)}; s.dispatchEvent(new Event('change', { bubbles: true })); return true; })()`);
  await until(`room "${envId}"`, `${SWAPPED} && ${idle} && document.getElementById('environment-selector').value === ${JSON.stringify(envId)}`, 300000);
}

// ─── checks and the report ──────────────────────────────────────────────────

const steps = [];
let harnessPaused = false;
let failures = 0;

function judge(name, m, { expectHover = false, landed = false } = {}) {
  const problems = [];
  const newEvents = events.splice(0);
  const exceptions = newEvents.filter((e) => e.kind === 'exception');
  if (exceptions.length) problems.push(`C1 ${exceptions.length} uncaught exception(s): ${exceptions[0].text.split('\n')[0]}`);
  if (m.renderFaults > 0) problems.push(`C1 ${m.renderFaults} render fault(s)`);
  if (m.paused !== harnessPaused) problems.push(`C2 paused=${m.paused} (by ${m.pausedBy ?? 'nobody recorded'}) but the harness ${harnessPaused ? 'paused' : 'did not pause'} it`);
  if (m.floating && m.gap !== null && !expectHover) {
    if (m.gap > HOVER) problems.push(`C3 hovering ${(m.gap * 1000).toFixed(1)} mm above its support`);
    if (m.gap < SINK) problems.push(`C3 ${(-m.gap * 1000).toFixed(1)} mm inside its support`);
  }
  if (m.floating && m.support === null) problems.push('C3 nothing under the robot');
  if (m.playbackLen !== null && m.playbackLen !== m.nq) problems.push(`C4 a ${m.playbackLen}-value recording is replaying into nq=${m.nq}`);
  if (landed) {
    const errs = m.issues.filter((i) => i.severity === 'error');
    if (errs.length) problems.push(`C5 health errors: ${errs.map((e) => e.code).join(', ')}`);
  }
  if (!m.finite) problems.push('C6 non-finite state');
  const row = { step: name, ...m, problems, consoleErrors: newEvents.filter((e) => e.kind === 'console.error').map((e) => e.text).slice(0, 3) };
  steps.push(row);
  failures += problems.length ? 1 : 0;
  console.log(`${problems.length ? 'FAIL' : 'ok  '}  ${name.padEnd(54)} gap ${m.gap === null ? '   -  ' : `${(m.gap * 1000).toFixed(1).padStart(6)} mm`}${problems.length ? `\n        ${problems.join('\n        ')}` : ''}`);
  return row;
}

async function shot(name) {
  try {
    const r = await send('Page.captureScreenshot', { format: 'jpeg', quality: 70, clip: { x: 0, y: 0, width: 1280, height: 800, scale: 0.5 } }, 30000);
    const file = `${String(steps.length).padStart(2, '0')}-${name.replace(/[^a-z0-9]+/gi, '-').toLowerCase()}.jpg`;
    fs.writeFileSync(path.join(OUT, 'shots', file), Buffer.from(r.data, 'base64'));
    steps[steps.length - 1].shot = `shots/${file}`;
  } catch (_) { /* a missing screenshot is not a failed check */ }
}

/** Measure at completion (sync), then again after the robot has had time to land. */
async function afterLoad(name, opts = {}) {
  judge(`${name}: at completion`, await ev(MEASURE), opts);
  await sleep(2500);
  judge(`${name}: 2.5 s later`, await ev(MEASURE), { ...opts, landed: true });
  await shot(name);
}

// ─── sequences ──────────────────────────────────────────────────────────────

const R = {
  ur5e: 'universal_robots_ur5e/scene.xml',
  tiago: 'pal_tiago/scene_position.xml',
  tiagoDual: 'pal_tiago_dual/scene_position.xml',
  h1: 'unitree_h1/scene.xml',
  barkour: 'google_barkour_vb/scene.xml',
  skydio: 'skydio_x2/scene.xml',
  leap: 'leap_hand/scene_left.xml',
  pandaHand: 'franka_emika_panda/hand.xml',
  xarm7: 'ufactory_xarm7/scene.xml',
  dynamixel: 'dynamixel_2r/scene.xml',
};

/** A check that is not about the support gap: recorded as a step like the others. */
function expectThat(name, ok, detail) {
  const newEvents = events.splice(0);
  const exceptions = newEvents.filter((e) => e.kind === 'exception');
  const problems = [];
  if (!ok) problems.push(detail);
  if (exceptions.length) problems.push(`C1 ${exceptions.length} uncaught exception(s): ${exceptions[0].text.split('\n')[0]}`);
  steps.push({ step: name, problems, detail });
  failures += problems.length ? 1 : 0;
  console.log(`${problems.length ? 'FAIL' : 'ok  '}  ${name.padEnd(54)} ${detail}${problems.length > 1 ? `\n        ${problems.slice(1).join('\n        ')}` : ''}`);
}

const SCENE_FACTS = `(() => {
  const d = window._roboDemo;
  const m = d.model;
  let planes = 0;
  for (let g = 0; m && g < m.ngeom; g++) if (m.geom_type[g] === 0) planes++;
  let stand = 0;
  try { stand = (d.mujoco.FS.readFile('/working/' + d.params.scene, { encoding: 'utf8' }).match(/name="rs_env_stand/g) || []).length; } catch (_) {}
  return { scene: d.params.scene, select: document.getElementById('scene-selector').value, planes, stand,
    envDisabled: document.getElementById('environment-selector').disabled };
})()`;

const SEQUENCES = {
  async cached() {
    // A -> B -> A: the second visit to A takes the picker's "Loading scene from cache"
    // branch, which used to reload without the home pose.
    await pickRobot(R.tiago); await afterLoad('pick TIAGo (download)');
    await pickRobot(R.barkour); await afterLoad('pick Barkour vB (download)');
    await pickRobot(R.tiago); await afterLoad('pick TIAGo again (cached)');
  },
  async reset() {
    await pickRobot(R.tiago);
    await sleep(1500);
    const m = await ev(`(() => { document.getElementById('reset-button').click(); return ${MEASURE}; })()`);
    judge('Reset (measured in the same frame)', m);
    await sleep(2500);
    judge('Reset, 2.5 s later', await ev(MEASURE), { landed: true });
    await shot('reset');
    const py = await ev(`(async () => { await window.pyodide.runPythonAsync('reset()'); return ${MEASURE}; })()`);
    judge('Python reset() (same frame)', py);
  },
  async reload() {
    await pickRobot(R.tiago);
    const m = await ev(`(async () => {
      document.body.dispatchEvent(new KeyboardEvent('keydown', { key: 'e', bubbles: true }));
      await window._roboDemo._loadQueue;
      return ${MEASURE};
    })()`);
    judge('E reload (measured at completion)', m);
    await sleep(2500);
    judge('E reload, 2.5 s later', await ev(MEASURE), { landed: true });
    await shot('e-reload');
  },
  async nokeyframe() {
    await pickRobot(R.tiagoDual); await afterLoad('pick TIAGo dual (no keyframe)');
    await pickRobot(R.skydio); await afterLoad('pick Skydio X2 (hovers by design)', { expectHover: true });
    await pickRobot(R.leap); await afterLoad('pick LEAP hand (fixed base)');
  },
  async room() {
    await pickRobot(R.tiago);
    await pickRoom('kitchen'); await afterLoad('TIAGo into the kitchen');
    const m = await ev(`(() => { document.getElementById('reset-button').click(); return ${MEASURE}; })()`);
    judge('Reset in the kitchen (same frame)', m);
    await pickRobot(R.h1); await afterLoad('swap to H1 in the kitchen');
    await pickRoom(''); await afterLoad('remove the room (H1 alone)');
  },
  async playback() {
    // A motion recorded on one robot, still replaying when the robot changes.
    await pickRobot(R.ur5e);
    await ev(`(async () => { await window.pyodide.runPythonAsync('run(4.0)'); return true; })()`, 120000);
    const before = await ev(`window._roboDemo.playback?.frames?.length ?? 0`);
    console.log(`      recorded ${before} frames on UR5e`);
    await pickRobot(R.tiago); await afterLoad('switch to TIAGo mid-replay');
    await ev(`(async () => { await window.pyodide.runPythonAsync('run(4.0)'); return true; })()`, 120000);
    await pickRobot(R.ur5e); await afterLoad('switch back to UR5e mid-replay');
  },
  async stage() {
    // The three floorless entries load on a generated stage (a floor and lights), the
    // Robot picker still naming the entry; re-picking it from the cache keeps the stage.
    await pickRobot(R.pandaHand);
    let f = await ev(SCENE_FACTS);
    expectThat('pick Panda gripper: loads on a stage', /robospace_stage__hand\.xml$/.test(f.scene) && f.planes === 1,
      `scene ${f.scene}, ${f.planes} floor(s)`);
    expectThat('the picker still names the gripper', f.select === R.pandaHand, `select = ${f.select}`);
    expectThat('the Environment picker accepts it', !f.envDisabled, `disabled = ${f.envDisabled}`);
    await sleep(1500);
    await shot('stage-panda-hand');
    await pickRobot(R.ur5e);
    await pickRobot(R.pandaHand);
    f = await ev(SCENE_FACTS);
    expectThat('pick it again (cached): still on its stage', /robospace_stage__hand\.xml$/.test(f.scene) && f.planes === 1,
      `scene ${f.scene}, ${f.planes} floor(s)`);
  },
  async stand() {
    // In a room, a base that starts above its origin gets a visual stand under it.
    await pickRobot(R.xarm7);
    await pickRoom('kitchen');
    let f = await ev(SCENE_FACTS);
    expectThat('xArm7 in the kitchen stands on a plinth', f.stand === 1, `${f.stand} stand geom(s)`);
    await sleep(1500);
    await shot('stand-xarm7-kitchen');
    await pickRobot(R.dynamixel);
    f = await ev(SCENE_FACTS);
    expectThat('dynamixel 2R in the kitchen hangs from a clamp', f.stand === 3, `${f.stand} stand geom(s)`);
    await sleep(1500);
    await shot('stand-dynamixel-kitchen');
    await pickRoom('');
  },
  async pause() {
    await pickRobot(R.tiago);
    await ev(`(() => { document.getElementById('pause-button').click(); return true; })()`);
    harnessPaused = true;
    await pickRobot(R.barkour); await afterLoad('switch while paused (pause kept)');
    await ev(`(() => { document.getElementById('pause-button').click(); return true; })()`);
    harnessPaused = false;
    await sleep(2500);
    judge('resume after the switch', await ev(MEASURE), { landed: true });
  },
};

// ─── run ────────────────────────────────────────────────────────────────────

const started = Date.now();
let bootError = null;
try {
  await boot();
  events.splice(0);
  for (const [name, run] of Object.entries(SEQUENCES)) {
    if (ONLY.length && !ONLY.includes(name)) continue;
    console.log(`\n== ${name}`);
    try { await run(); } catch (e) {
      failures += 1;
      steps.push({ step: `${name}: aborted`, problems: [String(e.message || e)] });
      console.log(`FAIL  ${name} aborted: ${e.message || e}`);
      // A wedged page poisons every later sequence; start the next one fresh.
      harnessPaused = false;
      try { await boot(); events.splice(0); } catch (_) { /* reported below */ }
    }
  }
} catch (e) {
  bootError = String(e.message || e);
  failures += 1;
  console.log(`FAIL  boot: ${bootError}`);
}

const lines = [
  `# Switch-sequence harness`,
  '',
  `- Checkout: \`${ROOT}\``,
  `- Run: ${new Date().toISOString()}, ${((Date.now() - started) / 1000).toFixed(0)} s`,
  `- Result: **${failures ? `${failures} failing step(s)` : 'all steps passed'}**${bootError ? ` (boot failed: ${bootError})` : ''}`,
  '',
  '| Step | Gap | Paused | Replay | Problems | Shot |',
  '|---|---|---|---|---|---|',
  ...steps.map((s) => `| ${s.step} | ${s.gap === null || s.gap === undefined ? '-' : `${(s.gap * 1000).toFixed(1)} mm`} | ${s.paused ? `yes (${s.pausedBy ?? '?'})` : 'no'} | ${s.playbackLen ?? '-'} | ${(s.problems || []).join('<br>') || 'none'} | ${s.shot ? `[jpg](${s.shot})` : ''} |`),
  '',
];
fs.writeFileSync(path.join(OUT, 'report.md'), lines.join('\n'));
fs.writeFileSync(path.join(OUT, 'report.json'), JSON.stringify({ root: ROOT, failures, steps }, null, 2));
console.log(`\n${failures} failing step(s). Report: ${path.relative(REPO, path.join(OUT, 'report.md'))}`);
cleanup();
process.exit(failures ? 1 : 0);
