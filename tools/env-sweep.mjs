// Every Menagerie robot in every room, through the product's applyEnvironment(),
// with a placement-and-health report. Not a gate: a humanoid or a quadruped with no
// controller falls over by design. It exists so a placement bug in any of the 70
// robots shows up as a row, not as a user's screenshot.
//
//   node --import ./test/register.mjs tools/env-sweep.mjs [room ...] [pack_id ...]
//
// Pack files come from the local mujoco_menagerie checkout at the pinned commits
// (test/localMenagerieFetch.mjs) rather than the CDN — the same bytes, without
// downloading ~1.5 GB. Set ROBOSPACE_SWEEP_NETWORK=1 to fetch from the CDN instead.
//
// Writes .cache/env-sweep/report.md and report.json.
//
// Each robot runs in its own child process with a fresh WASM module. One module for
// all 210 pairings ran out of its 2 GB heap partway through (each recompile keeps
// some heap), and every robot after that failed with "Error opening file": a dead
// module, not 119 placement bugs. heap MB in the report is the module's size after
// that robot's rooms, which is what a user switching rooms in one tab accumulates.
// ROBOSPACE_SWEEP_JOBS sets how many robots run at once (default 4).
//
// Per pairing: where it was placed, MuJoCo's spawn penetrations, whether it settled,
// and 3 s holding its home controls — base or arm-tip drift, worst prop drift,
// non-finite state. Verdicts:
//   FAIL  threw, went non-finite, or starts inside the room (> 1 mm)
//   WARN  did not come to rest, a prop moved > 1 mm, or the robot drifted > 5 cm
//         (expected for uncontrolled legged robots; read the row before acting)
//   ok    everything else
//
// Since 2026-12-11 there is a fourth column, "robot": the robot alone, loaded the way
// the Robot picker loads it (its Menagerie scene, or a stage for the three floorless
// entries; home pose, ground snap, settle: spawnState.finishSceneLoad). Every column
// also records what the switching bugs were made of:
//   gap        a floating robot's lowest collision point above what is under it
//              (measureSupport: under the centre of mass, so a table counts), at spawn
//   reset gap  the same after 3 s of running and a Reset (restoreSpawnState); it must
//              equal the spawn gap, which is what "Reset goes back to the spawn" means.
//              restoreSpawnState writes the recorded state back, so on working code the
//              two are equal by construction: this is a round trip of the state, and it
//              fails when Reset goes anywhere else (the old Reset went to qpos0)
//   pop        how far the robot's base (or a fixed arm's tip) moves in the first
//              100 ms from spawn: a robot spawned inside or above something jumps
//   heap       the module before and after the column
// Robot-only verdicts add: FAIL hovering > 4 mm (unless it was posed hovering on purpose,
// a drone's hover keyframe), inside its support by > 30 mm, or Reset not returning to
// the spawn gap within 1 mm; WARN a pop > 10 mm, or a robot that cannot stand unaided.

import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

import { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk, freeBodies, tipBody } from '../test/envHarness.mjs';
import { createLocalMenagerieFetch } from '../test/localMenagerieFetch.mjs';
import { applyEnvironment } from '../examples/utils/environmentLoader.js';
import { ENVIRONMENT_IDS } from '../examples/environments/environments.js';
import { ROBOT_MANIFESTS, PACK_ID_BY_MENAGERIE_PATH } from '../examples/utils/robotPacks.js';
import { MENAGERIE_MODELS } from '../examples/utils/menagerieManifest.js';
import { describePenetrations } from '../examples/utils/spawnCheck.js';
import { heapBytes } from '../examples/utils/wasmHeap.js';
import { ensureRobotPack } from '../examples/utils/robotPacks.js';
import { writeStageScene } from '../examples/utils/sceneWriter.js';
import { finishSceneLoad, restoreSpawnState, measureSupport, floatingRoot } from '../examples/utils/spawnState.js';
import { SimClock } from '../examples/utils/simClock.js';
import { checkScene } from '../examples/utils/sceneHealth.js';

const HOLD_SECONDS = 3;
const POP_SECONDS = 0.1;
const HOVER_LIMIT = 0.004;     // the same band as test:spawn and sceneHealth
const SINK_LIMIT = -0.03;
const RESET_TOLERANCE = 0.001;
const POP_WARN = 0.01;
const ROBOT_ONLY = 'robot';
const OUT_DIR = fileURLToPath(new URL('../.cache/env-sweep/', import.meta.url));

const WORKER = process.argv[2] === '--worker';
const args = process.argv.slice(WORKER ? 3 : 2);
const allPacks = [...new Set(Object.values(PACK_ID_BY_MENAGERIE_PATH))].sort();
const COLUMNS = [ROBOT_ONLY, ...ENVIRONMENT_IDS];
const rooms = COLUMNS.filter((id) => !args.some((a) => COLUMNS.includes(a)) || args.includes(id));
const named = args.filter((a) => !COLUMNS.includes(a));
const packs = named.length ? allPacks.filter((id) => named.includes(id)) : allPacks;
const unknown = named.filter((a) => !allPacks.includes(a));
if (unknown.length) {
  console.error(`unknown pack id(s): ${unknown.join(', ')}`);
  process.exit(2);
}

if (!process.env.ROBOSPACE_SWEEP_NETWORK) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });
const noCache = { async get() { return null; }, async set() {} };

const categoryOf = new Map(MENAGERIE_MODELS.map((m) => [PACK_ID_BY_MENAGERIE_PATH[m.xml_path], m.category_label]));

/** The thing to watch for pop and drift: a floating robot's base, a fixed arm's tip. */
const watchBody = (model, robotBodyCount) => (floatingRoot(model) ? floatingRoot(model).body : tipBody(model, robotBodyCount));

/**
 * From the spawn state: the pop (largest displacement of the watched body in the first
 * POP_SECONDS), then the rest of the hold, then a Reset and the gap after it.
 */
function popHoldReset(demo, watch, seconds) {
  const m = demo.model;
  const sim = demo.simulation;
  const xp = () => Array.from(sim.xpos.subarray(watch * 3, watch * 3 + 3));
  const w0 = xp();
  const dt = m.getOptions().timestep;
  let pop = 0;
  const popSteps = Math.round(POP_SECONDS / dt);
  const n = Math.max(popSteps, Math.round(seconds / dt));
  for (let i = 0; i < n; i++) {
    sim.step();
    if (i < popSteps) {
      const w = xp();
      pop = Math.max(pop, Math.hypot(w[0] - w0[0], w[1] - w0[1], w[2] - w0[2]));
    }
  }
  const finite = Array.from(sim.qpos).every(Number.isFinite);
  const w1 = xp();
  const drift = Math.hypot(w1[0] - w0[0], w1[1] - w0[1], w1[2] - w0[2]);
  const reset = restoreSpawnState(demo);
  let resetGap = null;
  try { resetGap = reset ? (measureSupport(m, sim)?.gap ?? null) : null; } catch (_) { /* no support */ }
  return { pop, finite, drift, reset, resetGap };
}

/** The robot alone, the way the Robot picker loads it. */
async function robotOnly(demo, packId, row) {
  const manifest = ROBOT_MANIFESTS[packId];
  const xmlPath = Object.keys(PACK_ID_BY_MENAGERIE_PATH).find((k) => PACK_ID_BY_MENAGERIE_PATH[k] === packId);
  const makerDir = xmlPath.split('/')[0];
  const pack = await ensureRobotPack(demo.mujoco, packId, makerDir, { includeScene: true, cache: noCache });
  const entry = `${makerDir}/${pack.scene || pack.entry}`;
  const scene = (manifest.entryIsScene && writeStageScene(demo, entry, pack.homePose)) || entry;
  await demo.reloadScene(scene);
  const spawn = finishSceneLoad(demo, { homePose: pack.homePose, recordHomePose: true, settle: {} });
  const m = demo.model;
  const floating = !!floatingRoot(m);
  const support = floating ? measureSupport(m, demo.simulation) : null;
  Object.assign(row, {
    baseType: floating ? 'floating' : 'fixed',
    slot: scene === entry ? scene : `${scene} (stage)`,
    posed: spawn.posed,
    snapped: spawn.snapped ? spawn.snapped.moved : 0,
    unstable: !!spawn.settled?.unstable,
    settled: !!spawn.settled?.atRest,
    gap: support ? support.gap : null,
    supported: support ? support.support !== null : null,
  });
  // Excused only as sceneHealth excuses it: posed, and still up after a real settle
  // that did not fall (a drone's thrust). The same function, not a copy of its rule.
  const hoversByDesign = floating && checkScene(demo).issues.some((i) => i.code === 'hovering_by_design');
  if (floating && support && support.support === null) { row.verdict = 'FAIL'; row.why.push('nothing under it'); }
  else if (floating && support.gap > HOVER_LIMIT) {
    if (hoversByDesign) row.why.push(`hovers ${(support.gap * 1000).toFixed(0)} mm as posed (by design)`);
    else { row.verdict = 'FAIL'; row.why.push(`hovering ${(support.gap * 1000).toFixed(1)} mm`); }
  } else if (floating && support.gap < SINK_LIMIT) { row.verdict = 'FAIL'; row.why.push(`${(-support.gap * 1000).toFixed(1)} mm inside its support`); }
  if (row.unstable) { row.why.push('cannot stand unaided (shown standing; falls when run)'); if (row.verdict === 'ok') row.verdict = 'WARN'; }

  const watch = watchBody(m, m.nbody);
  const after = popHoldReset(demo, watch, HOLD_SECONDS);
  return after;
}

/** One robot, every room, in this process's own WASM module. */
async function sweepRobot(packId) {
  const mujoco = await loadMujocoForTests();
  const demo = createNodeDemo(mujoco);
  demo.simClock = new SimClock();
  demo.homePoses = new Map();
  // Never touch mujoco.HEAPU8: it is not exported, and reading it aborts the module.
  const heapMB = () => heapBytes(demo.model) / 1048576 || NaN;
  const rows = [];
  for (const envId of rooms) {
    const row = { packId, envId, category: categoryOf.get(packId) || '?', verdict: 'ok', why: [] };
    const t0 = Date.now();
    row.heapBeforeMB = heapMB();
    if (envId === ROBOT_ONLY) {
      try {
        const after = await robotOnly(demo, packId, row);
        recordAfter(row, after);
      } catch (e) {
        row.verdict = 'FAIL';
        row.why.push(`threw: ${String(e.message).split('\n')[0].slice(0, 160)}`);
      }
      row.ms = Date.now() - t0;
      row.heapMB = heapMB();
      rows.push(row);
      continue;
    }
    try {
      const res = await applyEnvironment(demo, {
        envId, robot: { kind: 'pack', id: packId }, readRoomXml: readRoomXmlFromDisk, cache: noCache,
      });
      const m = demo.model;
      const rbc = res.profile.robotBodyCount;
      Object.assign(row, {
        baseType: res.profile.baseType,
        reach: res.profile.reach,
        height: res.profile.height,
        zMin: res.profile.zMin,
        rootZMin: res.profile.rootZMin,
        baseRadius: res.profile.baseRadius,
        manip: res.profile.manipSource,
        slot: `${res.chosen.slotLabel} (${res.chosen.mount})`,
        retries: res.retries,
        props: res.props.length,
        selfContacts: res.penetrations.self,
        settled: res.settled.atRest,
        settleSeconds: res.settled.seconds,
        warnings: res.warnings,
        notes: res.notes,
      });
      if (res.penetrations.robot.length) {
        row.verdict = 'FAIL';
        row.why.push(`starts inside the room: ${describePenetrations(res.penetrations.robot, 2)}`);
      }
      if (res.penetrations.room.length) {
        row.verdict = 'FAIL';
        row.why.push(`room/props interpenetrate: ${describePenetrations(res.penetrations.room, 2)}`);
      }
      if (!res.settled.atRest) { row.why.push('not at rest after settling'); if (row.verdict === 'ok') row.verdict = 'WARN'; }

      const props = freeBodies(m, rbc);
      const watch = res.profile.baseType === 'fixed' ? tipBody(m, rbc) : 1;
      let support = null;
      try { support = res.profile.baseType === 'fixed' ? null : measureSupport(m, demo.simulation); } catch (_) { /* no floating root */ }
      row.gap = support ? support.gap : null;
      row.supported = support ? support.support !== null : null;
      // Judged as the robot-only column is: the room was fitted to the robot, so a
      // floating robot must rest on it, and a fixed base must stand on its surface or
      // on something drawn there.
      const health = checkScene(demo);
      const byDesign = health.issues.some((i) => i.code === 'hovering_by_design');
      if (support && support.support === null) { row.verdict = 'FAIL'; row.why.push('nothing under it'); }
      else if (support && support.gap > HOVER_LIMIT) {
        if (byDesign) row.why.push(`hovers ${(support.gap * 1000).toFixed(0)} mm as posed (by design)`);
        else { row.verdict = 'FAIL'; row.why.push(`hovering ${(support.gap * 1000).toFixed(1)} mm`); }
      } else if (support && support.gap < SINK_LIMIT) { row.verdict = 'FAIL'; row.why.push(`${(-support.gap * 1000).toFixed(1)} mm inside its support`); }
      const unsupported = health.issues.find((i) => i.code === 'base_unsupported');
      if (unsupported) { row.why.push(unsupported.message.split('. ')[0]); if (row.verdict === 'ok') row.verdict = 'WARN'; }
      const p0 = props.map((p) => Array.from(demo.simulation.qpos.subarray(p.qadr, p.qadr + 3)));
      // Props are read before the Reset at the end of popHoldReset puts them back.
      const sim = demo.simulation;
      const propsAt = () => props.reduce((acc, p, k) => {
        const q = sim.qpos;
        return Math.max(acc, Math.hypot(q[p.qadr] - p0[k][0], q[p.qadr + 1] - p0[k][1], q[p.qadr + 2] - p0[k][2]));
      }, 0);
      const realReset = demo.spawnState;
      demo.spawnState = null;      // hold first, without the Reset, to read the props
      const after = popHoldReset(demo, watch, HOLD_SECONDS);
      row.propDrift = propsAt();
      demo.spawnState = realReset;
      after.reset = restoreSpawnState(demo);
      try { after.resetGap = after.reset && support ? (measureSupport(m, sim)?.gap ?? null) : null; } catch (_) { after.resetGap = null; }
      recordAfter(row, after);
      if (after.finite && row.propDrift > 1e-3) { row.why.push(`a prop moved ${(row.propDrift * 1000).toFixed(1)} mm`); if (row.verdict === 'ok') row.verdict = 'WARN'; }
      if (after.finite && row.robotDrift > 0.05) { row.why.push(`robot drifted ${(row.robotDrift * 100).toFixed(1)} cm`); if (row.verdict === 'ok') row.verdict = 'WARN'; }
    } catch (e) {
      row.verdict = 'FAIL';
      row.why.push(`threw: ${String(e.message).split('\n')[0].slice(0, 160)}`);
    }
    row.ms = Date.now() - t0;
    row.heapMB = heapMB();
    rows.push(row);
  }
  return rows;
}

/** The pop, hold and Reset results, with the verdicts they carry. */
function recordAfter(row, after) {
  row.pop = after.pop;
  row.robotDrift = after.drift;
  row.resetGap = after.resetGap;
  if (!after.finite) { row.verdict = 'FAIL'; row.why.push('state went non-finite'); }
  if (!after.reset) { row.verdict = 'FAIL'; row.why.push('Reset had no spawn state to return to'); }
  if (Number.isFinite(row.gap) && Number.isFinite(row.resetGap) && Math.abs(row.resetGap - row.gap) > RESET_TOLERANCE) {
    row.verdict = 'FAIL';
    row.why.push(`Reset lands ${(row.resetGap * 1000).toFixed(1)} mm from the support, the spawn was ${(row.gap * 1000).toFixed(1)} mm`);
  }
  if (after.finite && after.pop > POP_WARN) { row.why.push(`pops ${(after.pop * 1000).toFixed(0)} mm in the first 100 ms`); if (row.verdict === 'ok') row.verdict = 'WARN'; }
}

/** Runs one robot in a child process; a crash becomes FAIL rows, not a dead sweep. */
function runWorker(packId) {
  return new Promise((resolve) => {
    const child = spawn(process.execPath, [...process.execArgv, fileURLToPath(import.meta.url), '--worker', packId, ...rooms],
      { stdio: ['ignore', 'pipe', 'pipe'], env: process.env });
    let out = '';
    let err = '';
    child.stdout.on('data', (d) => { out += d; });
    child.stderr.on('data', (d) => { err += d; });
    child.on('close', (code) => {
      const line = out.split('\n').find((l) => l.startsWith('@@ROWS '));
      if (line) { resolve(JSON.parse(line.slice(7))); return; }
      const why = `worker exited ${code}: ${(err.trim().split('\n').pop() || 'no output').slice(0, 160)}`;
      resolve(rooms.map((envId) => ({ packId, envId, category: categoryOf.get(packId) || '?', verdict: 'FAIL', why: [why] })));
    });
  });
}

if (WORKER) {
  const [packId] = packs;
  const rows = await sweepRobot(packId);
  process.stdout.write(`@@ROWS ${JSON.stringify(rows)}\n`);
  process.exit(0);
}

const started = Date.now();
const jobs = Math.max(1, Number(process.env.ROBOSPACE_SWEEP_JOBS) || Math.min(4, os.cpus().length));
const queue = [...packs];
const byPack = new Map();
await Promise.all(Array.from({ length: jobs }, async () => {
  while (queue.length) {
    const packId = queue.shift();
    const got = await runWorker(packId);
    byPack.set(packId, got);
    for (const row of got) {
      console.log(`${row.verdict.padEnd(4)} ${packId.padEnd(28)} ${row.envId.padEnd(12)} ${(row.slot || '').padEnd(32)} ${row.why.join('; ')}`);
    }
  }
}));
const rows = packs.flatMap((id) => byPack.get(id) || []);

// ── report ───────────────────────────────────────────────────────────────────
fs.mkdirSync(OUT_DIR, { recursive: true });
fs.writeFileSync(path.join(OUT_DIR, 'report.json'), `${JSON.stringify(rows, null, 2)}\n`);
const count = (v) => rows.filter((r) => r.verdict === v).length;
const fmt = (v, d = 1, k = 1000) => (Number.isFinite(v) ? (v * k).toFixed(d) : '—');
const lines = [
  '# Environment sweep',
  '',
  `${packs.length} robot(s) × ${rooms.length} room(s), ${((Date.now() - started) / 1000).toFixed(0)} s. `
    + `ok ${count('ok')}, WARN ${count('WARN')}, FAIL ${count('FAIL')}. `
    + `Pack files: ${process.env.ROBOSPACE_SWEEP_NETWORK ? 'CDN' : 'local mujoco_menagerie checkout at the pinned commits'}.`,
  '',
  'Drift is over 3 s holding home controls: an arm\'s tip, or a mobile robot\'s base. Legged robots with no controller are expected to fall.',
  'The "robot" column is the robot alone, as the Robot picker loads it. Gap is a floating robot\'s lowest collision point above its support at spawn '
    + '(negative: resting into soft contact); reset gap is the same after 3 s and a Reset; pop is the watched body\'s largest move in the first 100 ms.',
  '',
  '| verdict | robot | category | room | placed at | base | reach m | props | gap mm | reset gap mm | pop mm | robot drift mm | prop drift mm | heap MB before → after | notes |',
  '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|',
  ...rows.map((r) => `| ${r.verdict} | ${r.packId} | ${r.category} | ${r.envId} | ${r.slot || '—'} | ${r.baseType || '—'} | ${Number.isFinite(r.reach) ? r.reach.toFixed(2) : '—'} | ${r.props ?? '—'} | ${fmt(r.gap)} | ${fmt(r.resetGap)} | ${fmt(r.pop)} | ${fmt(r.robotDrift)} | ${fmt(r.propDrift, 2)} | ${Number.isFinite(r.heapBeforeMB) ? r.heapBeforeMB.toFixed(0) : '—'} → ${Number.isFinite(r.heapMB) ? r.heapMB.toFixed(0) : '—'} | ${[...r.why, ...(r.warnings || [])].join('; ').replace(/\|/g, '/')} |`),
  '',
];
fs.writeFileSync(path.join(OUT_DIR, 'report.md'), lines.join('\n'));
console.log(`\nok ${count('ok')}, WARN ${count('WARN')}, FAIL ${count('FAIL')} — ${path.join(OUT_DIR, 'report.md')}`);
process.exit(0);
