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

const HOLD_SECONDS = 3;
const OUT_DIR = fileURLToPath(new URL('../.cache/env-sweep/', import.meta.url));

const WORKER = process.argv[2] === '--worker';
const args = process.argv.slice(WORKER ? 3 : 2);
const allPacks = [...new Set(Object.values(PACK_ID_BY_MENAGERIE_PATH))].sort();
const rooms = ENVIRONMENT_IDS.filter((id) => !args.some((a) => ENVIRONMENT_IDS.includes(a)) || args.includes(id));
const named = args.filter((a) => !ENVIRONMENT_IDS.includes(a));
const packs = named.length ? allPacks.filter((id) => named.includes(id)) : allPacks;
const unknown = named.filter((a) => !allPacks.includes(a));
if (unknown.length) {
  console.error(`unknown pack id(s): ${unknown.join(', ')}`);
  process.exit(2);
}

if (!process.env.ROBOSPACE_SWEEP_NETWORK) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });
const noCache = { async get() { return null; }, async set() {} };

const categoryOf = new Map(MENAGERIE_MODELS.map((m) => [PACK_ID_BY_MENAGERIE_PATH[m.xml_path], m.category_label]));

/** One robot, every room, in this process's own WASM module. */
async function sweepRobot(packId) {
  const mujoco = await loadMujocoForTests();
  const demo = createNodeDemo(mujoco);
  // Never touch mujoco.HEAPU8: it is not exported, and reading it aborts the module.
  const heapMB = () => heapBytes(demo.model) / 1048576 || NaN;
  const rows = [];
  for (const envId of rooms) {
    const row = { packId, envId, category: categoryOf.get(packId) || '?', verdict: 'ok', why: [] };
    const t0 = Date.now();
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
      const xp = () => Array.from(demo.simulation.xpos.subarray(watch * 3, watch * 3 + 3));
      const p0 = props.map((p) => Array.from(demo.simulation.qpos.subarray(p.qadr, p.qadr + 3)));
      const w0 = xp();
      const dt = m.getOptions().timestep;
      for (let i = 0, n = Math.round(HOLD_SECONDS / dt); i < n; i++) demo.simulation.step();
      const finite = Array.from(demo.simulation.qpos).every(Number.isFinite);
      if (!finite) { row.verdict = 'FAIL'; row.why.push('state went non-finite'); }
      const w1 = xp();
      row.robotDrift = Math.hypot(w1[0] - w0[0], w1[1] - w0[1], w1[2] - w0[2]);
      row.propDrift = props.reduce((acc, p, k) => {
        const q = demo.simulation.qpos;
        return Math.max(acc, Math.hypot(q[p.qadr] - p0[k][0], q[p.qadr + 1] - p0[k][1], q[p.qadr + 2] - p0[k][2]));
      }, 0);
      if (finite && row.propDrift > 1e-3) { row.why.push(`a prop moved ${(row.propDrift * 1000).toFixed(1)} mm`); if (row.verdict === 'ok') row.verdict = 'WARN'; }
      if (finite && row.robotDrift > 0.05) { row.why.push(`robot drifted ${(row.robotDrift * 100).toFixed(1)} cm`); if (row.verdict === 'ok') row.verdict = 'WARN'; }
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
  '',
  '| verdict | robot | category | room | placed at | base | reach m | props | robot drift mm | prop drift mm | heap MB | notes |',
  '|---|---|---|---|---|---|---|---|---|---|---|---|',
  ...rows.map((r) => `| ${r.verdict} | ${r.packId} | ${r.category} | ${r.envId} | ${r.slot || '—'} | ${r.baseType || '—'} | ${Number.isFinite(r.reach) ? r.reach.toFixed(2) : '—'} | ${r.props ?? '—'} | ${fmt(r.robotDrift)} | ${fmt(r.propDrift, 2)} | ${Number.isFinite(r.heapMB) ? r.heapMB.toFixed(0) : '—'} | ${[...r.why, ...(r.warnings || [])].join('; ').replace(/\|/g, '/')} |`),
  '',
];
fs.writeFileSync(path.join(OUT_DIR, 'report.md'), lines.join('\n'));
console.log(`\nok ${count('ok')}, WARN ${count('WARN')}, FAIL ${count('FAIL')} — ${path.join(OUT_DIR, 'report.md')}`);
process.exit(0);
