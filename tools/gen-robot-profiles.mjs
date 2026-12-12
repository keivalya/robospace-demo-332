// Precomputes every pinned robot's placement profile, so placing a robot in a room does
// not have to compile it alone first.
//
//   npm run profiles                    (all packs; files from the local Menagerie checkout)
//   npm run profiles -- franka_panda    (only these; the rest of the table is kept)
//
// Why: the WASM heap is capped at 2 GB and never shrinks, and room placement compiles
// the robot twice: once alone to measure it (environmentLoader.profileRobot), then in
// the room. Measured 2026-12-11 in Node, loading the robot alone first as a user does
// (Robot picker, then a room):
//
//   robot             robot alone   room, measuring at runtime   room, profile known
//   toddlerbot_2xm    1465 MB       out of memory                fits, 1750 MB
//   apptronik_apollo  1470 MB       out of memory                fits, 1811 MB
//   fourier_n1        1323 MB       out of memory                out of memory
//
// The profile is measured by the product's own code: this drives applyEnvironment()
// and records what profileRobot() hands its cache, under the same key the browser
// looks up (pack id, pack commit, PROFILE_VERSION). A pack bump or a profile change
// makes the shipped entry miss, and the browser measures at runtime as before; npm
// run test:profiles says when the table is stale.
//
// Each robot runs in its own child process with a fresh WASM module (see env-sweep.mjs).

import fs from 'node:fs';
import os from 'node:os';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

import { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk } from '../test/envHarness.mjs';
import { createLocalMenagerieFetch } from '../test/localMenagerieFetch.mjs';
import { applyEnvironment } from '../examples/utils/environmentLoader.js';
import { profileSourceDigest } from './profile-digest.mjs';
import { PACK_ID_BY_MENAGERIE_PATH } from '../examples/utils/robotPacks.js';
import { PROFILE_VERSION } from '../examples/utils/robotProfile.js';

const OUT = fileURLToPath(new URL('../examples/utils/robotProfiles.js', import.meta.url));
const PREFIX = 'robospace-profile/';
// Any room will do: the profile is of the robot alone. The smallest one is quickest.
const ROOM = 'living_room';

const WORKER = process.argv[2] === '--worker';
const args = process.argv.slice(WORKER ? 3 : 2);
const allPacks = [...new Set(Object.values(PACK_ID_BY_MENAGERIE_PATH))].sort();
const packs = args.length ? allPacks.filter((id) => args.includes(id)) : allPacks;
const unknown = args.filter((a) => !allPacks.includes(a));
if (unknown.length) {
  console.error(`unknown pack id(s): ${unknown.join(', ')}`);
  process.exit(2);
}
if (!process.env.ROBOSPACE_PROFILE_NETWORK) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });

async function profileOne(packId) {
  const mujoco = await loadMujocoForTests();
  const demo = createNodeDemo(mujoco);
  const got = {};
  const cache = {
    async get() { return null; },
    async set(key, bytes) { if (key.startsWith(PREFIX)) got[key] = JSON.parse(new TextDecoder().decode(bytes)); },
  };
  let error = null;
  try {
    await applyEnvironment(demo, {
      envId: ROOM, robot: { kind: 'pack', id: packId }, readRoomXml: readRoomXmlFromDisk, cache, shippedProfiles: false,
    });
  } catch (e) {
    // The profile is recorded before the room is composed, so a robot that measures
    // but does not fit in a room (fourier_n1) still gets one.
    error = String(e.message || e).split('\n')[0].slice(0, 160);
  }
  return { packId, profiles: got, error };
}

// A worker that has not finished in this long is stuck, and would hold the whole run open
// forever: on 2026-12-11 one sat idle at 0% CPU for 7 minutes (ufactory_xarm7__hand,
// which profiled in under a second when rerun). It is a limit on the whole worker, not
// on silence (a worker prints only its result). The worker is killed and reported, and
// keeps any entry it had; rerun the pack by name (npm run profiles -- <id>) to fill it
// in, with ROBOSPACE_PROFILE_TIMEOUT_MS raised for a pack that is really that slow.
const WORKER_TIMEOUT_MS = Number(process.env.ROBOSPACE_PROFILE_TIMEOUT_MS) || 180000;

function runWorker(packId) {
  return new Promise((resolve) => {
    const child = spawn(process.execPath, [...process.execArgv, fileURLToPath(import.meta.url), '--worker', packId],
      { stdio: ['ignore', 'pipe', 'pipe'], env: process.env });
    let out = '';
    let err = '';
    let timedOut = false;
    const timer = setTimeout(() => { timedOut = true; child.kill('SIGKILL'); }, WORKER_TIMEOUT_MS);
    child.stdout.on('data', (d) => { out += d; });
    child.stderr.on('data', (d) => { err += d; });
    child.on('close', (code) => {
      clearTimeout(timer);
      const line = out.split('\n').find((l) => l.startsWith('@@PROFILE '));
      if (line) { resolve(JSON.parse(line.slice(10))); return; }
      const why = timedOut ? `no result after ${WORKER_TIMEOUT_MS / 1000} s; killed` : `worker exited ${code}: ${(err.trim().split('\n').pop() || 'no output').slice(0, 160)}`;
      resolve({ packId, profiles: {}, error: why });
    });
  });
}

if (WORKER) {
  const res = await profileOne(packs[0]);
  process.stdout.write(`@@PROFILE ${JSON.stringify(res)}\n`);
  process.exit(0);
}

// Keep entries for packs not re-run this time. Only while they were made by this code:
// the table carries one SOURCE_DIGEST for every entry, so rerunning a few packs after
// the profiling code changed would stamp the new digest over stale profiles and
// test:profiles would pass on them (review E, 2026-12-11). A partial run is for filling
// in a pack a full run missed, nothing else.
let table = {};
if (args.length && fs.existsSync(OUT)) {
  const mod = await import(`${OUT}?t=${Date.now()}`);
  if (mod.SOURCE_DIGEST !== profileSourceDigest() || mod.PROFILES_FOR_VERSION !== PROFILE_VERSION) {
    console.error(`The table was made with other profiling code (digest ${mod.SOURCE_DIGEST}, version ${mod.PROFILES_FOR_VERSION}; `
      + `the code is now ${profileSourceDigest()}, version ${PROFILE_VERSION}). Run every pack: npm run profiles`);
    process.exit(2);
  }
  table = { ...mod.ROBOT_PROFILES };
}

const jobs = Math.max(1, Number(process.env.ROBOSPACE_PROFILE_JOBS) || Math.min(4, os.cpus().length));
const queue = [...packs];
const missing = [];
await Promise.all(Array.from({ length: jobs }, async () => {
  while (queue.length) {
    const packId = queue.shift();
    const res = await runWorker(packId);
    const keys = Object.keys(res.profiles);
    // Replace a pack's entries only with a result: a rerun that times out keeps the old one.
    if (keys.length) for (const key of Object.keys(table)) if (key.includes(`/pack/${packId}@`)) delete table[key];
    for (const key of keys) table[key] = res.profiles[key];
    if (!keys.length) missing.push(`${packId}: ${res.error || 'no profile recorded'}`);
    console.log(`${keys.length ? 'ok  ' : 'NONE'} ${packId}${res.error ? `  (room: ${res.error})` : ''}`);
  }
}));

const keys = Object.keys(table).sort();
const lines = [
  '// examples/utils/robotProfiles.js',
  '//',
  '// GENERATED by tools/gen-robot-profiles.mjs (npm run profiles). Do not edit.',
  '//',
  '// Every pinned robot\'s placement profile (robotProfile.measureRobotProfile, plus',
  '// robotBodyCount and names), keyed exactly as environmentLoader.profileRobot keys its',
  '// cache (packProfileKey): pack id, commit, a digest of the manifest\'s entry and scene',
  '// settings, and PROFILE_VERSION. SOURCE_DIGEST is tools/profile-digest.mjs when this was',
  '// generated; test:profiles fails when the profiling code no longer matches it. A shipped profile saves compiling',
  '// the robot alone before a room is composed around it, which is the difference between',
  '// fitting in the 2 GB heap and not for the heaviest robots (see the generator).',
  '// An entry that no longer matches its pack is simply not found.',
  '',
  `export const PROFILES_FOR_VERSION = ${PROFILE_VERSION};`,
  `export const SOURCE_DIGEST = ${JSON.stringify(profileSourceDigest())};`,
  '',
  'export const ROBOT_PROFILES = {',
  ...keys.map((k) => `  ${JSON.stringify(k)}: ${JSON.stringify(table[k])},`),
  '};',
  '',
];
fs.writeFileSync(OUT, lines.join('\n'));
console.log(`\n${keys.length} profile(s) -> ${OUT} (${(fs.statSync(OUT).size / 1024).toFixed(0)} KB)`);
if (missing.length) console.log(`no profile for:\n  ${missing.join('\n  ')}`);
process.exit(0);
