// Shipped robot profiles (examples/utils/robotProfiles.js, from npm run profiles).
//
//   npm run test:profiles            all checks (~1 min; the heap check loads toddlerbot twice)
//   npm run test:profiles -- quick   skip the heap check
//
// 1. Current: every pinned pack that can load has an entry under the key the browser
//    looks up (environmentLoader.packProfileKey: pack id, commit, a digest of the
//    manifest's entry and scene settings, PROFILE_VERSION), and the profiling code is
//    the code the table was made with (SOURCE_DIGEST). A pack bump, a manifest edit or
//    a code change without regenerating fails here, instead of shipping stale profiles.
//    Control: editing a manifest's home pose in place must change the key.
// 2. Faithful: for a few robots, measuring at runtime gives exactly the shipped profile.
// 3. Worth it: toddlerbot_2xm, loaded alone first as the Robot picker does, then placed
//    in the kitchen, fits with the shipped profile. The control beside it is the same
//    sequence measuring at runtime, which must run out of memory: that is the failure
//    the table exists to remove (measured 2026-12-11, 2048 MB of 2048 MB).

import fs from 'node:fs';
import { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk } from './envHarness.mjs';
import { createLocalMenagerieFetch } from './localMenagerieFetch.mjs';
import { applyEnvironment, packProfileKey, profileStoreKey, uploadProfileKey } from '../examples/utils/environmentLoader.js';
import { profileSourceDigest, profileDigestSources, codeLines, declarationClosure } from '../tools/profile-digest.mjs';
import { ensureRobotPack, PACK_ID_BY_MENAGERIE_PATH, getRobotManifest } from '../examples/utils/robotPacks.js';
import { PROFILE_VERSION } from '../examples/utils/robotProfile.js';
import { ROBOT_PROFILES, PROFILES_FOR_VERSION, SOURCE_DIGEST } from '../examples/utils/robotProfiles.js';
import { finishSceneLoad } from '../examples/utils/spawnState.js';
import { heapBytes } from '../examples/utils/wasmHeap.js';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

if (!process.env.ROBOSPACE_PROFILE_NETWORK) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });

const QUICK = process.argv.includes('quick');
// The official module cannot be instantiated twice in one process (it aborts with
// "noExitRuntime was not exported"), and a heap measurement needs a fresh one anyway:
// each heap run is a child process.
const HEAP_RUN = process.argv.indexOf('--heap-run');
// Cannot load on this build at all (docs/environments.md, the sweep FAILs): no profile to ship.
const CANNOT_LOAD = new Set(['ms_human_700', 'shadow_dexee']);

let failures = 0;
const ok = (m) => console.log(`  ok    ${m}`);
const bad = (m) => { failures++; console.log(`  FAIL  ${m}`); };
const check = (cond, m) => (cond ? ok(m) : bad(m));
const noCache = { async get() { return null; }, async set() {} };
// The browser's own key, not a copy of how it is built.
const keyFor = (id) => profileStoreKey(packProfileKey(id));

async function heapRun(shippedProfiles) {
  const mujoco = await loadMujocoForTests();
  const demo = createNodeDemo(mujoco);
  const id = 'toddlerbot_2xm';
  const xmlPath = Object.keys(PACK_ID_BY_MENAGERIE_PATH).find((p) => PACK_ID_BY_MENAGERIE_PATH[p] === id);
  const dir = xmlPath.split('/')[0];
  const pack = await ensureRobotPack(mujoco, id, dir, { includeScene: true, cache: noCache });
  await demo.reloadScene(`${dir}/${pack.scene || pack.entry}`);
  finishSceneLoad(demo, { homePose: pack.homePose, settle: 0 });
  const alone = Math.round(heapBytes(demo.model) / 1048576);
  try {
    await applyEnvironment(demo, { envId: 'kitchen', robot: { kind: 'pack', id }, readRoomXml: readRoomXmlFromDisk, cache: noCache, shippedProfiles });
    return { ok: true, alone, after: Math.round(heapBytes(demo.model) / 1048576) };
  } catch (e) {
    return { ok: false, alone, code: e.code || String(e.message).slice(0, 80), after: Math.round(heapBytes(demo.model) / 1048576) };
  }
}

if (HEAP_RUN > 0) {
  const res = await heapRun(process.argv[HEAP_RUN + 1] === 'shipped');
  process.stdout.write(`@@HEAP ${JSON.stringify(res)}\n`);
  process.exit(0);
}

const runChild = (mode) => new Promise((resolve) => {
  const child = spawn(process.execPath, [...process.execArgv, fileURLToPath(import.meta.url), '--heap-run', mode],
    { stdio: ['ignore', 'pipe', 'pipe'], env: process.env });
  let out = '';
  let err = '';
  child.stdout.on('data', (d) => { out += d; });
  child.stderr.on('data', (d) => { err += d; });
  child.on('close', (code) => {
    const line = out.split('\n').find((l) => l.startsWith('@@HEAP '));
    resolve(line ? JSON.parse(line.slice(7)) : { ok: false, code: `child exited ${code}: ${err.trim().split('\n').pop()}` });
  });
});

console.log('\ncurrent');
check(PROFILES_FOR_VERSION === PROFILE_VERSION, `generated for PROFILE_VERSION ${PROFILES_FOR_VERSION}, the code is at ${PROFILE_VERSION}`);
check(SOURCE_DIGEST === profileSourceDigest(), `the profiling code is the code the table was made with${SOURCE_DIGEST === profileSourceDigest() ? '' : ' (it changed: bump PROFILE_VERSION if profiles change, then npm run profiles)'}`);
{
  // The digest must see the helpers, which the first version did not: an edit to
  // geomBox's body (robotProfile.js) or to pairGeomIds changes it; a comment does not.
  const src = profileDigestSources();
  const base = profileSourceDigest(src);
  check(base === profileSourceDigest(), 'the digest of the current sources is stable');
  const geomBoxAt = src[0].indexOf('export function geomBox(');
  const edited = src.slice();
  edited[0] = src[0].slice(0, geomBoxAt) + src[0].slice(geomBoxAt).replace('{', '{\n  const unused = 1;');
  check(geomBoxAt > 0 && profileSourceDigest(edited) !== base, 'an edit inside geomBox (a helper) changes the digest');
  const pairAt = src.findIndex((t) => t.startsWith('examples/utils/environmentLoader.js#pairGeomIds\n'));
  const edited2 = src.slice();
  edited2[pairAt] = src[pairAt].replace("c.tag !== 'pair'", "c.tag !== 'pairs'");
  check(pairAt >= 0 && edited2[pairAt] !== src[pairAt] && profileSourceDigest(edited2) !== base, 'an edit to pairGeomIds changes it');
  const commented = src.slice();
  commented[0] = src[0].replace('\n', '\n// a reworded comment\n/* and a block\n   comment */\n');
  check(commented[0] !== src[0] && profileSourceDigest(commented) === base, 'control: comment-only lines do not');
  check(codeLines('a\n  // c\n/**\n * d\n */\nb') === 'a\nb', 'codeLines drops line and block comments');

  // It follows references, so no helper can be left off a list (review E found five).
  const names = new Set(src.map((t) => t.split('\n')[0]));
  const want = ['environmentLoader.js#applyPose', 'environmentLoader.js#robotNames', 'environmentComposer.js#cleanPlanes',
    'environmentComposer.js#attrsOf', 'environmentComposer.js#attrList', 'robotPacks.js#chooseHomePose',
    'robotPacks.js#includedFiles', 'mujocoUtils.js#compileModel'];
  const lacking = want.filter((w) => ![...names].some((n) => n.endsWith(w)));
  check(!lacking.length, `the closure reaches the unexported helpers and imports (${lacking.length ? `lacks ${lacking.join(', ')}` : `${src.length - 1} declarations`})`);
  const real = (f) => fs.readFileSync(new URL(`../${f}`, import.meta.url), 'utf8');
  const editIn = (file, from, to) => (f) => (f === file ? real(f).replace(from, to) : real(f));
  const loader = 'examples/utils/environmentLoader.js';
  const poseEdit = editIn(loader, 'if (!homePose) return;', 'if (!homePose) return; void 0;');
  check(poseEdit(loader) !== real(loader) && profileSourceDigest(profileDigestSources(poseEdit)) !== base,
    'an edit inside applyPose, which nothing exports, changes the digest');
  const fallbackEdit = editIn('examples/utils/robotPacks.js', 'return visit(entry) || fallback || null;', 'return visit(entry) || null;');
  check(fallbackEdit('examples/utils/robotPacks.js') !== real('examples/utils/robotPacks.js')
    && profileSourceDigest(profileDigestSources(fallbackEdit)) !== base, "and so does one to chooseHomePose's scene-wrapper fallback");
  // Controls: code that does not decide a profile does not force a regeneration.
  const unrelated = editIn(loader, 'export async function applyEnvironment(', 'export async function applyEnvironment(/* x */');
  check(unrelated(loader) !== real(loader) && profileSourceDigest(profileDigestSources(unrelated)) === base,
    'control: an edit to applyEnvironment, which profiling does not reach, does not change it');
  const table = editIn('examples/utils/robotProfiles.js', 'export const ROBOT_PROFILES = {', 'export const ROBOT_PROFILES = { /* x */');
  check(profileSourceDigest(profileDigestSources(table)) === base, 'control: nor does the generated table it is stored in');
  let threw = false;
  try { declarationClosure([[loader, ['noSuchFunction']]], real); } catch (_) { threw = true; }
  check(threw, 'a root that is not there is an error, not a silently smaller digest');
}
{
  // An upload's profile key covers what the measurement reads, keyframe included.
  const pose = (q) => ({ qpos: [q, 0, 0], ctrl: [] });
  const a = uploadProfileKey('<mujoco/>', pose(0.1), []);
  check(a === uploadProfileKey('<mujoco/>', pose(0.1), []), 'control: the same upload keys the same');
  check(a !== uploadProfileKey('<mujoco/>', pose(0.2), []), 'an upload edited only in its home keyframe gets a new key');
  check(a !== uploadProfileKey('<mujoco/>', pose(0.1), [{ tag: 'pair', geom1: 'foot', geom2: 'floor' }]), 'and so does one edited only in its floor contact pairs');
  const loaderSrc = fs.readFileSync(new URL('../examples/utils/environmentLoader.js', import.meta.url), 'utf8');
  check(/uploadProfileKey\(cleaned, kf\.homePose, detail\.contact\)/.test(loaderSrc), 'applyEnvironment keys uploads with it (source scan)');
}
{
  // Control: the reviewer's mutation. A home pose edited in the manifest, same commit,
  // must not find the profile measured for the old pose.
  const id = 'tetheria_aero_hand_open';
  const m = getRobotManifest(id);
  const before = keyFor(id);
  const saved = m.sceneSettings.homePose.qpos[0];
  m.sceneSettings.homePose.qpos[0] = saved + 0.1;
  const after = keyFor(id);
  m.sceneSettings.homePose.qpos[0] = saved;
  check(before !== after && !ROBOT_PROFILES[after] && keyFor(id) === before,
    'control: editing a manifest home pose in place changes the key, so the old profile is not used');
}
const packs = [...new Set(Object.values(PACK_ID_BY_MENAGERIE_PATH))].sort();
const stale = packs.filter((id) => !CANNOT_LOAD.has(id) && !ROBOT_PROFILES[keyFor(id)]);
check(!stale.length, `every loadable pack has a profile for its pinned commit${stale.length ? ` (missing: ${stale.join(', ')}; run npm run profiles)` : ` (${packs.length - CANNOT_LOAD.size})`}`);
const orphans = Object.keys(ROBOT_PROFILES).filter((k) => !packs.some((id) => k === keyFor(id)));
check(!orphans.length, `no entry is for a pack or commit that no longer exists${orphans.length ? ` (${orphans.slice(0, 3).join(', ')})` : ''}`);

// Deep equality with a float tolerance: the same build and code should agree exactly,
// but JSON round trips are allowed their last bit.
function same(a, b, path = '') {
  if (typeof a === 'number' && typeof b === 'number') return Math.abs(a - b) <= 1e-12 * Math.max(1, Math.abs(a)) ? null : `${path}: ${a} vs ${b}`;
  if (Array.isArray(a) && Array.isArray(b)) {
    if (a.length !== b.length) return `${path}: length ${a.length} vs ${b.length}`;
    for (let i = 0; i < a.length; i++) { const d = same(a[i], b[i], `${path}[${i}]`); if (d) return d; }
    return null;
  }
  if (a && b && typeof a === 'object' && typeof b === 'object') {
    const keys = new Set([...Object.keys(a), ...Object.keys(b)]);
    for (const k of keys) { const d = same(a[k], b[k], `${path}.${k}`); if (d) return d; }
    return null;
  }
  return a === b ? null : `${path}: ${JSON.stringify(a)} vs ${JSON.stringify(b)}`;
}

console.log('\nfaithful');
const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
for (const id of ['franka_panda', 'robotstudio_so101', 'pal_tiago', 'leap_hand']) {
  const measured = {};
  const capture = {
    async get() { return null; },
    async set(k, v) { if (k.startsWith('robospace-profile/')) measured[k] = JSON.parse(new TextDecoder().decode(v)); },
  };
  await applyEnvironment(demo, { envId: 'living_room', robot: { kind: 'pack', id }, readRoomXml: readRoomXmlFromDisk, cache: capture, shippedProfiles: false });
  const k = keyFor(id);
  const diff = measured[k] ? same(measured[k], ROBOT_PROFILES[k]) : 'nothing was measured';
  check(!diff, `${id}: measuring at runtime gives the shipped profile${diff ? ` (${diff})` : ''}`);
}

if (!QUICK) {
  console.log('\nworth it: toddlerbot_2xm alone, then the kitchen');
  const [control, shipped] = await Promise.all([runChild('runtime'), runChild('shipped')]);
  check(!control.ok && control.code === 'ENV_OUT_OF_MEMORY',
    `control: measuring at runtime runs out of memory (${control.alone} MB alone, ${control.ok ? 'it fitted: the table is no longer needed for this robot, or the heap grew' : control.code})`);
  check(shipped.ok, `with the shipped profile it fits (${shipped.alone} MB alone, ${shipped.after} MB in the kitchen${shipped.ok ? '' : `; ${shipped.code}`})`);
}

console.log(failures ? `\n${failures} failure(s)` : '\nall profile checks passed');
process.exit(failures ? 1 : 0);
