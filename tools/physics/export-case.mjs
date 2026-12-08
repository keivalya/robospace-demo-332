// Writes each physics-parity case to disk for native MuJoCo: the exact composed
// scene directory the WASM build compiled (robot pack files included) and a
// case.json with the start state, the control schedule and the file hashes.
//
//   node --import ./test/register.mjs tools/physics/export-case.mjs [case_id ...]
//   tools/physics/.venv/bin/python -I tools/physics/native_reference.py .cache/physics-cases/<case_id>
//
// Output: .cache/physics-cases/<case_id>/ (gitignored). Packs come from the disk
// cache (.cache/robot-packs), or the local mujoco_menagerie checkout when
// ROBOSPACE_LOCAL_MENAGERIE=1.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { loadMujocoForTests, createNodeDemo, readRoomXmlFromDisk } from '../../test/envHarness.mjs';
import { createDiskPackCache } from '../../test/diskPackCache.mjs';
import { createLocalMenagerieFetch } from '../../test/localMenagerieFetch.mjs';
import { CASES, buildCase } from './parityCase.mjs';

const OUT = fileURLToPath(new URL('../../.cache/physics-cases/', import.meta.url));
const FIXTURE = fileURLToPath(new URL('../../test/fixtures/upload_arm/scene.xml', import.meta.url));

const wanted = process.argv.slice(2);
const cases = wanted.length ? CASES.filter((c) => wanted.includes(c.id)) : CASES;
if (!cases.length) {
  console.error(`no such case; try: ${CASES.map((c) => c.id).join(', ')}`);
  process.exit(2);
}
if (process.env.ROBOSPACE_LOCAL_MENAGERIE) globalThis.fetch = createLocalMenagerieFetch({ fallback: globalThis.fetch });

const mujoco = await loadMujocoForTests();
const demo = createNodeDemo(mujoco);
const cache = createDiskPackCache();
const FS = mujoco.FS;

function writeUploadFixture() {
  for (const d of ['/working/custom_scenes', '/working/custom_scenes/upload_arm']) {
    try { FS.mkdir(d); } catch (_) { /* exists */ }
  }
  FS.writeFile('/working/custom_scenes/upload_arm/scene.xml', fs.readFileSync(FIXTURE, 'utf8'));
}

function copyOut(memDir, diskDir) {
  fs.rmSync(diskDir, { recursive: true, force: true });
  fs.mkdirSync(diskDir, { recursive: true });
  let n = 0;
  const walk = (rel) => {
    const full = rel ? `${memDir}/${rel}` : memDir;
    for (const name of FS.readdir(full)) {
      if (name === '.' || name === '..') continue;
      const r = rel ? `${rel}/${name}` : name;
      const st = FS.stat(`${memDir}/${r}`);
      if (FS.isDir(st.mode)) { fs.mkdirSync(path.join(diskDir, r), { recursive: true }); walk(r); }
      else { fs.writeFileSync(path.join(diskDir, r), FS.readFile(`${memDir}/${r}`)); n += 1; }
    }
  };
  walk('');
  return n;
}

for (const spec of cases) {
  if (spec.robot.kind === 'upload') writeUploadFixture();
  const built = await buildCase(demo, spec, { readRoomXml: readRoomXmlFromDisk, cache });
  const dir = path.join(OUT, spec.id);
  const files = copyOut(`/working/${built.sceneDir}`, dir);
  fs.writeFileSync(path.join(dir, 'case.json'), `${JSON.stringify({ ...built.caseJson, entry: built.entry }, null, 1)}\n`);
  const c = built.caseJson;
  console.log(`${spec.id}: ${files} files, nq=${c.nq} nu=${c.nu}, ${c.steps} steps of ${c.timestep}s → ${dir}`);
}
