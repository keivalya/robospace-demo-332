// A byte cache for ensureRobotPack() that persists on disk, for Node tests and tools.
//
// The browser caches packs in IndexedDB; Node has none, so before this every test
// and tool that touched a robot pack re-downloaded it — 33 MB for Panda, 73 MB for
// Stretch — on every single run. The environment gate composes several robots into
// several rooms, and the physics-parity check has to run offline once warm, so both
// need the bytes to survive between runs.
//
// Keys are the same strings robotPacks.js uses for IndexedDB
// ("<repo>@<commit>/<upstreamDir>/<path>"), so a cache entry is pinned to a commit
// exactly as it is in the browser and a pin move can never serve stale bytes.
//
// Lives under .cache/ (gitignored). Delete the directory to force a refetch.

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const DEFAULT_DIR = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', '.cache', 'robot-packs');

/** Turns a cache key into a relative file path that cannot leave the cache dir. */
function keyToRelPath(key) {
  return key
    .split('/')
    .map((seg) => seg.replace(/[^A-Za-z0-9._@-]/g, '_'))
    .map((seg) => (seg === '' || seg === '.' || seg === '..' ? '_' : seg))
    .join(path.sep);
}

export function createDiskPackCache(dir = process.env.ROBOSPACE_PACK_CACHE || DEFAULT_DIR) {
  const stats = { hits: 0, misses: 0, writes: 0 };
  return {
    dir,
    stats,
    async get(key) {
      const file = path.join(dir, keyToRelPath(key));
      try {
        const buf = fs.readFileSync(file);
        stats.hits += 1;
        return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
      } catch (_) {
        stats.misses += 1;
        return null;
      }
    },
    async set(key, bytes) {
      const file = path.join(dir, keyToRelPath(key));
      fs.mkdirSync(path.dirname(file), { recursive: true });
      // Write to a temp name then rename, so an interrupted run can never leave a
      // truncated mesh that a later run would treat as a hit.
      const tmp = `${file}.${process.pid}.tmp`;
      fs.writeFileSync(tmp, bytes);
      fs.renameSync(tmp, file);
      stats.writes += 1;
    },
  };
}
