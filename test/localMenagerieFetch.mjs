// test/localMenagerieFetch.mjs
//
// A fetch() for Node tools that serves mujoco_menagerie files from the local git
// checkout instead of jsDelivr / raw.githubusercontent. The URLs a robot pack asks
// for name a commit and a path; `git show <commit>:<path>` returns exactly those
// bytes (git objects are content-addressed), so the pack code under test runs
// unchanged and verifies the same files the browser would get — without
// downloading ~1.5 GB to sweep all 70 robots.
//
//   ROBOSPACE_MENAGERIE_DIR   the checkout (default: ../../mujoco_menagerie from here)
//
// Anything that is not a mujoco_menagerie URL goes to the real fetch.

import { execFile } from 'node:child_process';
import { promisify } from 'node:util';
import { fileURLToPath } from 'node:url';
import fs from 'node:fs';

const run = promisify(execFile);
const COMMIT = /^[0-9a-f]{7,40}$/;

export function menagerieDir() {
  return process.env.ROBOSPACE_MENAGERIE_DIR
    || fileURLToPath(new URL('../../mujoco_menagerie/', import.meta.url));
}

/** { commit, path } for a Menagerie URL, else null. */
export function parseMenagerieUrl(input) {
  let url;
  try { url = new URL(String(input)); } catch (_) { return null; }
  let m = null;
  if (url.hostname === 'cdn.jsdelivr.net') {
    m = /^\/gh\/google-deepmind\/mujoco_menagerie@([^/]+)\/(.+)$/.exec(url.pathname);
  } else if (url.hostname === 'raw.githubusercontent.com') {
    m = /^\/google-deepmind\/mujoco_menagerie\/([^/]+)\/(.+)$/.exec(url.pathname);
  }
  if (!m || !COMMIT.test(m[1])) return null;
  const path = decodeURIComponent(m[2]);
  // A path segment of ".." would let `git show` read outside the tree it names.
  if (path.split('/').some((seg) => seg === '..' || seg === '')) return null;
  return { commit: m[1], path };
}

export function createLocalMenagerieFetch({ repo = menagerieDir(), fallback = globalThis.fetch } = {}) {
  if (!fs.existsSync(repo)) throw new Error(`No mujoco_menagerie checkout at ${repo}; set ROBOSPACE_MENAGERIE_DIR.`);
  const stats = { served: 0, bytes: 0, missing: 0, passedThrough: 0 };
  const localFetch = async (input, init) => {
    const target = parseMenagerieUrl(typeof input === 'string' ? input : input?.url);
    if (!target) {
      stats.passedThrough += 1;
      return fallback(input, init);
    }
    try {
      const { stdout } = await run('git', ['-C', repo, 'show', `${target.commit}:${target.path}`],
        { encoding: 'buffer', maxBuffer: 512 * 1024 * 1024 });
      stats.served += 1;
      stats.bytes += stdout.length;
      return new Response(stdout, { status: 200 });
    } catch (_) {
      stats.missing += 1;
      return new Response('not in the local checkout', { status: 404 });
    }
  };
  localFetch.stats = stats;
  return localFetch;
}
