// tools/profile-digest.mjs
//
// A digest of the code that measures a robot's placement profile. The generator
// (tools/gen-robot-profiles.mjs) records it in robotProfiles.js as SOURCE_DIGEST, and
// test:profiles recomputes it, so a change to that code made without bumping
// PROFILE_VERSION and regenerating fails the test instead of shipping stale profiles.
//
// Node only: it reads source files. It covers all of robotProfile.js, where the
// measurement lives, and, starting from the functions elsewhere that decide what is
// measured (ROOTS), every top-level declaration they reach: helpers in the same file,
// exported or not, and imports from other modules, followed transitively.
//
// Why the closure. The first version hashed five named functions' own text and missed
// every helper they call, including pairGeomIds (the change that needed PROFILE_VERSION
// 4). The second listed more functions by hand and still missed applyPose, robotNames,
// cleanPlanes, attrsOf and attrList (review E, 2026-12-11). Following references
// mechanically cannot forget a helper; it can only include too much, which costs one
// unnecessary regeneration rather than a stale table.
//
// The parse relies on this codebase's layout: every top-level declaration starts in
// column 0 and nothing inside one does. An identifier is followed when it names a
// top-level declaration of the same file or an `import { ... }` binding. Over-matching
// (a name inside a string) only widens the closure. A root that cannot be found throws.
//
// Comment-only lines are left out, so rewording a comment does not force a regeneration.

import fs from 'node:fs';
import path from 'node:path';

const REPO = new URL('../', import.meta.url);

const WHOLE_FILES = ['examples/utils/robotProfile.js'];
// The generated table itself: profileRobot reads it, and hashing it would make the
// digest depend on its own output.
const EXCLUDED_FILES = ['examples/utils/robotProfiles.js'];
// chooseHomePose and includedFiles decide which pose a pack is measured in (aloha's
// lives in an included file; reading only the entry's measured it at qpos0).
const ROOTS = [
  ['examples/utils/environmentLoader.js', ['profileRobot', 'pairGeomIds']],
  ['examples/utils/environmentComposer.js', ['sceneSettingsXml', 'robotProbeXml', 'cleanRobotXmlDetailed']],
  ['examples/utils/robotPacks.js', ['extractAndStripKeyframes', 'chooseHomePose', 'includedFiles']],
];

const DECL = /^(?:export\s+)?(?:async\s+)?(?:function\*?\s+([A-Za-z_$][\w$]*)|(?:const|let|var|class)\s+([A-Za-z_$][\w$]*))/;

/** A file's top-level declarations (name -> source text) and its named imports. */
export function parseModule(file, text) {
  const decls = new Map();
  const imports = new Map();
  for (const m of text.matchAll(/^import\s*\{([^}]*)\}\s*from\s*'([^']+)'/gm)) {
    const from = path.posix.normalize(path.posix.join(path.posix.dirname(file), m[2]));
    for (const part of m[1].split(',').map((x) => x.trim()).filter(Boolean)) {
      const [orig, local] = part.split(/\s+as\s+/).map((x) => x.trim());
      imports.set(local || orig, { file: from, name: orig });
    }
  }
  let cur = null;
  let buf = [];
  const flush = () => { if (cur) decls.set(cur, buf.join('\n')); };
  for (const line of text.split('\n')) {
    const m = DECL.exec(line);
    if (m) { flush(); cur = m[1] || m[2]; buf = [line]; continue; }
    if (/^(import\b|export\s*\{)/.test(line)) { flush(); cur = null; buf = []; continue; }
    if (cur) buf.push(line);
  }
  flush();
  return { decls, imports };
}

/**
 * Every declaration reachable from `roots`, in a fixed order. `read(file)` returns a
 * file's text (the test passes an edited copy).
 */
export function declarationClosure(roots, read, { whole = WHOLE_FILES, excluded = EXCLUDED_FILES } = {}) {
  const parsed = new Map();
  const mod = (file) => {
    if (!parsed.has(file)) parsed.set(file, parseModule(file, read(file)));
    return parsed.get(file);
  };
  const seen = new Set();
  const out = [];
  const queue = roots.flatMap(([file, names]) => names.map((name) => ({ file, name })));
  while (queue.length) {
    const { file, name } = queue.shift();
    const key = `${file}#${name}`;
    if (seen.has(key) || whole.includes(file) || excluded.includes(file)) continue;
    seen.add(key);
    const { decls, imports } = mod(file);
    const src = decls.get(name);
    if (src === undefined) throw new Error(`profile digest: ${name} is not a top-level declaration of ${file}`);
    out.push({ file, name, src });
    const code = codeLines(src).replace(/\/\*[\s\S]*?\*\//g, '').replace(/\/\/.*$/gm, '');
    for (const id of new Set(code.match(/[A-Za-z_$][\w$]*/g) || [])) {
      if (id === name) continue;
      if (decls.has(id)) queue.push({ file, name: id });
      else if (imports.has(id)) queue.push(imports.get(id));
    }
  }
  return out;
}

/** The lines of `text` that are code: no blank lines, no line or block comments on their own lines. */
export function codeLines(text) {
  const out = [];
  let inBlock = false;
  for (const line of String(text).split('\n')) {
    const t = line.trim();
    if (inBlock) { if (t.includes('*/')) inBlock = false; continue; }
    if (t.startsWith('/*')) { if (!t.includes('*/')) inBlock = true; continue; }
    if (t === '' || t.startsWith('//')) continue;
    out.push(line);
  }
  return out.join('\n');
}

function fnv1a(text) {
  let h = 0x811c9dc5;
  for (let i = 0; i < text.length; i++) {
    h ^= text.charCodeAt(i);
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h.toString(16).padStart(8, '0');
}

const readRepo = (file) => fs.readFileSync(new URL(file, REPO), 'utf8');

/**
 * The inputs as they are now: the whole files, then each reachable declaration headed
 * by where it lives. `read` replaces the file reader, for the test's controls.
 */
export function profileDigestSources(read = readRepo) {
  return [
    ...WHOLE_FILES.map(read),
    ...declarationClosure(ROOTS, read).map((d) => `${d.file}#${d.name}\n${d.src}`),
  ];
}

/** `sources` replaces the inputs, for the test's controls. */
export function profileSourceDigest(sources = null) {
  const parts = sources || profileDigestSources();
  return fnv1a(parts.map(codeLines).join('\n\u0000\n'));
}
