// Regenerates examples/utils/robotManifests.js from a local mujoco_menagerie checkout.
//
//   node tools/gen-robot-manifests.mjs            # reads ../../mujoco_menagerie
//   MENAGERIE_DIR=/path/to/clone node tools/gen-robot-manifests.mjs
//
// Every robot in the simulator's Menagerie dropdown (examples/utils/menagerieManifest.js)
// becomes a *pinned pack*: the exact files its robot XML transitively needs, at a fixed
// commit. That is what lets any of them be placed in an environment, cached by commit,
// and referenced from a saved project without its meshes being inlined. Before this,
// only three robots were packs and the other 67 loaded through an unpinned crawler that
// fetched `@main`, so an upstream change could alter a saved project's robot silently.
//
// Pinning. Packs default to COMMIT. A robot that does not exist at COMMIT is pinned to
// NEWER_COMMIT instead, per pack, rather than moving the whole pin: moving COMMIT would
// change the models under every existing saved project, which is a physics change and
// has to be a deliberate decision, not a side effect of adding one robot. robotPacks.js
// already honours a per-manifest `commit` (Meta-World uses it).
//
// Reads files with `git show <commit>:<path>` and sizes with `git ls-tree`, so it needs
// no network and no GitHub API quota. The output is verified against the git tree, so a
// missed or malformed reference is a "not in tree" error rather than a short manifest.
//
// Deliberately dependency-free (regex, not a DOM parser) so it runs with bare node.

import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import { MENAGERIE_MODELS } from '../examples/utils/menagerieManifest.js';

const COMMIT = '71f066ad0be9cd271f7ed58c030243ef157af9f4';
const NEWER_COMMIT = '8161bba264d7fa7c99ca301e91e7fb44737676ad';
const JSDELIVR_FILE_LIMIT = 20 * 1024 * 1024;

const HERE = path.dirname(fileURLToPath(import.meta.url));
const OUT = path.join(HERE, '..', 'examples', 'utils', 'robotManifests.js');
const MENAGERIE_DIR = process.env.MENAGERIE_DIR || path.join(HERE, '..', '..', 'mujoco_menagerie');

// Ids that existing projects, labs, tasks and the agent registry already use. Every
// other pack id is derived from the Menagerie folder (see packIdFor).
const CURATED_IDS = {
  'franka_emika_panda/scene.xml': 'franka_panda',
  'hello_robot_stretch_3/scene.xml': 'stretch_3',
  'robotstudio_so101/scene.xml': 'robotstudio_so101',
  'universal_robots_ur5e/scene.xml': 'universal_robots_ur5e',
};

// ─── git access ─────────────────────────────────────────────────────────────

const git = (...args) => execFileSync('git', ['-C', MENAGERIE_DIR, ...args], {
  encoding: 'utf8', maxBuffer: 64 * 1024 * 1024, stdio: ['ignore', 'pipe', 'pipe'],
});

const treeCache = new Map();
function treeAt(commit) {
  if (!treeCache.has(commit)) {
    const sizes = new Map();
    for (const line of git('ls-tree', '-r', '-l', commit).split('\n')) {
      // "<mode> blob <sha> <size>\t<path>"
      const m = /^\d+ blob [0-9a-f]+\s+(\d+)\t(.+)$/.exec(line);
      if (m) sizes.set(m[2], Number(m[1]));
    }
    treeCache.set(commit, sizes);
  }
  return treeCache.get(commit);
}
const readAt = (commit, repoPath) => git('show', `${commit}:${repoPath}`);

// ─── path helpers ───────────────────────────────────────────────────────────

const dirOf = (p) => (p.includes('/') ? p.slice(0, p.lastIndexOf('/')) : '');
function joinRel(base, rel) {
  const out = [];
  for (const seg of `${base ? `${base}/` : ''}${rel}`.split('/')) {
    if (seg === '' || seg === '.') continue;
    if (seg === '..') out.pop();
    else out.push(seg);
  }
  return out.join('/');
}

const attr = (tagBody, name) => {
  const m = new RegExp(`(?:^|\\s)${name}\\s*=\\s*"([^"]*)"`).exec(tagBody);
  return m ? m[1] : null;
};
const tags = (xml, name) => {
  const found = [];
  const re = new RegExp(`<${name}\\b([^>]*)>`, 'g');
  let m;
  const noComments = xml.replace(/<!--[\s\S]*?-->/g, '');
  while ((m = re.exec(noComments)) !== null) found.push(m[1]);
  return found;
};

const TEXTURE_FILE_ATTRS = ['file', 'fileright', 'fileleft', 'fileup', 'filedown', 'filefront', 'fileback'];

/**
 * Collects every file an XML needs, following <include>.
 *
 * <include file> is relative to the including file. Asset files (mesh/skin/hfield
 * against <compiler meshdir>, textures against texturedir, `assetdir` setting both)
 * are ambiguous in practice: Meta-World's included xyz_base.xml only resolves against
 * the main model's directory, while Menagerie's ms_human_700 declares
 * "../geometry/..." in assets/asset/*.xml, which only resolves against the declaring
 * file's directory. Rather than encode a rule that one of them contradicts, each
 * reference is resolved both ways and whichever exists in the git tree is packed
 * (both, if both exist). Packing a file MuJoCo then ignores costs bytes; missing the
 * one it opens costs a failed compile.
 *
 * <asset><model file> (MuJoCo's attachable sub-model, used by iit_softfoot) is a
 * separate model with its own <compiler> scope, so it is collected recursively with
 * its own directory as the main-model directory, and the results merged.
 */
function collect(commit, upstreamDir, rootXml, baseDir = '') {
  const xmlFiles = [];
  const assets = new Set();
  const dirs = { mesh: '', texture: '' };
  const tree = treeAt(commit);
  const addAsset = (declaringXml, dir, file) => {
    const rel = dir ? `${dir}/${file}` : file;   // joined raw: a leading .. must climb from the declaring dir
    const candidates = [joinRel(baseDir, rel), joinRel(dirOf(declaringXml), rel)];
    const present = [...new Set(candidates)].filter((c) => tree.has(`${upstreamDir}/${c}`));
    // Nothing present: keep the main-model reading so the "not in tree" check names it.
    for (const c of (present.length ? present : [candidates[0]])) assets.add(c);
  };

  const visit = (relXml) => {
    if (xmlFiles.includes(relXml)) return;
    xmlFiles.push(relXml);
    const xml = readAt(commit, `${upstreamDir}/${relXml}`);
    for (const body of tags(xml, 'compiler')) {
      const assetdir = attr(body, 'assetdir');
      if (assetdir !== null) { dirs.mesh = assetdir; dirs.texture = assetdir; }
      const meshdir = attr(body, 'meshdir');
      if (meshdir !== null) dirs.mesh = meshdir;
      const texturedir = attr(body, 'texturedir');
      if (texturedir !== null) dirs.texture = texturedir;
    }
    for (const body of tags(xml, 'include')) {
      const file = attr(body, 'file');
      if (file) visit(joinRel(dirOf(relXml), file));
    }
    for (const body of tags(xml, 'model')) {
      const file = attr(body, 'file');
      if (!file) continue;
      const sub = joinRel(dirOf(relXml), file);
      const nested = collect(commit, upstreamDir, sub, dirOf(sub));
      for (const f of nested.xmlFiles) if (!xmlFiles.includes(f)) xmlFiles.push(f);
      for (const a of nested.assets) assets.add(a);
    }
    // Asset references are resolved after the whole include graph is read, because a
    // <compiler> in an included file still applies to meshes declared before it.
    visit.pending.push([relXml, xml]);
  };
  visit.pending = [];
  visit(rootXml);

  for (const [relXml, xml] of visit.pending) {
    for (const tag of ['mesh', 'skin', 'hfield']) {
      for (const body of tags(xml, tag)) {
        const file = attr(body, 'file');
        if (file) addAsset(relXml, dirs.mesh, file);
      }
    }
    for (const body of tags(xml, 'texture')) {
      for (const a of TEXTURE_FILE_ATTRS) {
        const file = attr(body, a);
        if (file) addAsset(relXml, dirs.texture, file);
      }
    }
  }
  return { xmlFiles, assets, assetRoot: dirs.mesh };
}

function filesWithSizes(id, commit, upstreamDir, relPaths) {
  const tree = treeAt(commit);
  return relPaths.map((rel) => {
    const size = tree.get(`${upstreamDir}/${rel}`);
    if (size === undefined) throw new Error(`${id}: ${rel} is referenced but not in the git tree at ${commit.slice(0, 8)}`);
    return { path: rel, size, viaRaw: size > JSDELIVR_FILE_LIMIT };
  });
}

// ─── scene wrapper settings ──────────────────────────────────────────────────

/**
 * What a Menagerie scene wrapper contributes to the robot's PHYSICS, as opposed to
 * its stage (floor, sky, lights, cameras, demo objects). An environment includes only
 * the robot file, so without these a robot in a room ran different physics from the
 * same robot in its own scene: rainbow_robotics_rby1 lost implicitfast, the elliptic
 * cone and impratio 100 and blew up within 10 ms; apptronik_apollo and toddlerbot
 * lost the explicit foot-floor contact pairs that are their only contact with the
 * ground; four robots (unitree_h1, fourier_n1, google_barkour_vb,
 * tetheria_aero_hand_open) keep their home keyframe in the scene and lost it.
 *
 * Every top-level element of a scene wrapper is either carried (CARRIED), ignored for
 * a stated reason (IGNORED), or generation stops, so a new upstream element gets a
 * human decision rather than a silent default.
 */
const IGNORED_SCENE_ELEMENTS = {
  include: 'the robot itself',
  visual: 'rendering only',
  statistic: 'camera framing only',
  asset: 'the stage: floor and sky textures, scene object meshes',
  worldbody: 'the stage: floor, lights, cameras, demo objects (contact pairs to its floor are remapped)',
  default: 'classes for the stage\'s own bodies (aloha "frame"); a main-level default is refused below',
  tendon: 'tendons between the stage\'s own objects (robotiq_2f85 hook)',
  keyframe: 'read for the home pose; the keyframe itself is never carried (see robotPacks.extractAndStripKeyframes)',
};
const CARRIED_SCENE_ELEMENTS = ['compiler', 'option', 'contact'];
// Path attributes resolve against the scene's directory and only concern its stage.
const SCENE_COMPILER_DROP = new Set(['meshdir', 'texturedir', 'assetdir']);
const SCENE_COMPILER_KEEP = new Set(['angle', 'eulerseq', 'autolimits', 'inertiafromgeom', 'boundmass', 'boundinertia',
  'balanceinertia', 'settotalmass', 'fitaabb', 'alignfree', 'inertiagrouprange']);

const attrsOf = (tagBody) => Object.fromEntries([...tagBody.matchAll(/([A-Za-z_][\w-]*)\s*=\s*"([^"]*)"/g)].map((m) => [m[1], m[2]]));

/** Top-level children of <mujoco>, as [name, outer XML] in document order. */
function topLevelElements(xml) {
  const inner = /<mujoco\b[^>]*>([\s\S]*)<\/mujoco>/.exec(xml.replace(/<!--[\s\S]*?-->/g, ''));
  if (!inner) return [];
  const out = [];
  let depth = 0;
  let start = -1;
  let name = null;
  for (const t of inner[1].matchAll(/<(\/?)([A-Za-z]+)\b[^>]*?(\/?)>/g)) {
    if (t[1]) {
      depth -= 1;
      if (depth === 0) out.push([name, inner[1].slice(start, t.index + t[0].length)]);
      continue;
    }
    if (depth === 0) { start = t.index; name = t[2]; }
    if (t[3]) { if (depth === 0) out.push([name, t[0]]); } else depth += 1;
  }
  return out;
}

function sceneSettingsFor(id, sceneXml, robotXmls) {
  const settings = {};
  const elements = topLevelElements(sceneXml);
  const includeAt = elements.findIndex(([n]) => n === 'include');
  for (const [nm, xml] of elements) {
    if (CARRIED_SCENE_ELEMENTS.includes(nm)) continue;
    if (!(nm in IGNORED_SCENE_ELEMENTS)) {
      throw new Error(`${id}: the scene wrapper has a top-level <${nm}>; decide whether it is physics (carry it) or stage (ignore it) in gen-robot-manifests.mjs`);
    }
    if (nm === 'default' && /^<default>\s*<(?!default\b)/.test(xml)) {
      throw new Error(`${id}: the scene wrapper sets main-level defaults, which would reach the robot; decide by hand`);
    }
  }

  const compiler = {};
  for (const [nm, xml] of elements) {
    if (nm !== 'compiler') continue;
    for (const [k, v] of Object.entries(attrsOf(/<compiler\b([^>]*)>/.exec(xml)[1]))) {
      if (SCENE_COMPILER_DROP.has(k)) continue;
      if (!SCENE_COMPILER_KEEP.has(k)) throw new Error(`${id}: scene <compiler ${k}> is not classified`);
      compiler[k] = v;
    }
  }
  if (Object.keys(compiler).length) settings.compiler = compiler;

  const robotOptionAttrs = new Set(robotXmls.flatMap((x) => tags(x, 'option').flatMap((b) => Object.keys(attrsOf(b)))));
  const options = [];
  elements.forEach(([nm, xml], i) => {
    if (nm !== 'option') return;
    const attrs = attrsOf(/<option\b([^>]*)>/.exec(xml)[1]);
    // Before the include, the robot's own option would win in the original scene;
    // after it in a room, the scene's would. Only safe if they never set the same thing.
    const clash = Object.keys(attrs).filter((k) => robotOptionAttrs.has(k));
    if (i < includeAt && clash.length) throw new Error(`${id}: scene option ${clash.join(',')} precedes the include and the robot sets it too`);
    const flag = /<flag\b([^>]*)>/.exec(xml);
    options.push(flag ? { ...attrs, flag: attrsOf(flag[1]) } : attrs);
  });
  if (options.length) settings.option = options;

  const contact = [];
  for (const [nm, xml] of elements) {
    if (nm !== 'contact') continue;
    for (const m of xml.matchAll(/<(pair|exclude)\b([^>]*)>/g)) {
      const a = attrsOf(m[2]);
      if (a.class) throw new Error(`${id}: a scene contact ${m[1]} uses class "${a.class}", whose default is not carried`);
      contact.push({ tag: m[1], ...a });
    }
  }
  if (contact.length) {
    settings.contact = contact;
    const world = elements.find(([nm]) => nm === 'worldbody')?.[1] || '';
    settings.floorGeoms = [...world.matchAll(/<geom\b([^>]*)>/g)].map((m) => attrsOf(m[1]))
      .filter((a) => a.type === 'plane' && a.name).map((a) => a.name);
  }

  const key = /<key\b([^>]*)>/.exec(elements.filter(([nm]) => nm === 'keyframe').map(([, x]) => x).join(''));
  if (key) {
    const a = attrsOf(key[1]);
    const nums = (v) => (v ? v.trim().split(/\s+/).map(Number) : []);
    const qpos = nums(a.qpos);
    const ctrl = nums(a.ctrl);
    if ([...qpos, ...ctrl].some((x) => !Number.isFinite(x))) throw new Error(`${id}: unreadable keyframe in the scene wrapper`);
    if (qpos.length || ctrl.length) settings.homePose = { name: a.name || null, qpos, ctrl };
  }
  return Object.keys(settings).length ? settings : null;
}

// ─── pack ids ───────────────────────────────────────────────────────────────

const folderCounts = new Map();
for (const m of MENAGERIE_MODELS) folderCounts.set(m.maker_folder, (folderCounts.get(m.maker_folder) || 0) + 1);

function packIdFor(model) {
  if (CURATED_IDS[model.xml_path]) return CURATED_IDS[model.xml_path];
  const folder = model.maker_folder;
  if (folderCounts.get(folder) === 1) return folder;
  // Two robots share a folder (Panda + its hand, xArm7 + its hand): suffix the model.
  const base = (model.id.split('/').pop() || 'model').replace(/[^A-Za-z0-9_-]/g, '_');
  return `${folder}__${base}`;
}

// ─── build ──────────────────────────────────────────────────────────────────

const results = [];
const seenIds = new Set();
for (const model of MENAGERIE_MODELS) {
  const upstreamDir = model.maker_folder;
  const sceneRel = model.xml_path.slice(upstreamDir.length + 1);
  const commit = treeAt(COMMIT).has(model.xml_path) ? COMMIT : NEWER_COMMIT;
  if (!treeAt(commit).has(model.xml_path)) throw new Error(`${model.xml_path} exists at neither pin`);

  const id = packIdFor(model);
  if (seenIds.has(id)) throw new Error(`duplicate pack id ${id}`);
  seenIds.add(id);

  // The robot entry is what the dropdown scene includes. A handful of dropdown entries
  // are the robot file itself (hand.xml, d435i.xml), and one (iit_softfoot) defines
  // the robot inline next to its own floor; for those the entry is the scene file and
  // environment composition removes the world-level floor (see robotPacks.cleanRobotXml).
  const sceneXml = readAt(commit, model.xml_path);
  const firstInclude = tags(sceneXml, 'include').map((b) => attr(b, 'file')).find(Boolean);
  const entry = firstInclude ? joinRel(dirOf(sceneRel), firstInclude) : sceneRel;
  const entryIsScene = !firstInclude;

  const robot = collect(commit, upstreamDir, entry);
  const robotPaths = [...robot.xmlFiles, ...[...robot.assets].sort()];
  const scene = collect(commit, upstreamDir, sceneRel);
  const sceneOnly = [...scene.xmlFiles, ...[...scene.assets].sort()].filter((p) => !robotPaths.includes(p));

  const sceneSettings = entryIsScene ? null
    : sceneSettingsFor(id, sceneXml, robot.xmlFiles.map((rel) => readAt(commit, `${upstreamDir}/${rel}`)));
  const files = filesWithSizes(id, commit, upstreamDir, robotPaths);
  const sceneFiles = filesWithSizes(id, commit, upstreamDir, sceneOnly);
  const totalBytes = files.reduce((s, f) => s + f.size, 0);
  results.push({
    id, upstreamDir, commit, entry, entryIsScene, scene: sceneRel,
    label: model.name, category: model.category_label || 'Other', xmlPath: model.xml_path,
    assetRoot: robot.assetRoot, totalBytes, files, sceneFiles, sceneSettings,
  });
  console.log(`  ${id.padEnd(34)} ${String(files.length).padStart(4)} files ${(totalBytes / 1048576).toFixed(1).padStart(6)} MB${commit === COMMIT ? '' : `  @${commit.slice(0, 8)}`}`);
}

// ─── emit ───────────────────────────────────────────────────────────────────

const q = JSON.stringify;
const lines = [
  '// examples/utils/robotManifests.js',
  '//',
  '// GENERATED — do not hand-edit. Regenerate with tools/gen-robot-manifests.mjs.',
  '//',
  '// One pinned pack per robot in the Menagerie dropdown. `files` are exactly what the',
  "// robot XML (`entry`) transitively needs, resolved against <compiler meshdir|texturedir|",
  "// assetdir> the way MuJoCo does. `sceneFiles` are the extra files of Menagerie's own",
  '// scene wrapper (`scene`), fetched only when a robot is shown in that scene rather than',
  '// composed into a generated scene or an environment, so a generated scene.xml can never',
  "// be mistaken for a pack file. `commit` appears only where a pack is not at",
  '// MENAGERIE_COMMIT.',
  '//',
  "// `sceneSettings` is what the scene wrapper adds to the robot's physics (its <compiler>",
  '// and <option>, contact pairs, a home keyframe kept in the scene), carried into',
  '// environments; see sceneSettingsFor() in the generator for what is left out and why.',
  '//',
  "// `size` drives the download progress readout. `viaRaw` marks files that exceed",
  "// jsDelivr's 20 MB per-file cap and must come from raw.githubusercontent.com.",
  '',
  `export const MENAGERIE_COMMIT = ${q(COMMIT)};`,
  '',
  '/** Menagerie dropdown path ("<folder>/<scene>.xml") → pack id. */',
  'export const PACK_ID_BY_MENAGERIE_PATH = {',
  ...results.map((r) => `  ${q(r.xmlPath)}: ${q(r.id)},`),
  '};',
  '',
  'export const ROBOT_MANIFESTS = {',
];
const fileLine = (f) => `      { path: ${q(f.path)}, size: ${f.size}${f.viaRaw ? ', viaRaw: true' : ''} },`;
for (const r of results) {
  lines.push(`  ${r.id}: {`);
  lines.push(`    label: ${q(r.label)},`);
  lines.push(`    category: ${q(r.category)},`);
  lines.push(`    upstreamDir: ${q(r.upstreamDir)},`);
  if (r.commit !== COMMIT) lines.push(`    commit: ${q(r.commit)},`);
  lines.push(`    entry: ${q(r.entry)},`);
  if (r.entryIsScene) lines.push('    entryIsScene: true,');
  lines.push(`    scene: ${q(r.scene)},`);
  lines.push(`    assetRoot: ${q(r.assetRoot)},`);
  lines.push(`    totalBytes: ${r.totalBytes},   // ${(r.totalBytes / 1048576).toFixed(1)} MB`);
  lines.push('    files: [', ...r.files.map(fileLine), '    ],');
  if (r.sceneFiles.length) lines.push('    sceneFiles: [', ...r.sceneFiles.map(fileLine), '    ],');
  if (r.sceneSettings) lines.push(`    sceneSettings: ${q(r.sceneSettings)},`);
  lines.push('  },');
}
lines.push('};', '');

fs.writeFileSync(OUT, lines.join('\n'));
console.log(`wrote ${path.relative(process.cwd(), OUT)}: ${results.length} packs, ${(fs.statSync(OUT).size / 1024).toFixed(0)} KB`);
