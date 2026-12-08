// Builds the pictures and the catalog behind the toolbar's Robot and Environment pickers.
//
//   npm run thumbnails                    render all 70 robots and 3 rooms, write the catalog
//   npm run thumbnails -- --catalog-only  rewrite examples/utils/robotCatalog.js only
//
// Needs native MuJoCo with Pillow (tools/thumbnails/requirements.txt; the physics venv
// works: tools/physics/.venv/bin/pip install -r tools/thumbnails/requirements.txt) and
// the local mujoco_menagerie checkout (ROBOSPACE_MENAGERIE_DIR, default ../mujoco_menagerie).
// ROBOSPACE_THUMBS_PYTHON picks another interpreter.
//
// Writes examples/thumbnails/{robots,rooms}/*.webp and examples/utils/robotCatalog.js.
// Review .cache/thumbnails/contact-sheet.png before committing: every thumbnail on the
// picker's own panel colour. A robot that frames badly gets a VIEW_OVERRIDES entry.

import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

import { MENAGERIE_MODELS } from '../../examples/utils/menagerieManifest.js';
import { packIdForMenageriePath, getRobotManifest } from '../../examples/utils/robotPacks.js';
import { ENVIRONMENTS } from '../../examples/environments/environments.js';

const REPO = fileURLToPath(new URL('../../', import.meta.url));
const MENAGERIE = path.resolve(process.env.ROBOSPACE_MENAGERIE_DIR || path.join(REPO, '../mujoco_menagerie'));
const PYTHON = process.env.ROBOSPACE_THUMBS_PYTHON || path.join(REPO, 'tools/physics/.venv/bin/python');
const WORK = path.join(REPO, '.cache/thumbnails');
const OUT = path.join(REPO, 'examples/thumbnails');
const CATALOG = path.join(REPO, 'examples/utils/robotCatalog.js');

// The picker's filter chips. Menagerie's categories are finer than a toolbar needs.
export const GROUPS = [
  { id: 'arms', label: 'Arms', categories: ['Arm', 'Dual Arm'] },
  { id: 'humanoids', label: 'Humanoids', categories: ['Humanoid', 'Biped'] },
  { id: 'quadrupeds', label: 'Quadrupeds', categories: ['Quadruped'] },
  { id: 'hands', label: 'Hands & grippers', categories: ['Gripper'] },
  { id: 'mobile', label: 'Mobile', categories: ['Mobile Base', 'Mobile Manipulator'] },
  { id: 'more', label: 'More', categories: ['Drone', 'Biomechanical', 'Misc'] },
];

// Display names where Menagerie's README table has no row for the model, or its name
// does not fit a 96 px tile. Sources: each model's own README title.
const NAMES = {
  'franka_fr3_v2/scene.xml': 'Franka FR3 v2',
  'dynamixel_2r/scene.xml': 'Dynamixel 2R',
  'robotstudio_so101/scene.xml': 'SO-101',
  'trossen_wxai/scene.xml': 'Trossen WXAI',
  'robotiq_2f85_v4/scene.xml': 'Robotiq 2F-85 v4',
  'tetheria_aero_hand_open/scene_right.xml': 'Aero Hand Open',
  'rainbow_robotics_rby1/scene_rby1a_1.2.xml': 'Rainbow RB-Y1',
};

// What a 96 px tile can hold: the model on line 1, its maker on line 2. README names are
// "Maker Model" strings of up to 40 characters. A null maker shows the category instead;
// it is left null wherever the maker is not certain.
const LABELS = {
  'franka_fr3_v2/scene.xml': ['FR3 v2', 'Franka Robotics'],
  'arx_l5/scene.xml': ['L5', 'ARX'],
  'dynamixel_2r/scene.xml': ['2R arm', 'Dynamixel'],
  'flexiv_rizon4/scene.xml': ['Rizon 4', 'Flexiv'],
  'flexiv_rizon4s/scene.xml': ['Rizon 4s', 'Flexiv'],
  'franka_fr3/scene.xml': ['FR3', 'Franka Robotics'],
  'kinova_gen3/scene.xml': ['Gen3', 'Kinova'],
  'kuka_iiwa_14/scene.xml': ['LBR iiwa 14', 'KUKA'],
  'ufactory_lite6/scene.xml': ['Lite 6', 'UFactory'],
  'low_cost_robot_arm/scene.xml': ['Low-Cost Arm', null],
  'franka_emika_panda/scene.xml': ['Panda', 'Franka Emika'],
  'agilex_piper/scene.xml': ['PiPER', 'AgileX'],
  'rethink_robotics_sawyer/scene.xml': ['Sawyer', 'Rethink Robotics'],
  'seeed_rebot_devarm/scene.xml': ['reBot DevArm', 'Seeed Studio'],
  'robotstudio_so101/scene.xml': ['SO-101', 'The Robot Studio'],
  'trs_so_arm100/scene.xml': ['SO-ARM100', 'The Robot Studio'],
  'universal_robots_ur10e/scene.xml': ['UR10e', 'Universal Robots'],
  'universal_robots_ur5e/scene.xml': ['UR5e', 'Universal Robots'],
  'trossen_vx300s/scene.xml': ['ViperX 300', 'Trossen Robotics'],
  'trossen_wx250s/scene.xml': ['WidowX 250', 'Trossen Robotics'],
  'trossen_wxai/scene.xml': ['WXAI', 'Trossen Robotics'],
  'ufactory_xarm7/scene.xml': ['xArm7', 'UFactory'],
  'i2rt_yam/scene.xml': ['YAM', 'I2RT'],
  'unitree_z1/scene.xml': ['Z1', 'Unitree'],
  'ms_human_700/scene.xml': ['MS-Human', null],
  'flybody/scene.xml': ['Fruit fly', 'flybody'],
  'iit_softfoot/scene.xml': ['SoftFoot', 'IIT'],
  'agility_cassie/scene.xml': ['Cassie', 'Agility Robotics'],
  'bitcraze_crazyflie_2/scene.xml': ['Crazyflie 2', 'Bitcraze'],
  'skydio_x2/scene.xml': ['X2', 'Skydio'],
  'aloha/scene.xml': ['ALOHA', null],
  'robotiq_2f85/scene.xml': ['2F-85', 'Robotiq'],
  'franka_emika_panda/hand.xml': ['Panda Gripper', 'Franka Emika'],
  'robotiq_2f85_v4/scene.xml': ['2F-85 v4', 'Robotiq'],
  'wonik_allegro/scene_left.xml': ['Allegro Hand', 'Wonik Robotics'],
  'shadow_hand/scene_left.xml': ['Shadow Hand', 'Shadow Robot'],
  'leap_hand/scene_left.xml': ['LEAP Hand', null],
  'sharpa_wave/scene_left.xml': ['Wave', 'Sharpa'],
  'tetheria_aero_hand_open/scene_right.xml': ['Aero Hand', 'Tetheria'],
  'shadow_dexee/scene.xml': ['DEX-EE', 'Shadow Robot'],
  'umi_gripper/scene.xml': ['UMI Gripper', null],
  'ufactory_xarm7/hand.xml': ['xArm Gripper', 'UFactory'],
  'pndbotics_adam_lite/scene.xml': ['Adam Lite', 'PNDbotics'],
  'apptronik_apollo/scene.xml': ['Apollo', 'Apptronik'],
  'berkeley_humanoid/scene.xml': ['Humanoid', 'Berkeley'],
  'unitree_g1/scene.xml': ['G1', 'Unitree'],
  'unitree_h1/scene.xml': ['H1', 'Unitree'],
  'fourier_n1/scene.xml': ['N1', 'Fourier'],
  'robotis_op3/scene.xml': ['OP3', 'ROBOTIS'],
  'booster_t1/scene.xml': ['T1', 'Booster Robotics'],
  'pal_talos/scene_position.xml': ['TALOS', 'PAL Robotics'],
  'toddlerbot_2xc/scene.xml': ['2XC', 'ToddlerBot'],
  'toddlerbot_2xm/scene.xml': ['2XM', 'ToddlerBot'],
  'realsense_d435i/d435i.xml': ['D435i', 'Intel RealSense'],
  'robot_soccer_kit/scene.xml': ['Soccer Kit', null],
  'rainbow_robotics_rby1/scene_rby1a_1.2.xml': ['RB-Y1', 'Rainbow Robotics'],
  'google_robot/scene.xml': ['Google Robot', null],
  'hello_robot_stretch/scene.xml': ['Stretch 2', 'Hello Robot'],
  'hello_robot_stretch_3/scene.xml': ['Stretch 3', 'Hello Robot'],
  'pal_tiago/scene_position.xml': ['TIAGo', 'PAL Robotics'],
  'pal_tiago_dual/scene_position.xml': ['TIAGo++', 'PAL Robotics'],
  'stanford_tidybot/scene.xml': ['TidyBot', 'Stanford'],
  'unitree_a1/scene.xml': ['A1', 'Unitree'],
  'anybotics_anymal_b/scene.xml': ['ANYmal B', 'ANYbotics'],
  'anybotics_anymal_c/scene.xml': ['ANYmal C', 'ANYbotics'],
  'google_barkour_v0/scene.xml': ['Barkour v0', 'Google'],
  'google_barkour_vb/scene.xml': ['Barkour vB', 'Google'],
  'unitree_go1/scene.xml': ['Go1', 'Unitree'],
  'unitree_go2/scene.xml': ['Go2', 'Unitree'],
  'boston_dynamics_spot/scene.xml': ['Spot', 'Boston Dynamics'],
};

// Robots the browser build cannot load at all, with or without a room (measured by
// tools/env-sweep.mjs, docs/environments.md). The picker shows them dimmed with this
// reason instead of offering a choice that only fails.
const UNAVAILABLE = {
  'ms_human_700/scene.xml': 'Does not load in the browser: MuJoCo fails on this model with "memory access out of bounds".',
  'shadow_dexee/scene.xml': 'Does not load in the browser: it needs MuJoCo\'s PID plugin, which the browser build does not include.',
};

// Camera adjustments found by reviewing the contact sheet; azimuth/elevation in degrees,
// zoom > 1 fills more of the tile.
const VIEW_OVERRIDES = {};

const args = process.argv.slice(2);
const catalogOnly = args.includes('--catalog-only');

const slug = (id) => id.replace(/\//g, '__').replace(/[^A-Za-z0-9_.-]/g, '_');
const groupOf = (category) => GROUPS.find((g) => g.categories.includes(category))?.id || 'more';

function readmeTable() {
  const md = fs.readFileSync(path.join(MENAGERIE, 'README.md'), 'utf8');
  const rows = new Map();
  for (const line of md.split('\n')) {
    const m = /mujoco_menagerie\/main\/([^'"]+?)'[^|]*\|\s*([^|]+?)\s*\|\s*(\d+)\s*\|/.exec(line);
    if (m) rows.set(m[1], { name: m[2].trim(), dof: Number(m[3]) });
  }
  return rows;
}

function menagerieCommit() {
  try {
    return execFileSync('git', ['-C', MENAGERIE, 'rev-parse', '--short', 'HEAD'], { encoding: 'utf8' }).trim();
  } catch (_) {
    return 'unknown';
  }
}

if (!fs.existsSync(path.join(MENAGERIE, 'README.md'))) {
  console.error(`No mujoco_menagerie checkout at ${MENAGERIE}; set ROBOSPACE_MENAGERIE_DIR.`);
  process.exit(2);
}

const robots = MENAGERIE_MODELS.map((m) => {
  const packId = packIdForMenageriePath(m.xml_path);
  const manifest = packId ? getRobotManifest(packId) : null;
  if (!manifest) throw new Error(`${m.xml_path} has no pack; regenerate robotManifests.js first.`);
  return {
    id: m.id,
    xmlPath: m.xml_path,
    category: m.category_label,
    packId,
    manifest,
    file: `robots/${slug(m.id)}.webp`,
  };
});

if (!catalogOnly) {
  fs.mkdirSync(WORK, { recursive: true });
  const jobs = {
    robots: robots.map((r) => ({
      id: r.id,
      dir: path.join(MENAGERIE, r.manifest.upstreamDir),
      entry: r.manifest.entry,
      compiler: r.manifest.sceneSettings?.compiler || null,
      homeQpos: r.manifest.sceneSettings?.homePose?.qpos || null,
      view: VIEW_OVERRIDES[r.xmlPath] || {},
      file: r.file,
    })),
    rooms: Object.values(ENVIRONMENTS).map((e) => ({
      id: e.id,
      path: path.join(REPO, 'examples/environments', e.file),
      file: `rooms/${e.id}.webp`,
    })),
  };
  fs.writeFileSync(path.join(WORK, 'jobs.json'), JSON.stringify(jobs, null, 2));
  execFileSync(PYTHON, ['-I', path.join(REPO, 'tools/thumbnails/render.py'), path.join(WORK, 'jobs.json'), OUT],
    { stdio: 'inherit' });
}

const results = (() => {
  try { return JSON.parse(fs.readFileSync(path.join(WORK, 'results.json'), 'utf8')); } catch (_) { return []; }
})();
const rendered = new Map(results.filter((r) => r.ok).map((r) => [r.id, r]));
const readme = readmeTable();

const entries = {};
const missing = [];
for (const r of robots) {
  const row = readme.get(r.xmlPath);
  const name = NAMES[r.xmlPath] || row?.name;
  const label = LABELS[r.xmlPath];
  if (!name || !label) missing.push(r.xmlPath);
  const hasThumb = fs.existsSync(path.join(OUT, r.file));
  entries[r.xmlPath] = {
    name: name || r.id.split('/').pop(),
    model: label ? label[0] : (name || r.id.split('/').pop()),
    maker: label ? label[1] : null,
    dof: row?.dof ?? rendered.get(r.id)?.dof ?? null,
    category: r.category,
    group: groupOf(r.category),
    packId: r.packId,
    downloadBytes: r.manifest.totalBytes || r.manifest.files.reduce((a, f) => a + (f.size || 0), 0),
    thumb: hasThumb ? r.file : null,
    ...(UNAVAILABLE[r.xmlPath] ? { unavailable: UNAVAILABLE[r.xmlPath] } : {}),
  };
}
const rooms = {};
for (const e of Object.values(ENVIRONMENTS)) {
  const file = `rooms/${e.id}.webp`;
  rooms[e.id] = fs.existsSync(path.join(OUT, file)) ? file : null;
}

const source = `// examples/utils/robotCatalog.js
// GENERATED by tools/thumbnails/build.mjs — do not hand-edit; rerun it instead.
//
// What the toolbar's Robot and Environment pickers show for each choice: a display
// name (Menagerie's README model table, or build.mjs NAMES), the tile's model and maker
// lines (build.mjs LABELS), why it cannot load if it cannot, the DoF count, the filter
// chip, the pack behind it and its first-download size, and a thumbnail rendered by
// tools/thumbnails/render.py (paths relative to examples/thumbnails/).
// Keyed by the Robot picker's option value, the Menagerie xml_path.
//
// Rendered from mujoco_menagerie@${menagerieCommit()}.

export const ROBOT_GROUPS = ${JSON.stringify(GROUPS.map(({ id, label }) => ({ id, label })), null, 2)};

export const ROBOT_CATALOG = ${JSON.stringify(entries, null, 2)};

export const ROOM_THUMBNAILS = ${JSON.stringify(rooms, null, 2)};
`;
fs.writeFileSync(CATALOG, source);

const failed = results.filter((r) => !r.ok);
console.log(`\ncatalog: ${Object.keys(entries).length} robots, ${Object.values(entries).filter((e) => e.thumb).length} with thumbnails, `
  + `${Object.values(rooms).filter(Boolean).length} rooms -> ${path.relative(REPO, CATALOG)}`);
if (missing.length) console.log(`no display name or tile label (add to NAMES/LABELS): ${missing.join(', ')}`);
if (failed.length) console.log(`render failures: ${failed.map((r) => `${r.id} (${r.error})`).join('; ')}`);
console.log(`review: ${path.relative(REPO, path.join(WORK, 'contact-sheet.png'))}`);
process.exit(failed.length ? 1 : 0);
