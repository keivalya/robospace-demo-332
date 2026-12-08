// The toolbar's picture pickers (examples/utils/tilePicker.js) and what they show
// (examples/utils/pickerItems.js, examples/utils/robotCatalog.js).
//
//   npm run test:picker
//
// The <select>s stay the source of truth, so what matters is that the picker and the
// select never disagree: a tile click must reach the select exactly as a native
// choice would (value set, one bubbling `change`), and a programmatic
// `select.value = …` (the bridge restore, environmentUI.refresh) must reach the
// picker, though it fires no event at all. Every "must not" below has a "must" beside
// it, so a picker that does nothing cannot pass.
//
// linkedom has no layout, no focus and no value setter on <select>; the picker guards
// all three, so this exercises its fallbacks too. Rendering needs a browser.

import assert from 'node:assert/strict';
import { existsSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import { parseHTML } from 'linkedom';
import { TilePicker } from '../examples/utils/tilePicker.js';
import { makePickerItems, DEFAULT_ROBOT_SCENE } from '../examples/utils/pickerItems.js';
import { ROBOT_CATALOG, ROBOT_GROUPS, ROOM_THUMBNAILS } from '../examples/utils/robotCatalog.js';
import { MENAGERIE_MODELS } from '../examples/utils/menagerieManifest.js';
import { listEnvironments } from '../examples/environments/environments.js';

let failures = 0;
let passes = 0;
async function test(name, fn) {
  try { await fn(); passes++; console.log(`  ok    ${name}`); }
  catch (e) { failures++; console.log(`  FAIL  ${name}\n        ${e.message}`); }
}

const tick = () => new Promise((r) => setTimeout(r, 0));
const THUMBS = new URL('../examples/thumbnails/', import.meta.url);

function key(window, target, k) {
  const ev = new window.Event('keydown', { bubbles: true, cancelable: true });
  Object.defineProperty(ev, 'key', { value: k });
  target.dispatchEvent(ev);
  return ev;
}
function click(window, target) {
  target.dispatchEvent(new window.Event('click', { bubbles: true }));
}

const PAGE = `<!doctype html><html><body>
  <div id="bar">
    <label class="toolbar-label" for="scene-selector">Robot</label>
    <select id="scene-selector"></select>
    <label class="toolbar-label" for="environment-selector">Environment</label>
    <select id="environment-selector"></select>
  </div>
  <div id="outside"></div>
</body></html>`;

/** Both pickers wired as main.js wires them. */
function setup({ current = DEFAULT_ROBOT_SCENE } = {}) {
  const { window, document } = parseHTML(PAGE);
  const items = makePickerItems({
    catalog: ROBOT_CATALOG, groups: ROBOT_GROUPS, rooms: ROOM_THUMBNAILS, thumbUrl: (rel) => (rel ? `thumbs/${rel}` : null),
  });
  const robotSelect = document.getElementById('scene-selector');
  items.buildRobotOptions(robotSelect, MENAGERIE_MODELS, current);

  // environmentUI.mount() builds these options; the descriptions go in the title.
  const envSelect = document.getElementById('environment-selector');
  const none = document.createElement('option');
  none.value = '';
  none.textContent = 'None (robot only)';
  envSelect.appendChild(none);
  for (const env of listEnvironments()) {
    const o = document.createElement('option');
    o.value = env.id;
    o.textContent = env.label;
    o.title = env.description;
    envSelect.appendChild(o);
  }

  let busy = false;
  let uploads = 0;
  const robotOption = () => [...robotSelect.querySelectorAll('option')].find((o) => o.value === robotSelect.value);
  const env = new TilePicker(envSelect, {
    name: 'Environment', layout: 'cards', isBusy: () => busy,
    describe: (option) => items.describeRoom(option, robotOption()),
  });
  const robot = new TilePicker(robotSelect, {
    name: 'Robot', layout: 'grid', columns: 6, visibleRows: 3,
    search: { placeholder: 'Search robots', empty: (q) => `No robot matches "${q}".` },
    groups: [...ROBOT_GROUPS, { id: 'yours', label: 'Yours' }],
    extraTiles: [{ key: 'upload', label: 'Upload robot', glyph: 'upload', onChoose: () => { uploads++; } }],
    describe: items.describeRobot,
    onSync: () => env.refresh(),
  });
  const changes = [];
  robotSelect.addEventListener('change', () => changes.push(robotSelect.value));
  const envChanges = [];
  envSelect.addEventListener('change', () => envChanges.push(envSelect.value));
  return {
    window, document, items, robotSelect, envSelect, robot, env, changes, envChanges,
    setBusy: (b) => { busy = b; }, uploads: () => uploads,
  };
}

const optionTiles = (p) => p.items.filter((it) => !it.extra);
const visibleOptions = (p) => p.visibleItems().filter((it) => !it.extra);
const tileFor = (p, value) => p.items.find((it) => it.value === value);

// ── the catalog behind the pictures ──────────────────────────────────────────

console.log('\ncatalog');

await test('every Menagerie robot has a catalog entry, a name and a thumbnail on disk', () => {
  assert.ok(MENAGERIE_MODELS.length >= 70, `only ${MENAGERIE_MODELS.length} Menagerie models`);
  const groupIds = new Set(ROBOT_GROUPS.map((g) => g.id));
  for (const m of MENAGERIE_MODELS) {
    const entry = ROBOT_CATALOG[m.xml_path];
    assert.ok(entry, `${m.xml_path} has no catalog entry: run npm run thumbnails`);
    assert.ok(entry.name && entry.model, `${m.xml_path} has no display name`);
    assert.ok(groupIds.has(entry.group), `${m.xml_path} is in unknown group "${entry.group}"`);
    assert.ok(existsSync(fileURLToPath(new URL(entry.thumb, THUMBS))), `missing thumbnail ${entry.thumb}`);
  }
});

await test('the catalog carries no robot the toolbar does not offer', () => {
  const offered = new Set(MENAGERIE_MODELS.map((m) => m.xml_path));
  const stale = Object.keys(ROBOT_CATALOG).filter((k) => !offered.has(k));
  assert.deepEqual(stale, []);
});

await test('every room has a thumbnail on disk', () => {
  const rooms = listEnvironments();
  assert.ok(rooms.length >= 3);
  for (const env of rooms) {
    assert.ok(ROOM_THUMBNAILS[env.id], `${env.id} has no thumbnail`);
    assert.ok(existsSync(fileURLToPath(new URL(ROOM_THUMBNAILS[env.id], THUMBS))), `missing ${ROOM_THUMBNAILS[env.id]}`);
  }
});

await test('the robots that cannot load here say why', () => {
  const unavailable = Object.entries(ROBOT_CATALOG).filter(([, e]) => e.unavailable);
  assert.ok(unavailable.length >= 1, 'expected the known non-loading robots to be marked');
  for (const [k, e] of unavailable) assert.ok(e.unavailable.length > 20, `${k}: no reason given`);
});

// ── the robot grid ───────────────────────────────────────────────────────────

console.log('\nrobot grid');

await test('one tile per robot option, the upload tile last, the default robot first and selected', () => {
  const { robot, robotSelect } = setup();
  const options = robotSelect.querySelectorAll('option').length;
  assert.equal(options, MENAGERIE_MODELS.length);
  robot.open();
  assert.equal(optionTiles(robot).length, options);
  assert.equal(robot.items.length, options + 1);
  assert.equal(robot.items.at(-1).extra?.key, 'upload');
  assert.equal(robot.items[0].value, DEFAULT_ROBOT_SCENE);
  assert.equal(robot.items[0].tile.getAttribute('aria-selected'), 'true');
  assert.equal(robot.items.filter((it) => it.tile.getAttribute('aria-selected') === 'true').length, 1);
});

await test('the trigger shows the robot, and the labels point at the triggers', () => {
  const { robot, env, document } = setup();
  assert.equal(robot.label.textContent, ROBOT_CATALOG[DEFAULT_ROBOT_SCENE].model);
  assert.match(robot.trigger.querySelector('img')?.getAttribute('src') || '', /universal_robots_ur5e/);
  assert.equal(document.querySelector('label[for="scene-selector-picker"]')?.textContent, 'Robot');
  assert.equal(robot.trigger.id, 'scene-selector-picker');
  assert.equal(env.trigger.id, 'environment-selector-picker');
});

await test('clicking a tile sets the value and fires change exactly once', async () => {
  const { robot, robotSelect, changes, window } = setup();
  const target = 'franka_emika_panda/scene.xml';
  assert.notEqual(robotSelect.value, target);
  robot.open();
  click(window, tileFor(robot, target).tile.querySelector('.tp-name'));   // a click on the tile's text
  assert.equal(robotSelect.value, target);
  assert.deepEqual(changes, [target]);
  assert.equal(robot.isOpen, false);
  await tick();
  assert.equal(robot.label.textContent, ROBOT_CATALOG[target].model);
});

await test('clicking the robot already chosen fires no change', () => {
  const { robot, robotSelect, changes, window } = setup();
  robot.open();
  click(window, tileFor(robot, robotSelect.value).tile);
  assert.deepEqual(changes, []);
  assert.equal(robot.isOpen, false);
});

await test('a robot that cannot load is dimmed, explains itself, and cannot be chosen', () => {
  const { robot, robotSelect, changes, window } = setup();
  const [value, entry] = Object.entries(ROBOT_CATALOG).find(([, e]) => e.unavailable);
  robot.open();
  const it = tileFor(robot, value);
  assert.equal(it.tile.getAttribute('aria-disabled'), 'true');
  assert.ok(it.tile.getAttribute('title').includes(entry.unavailable));
  click(window, it.tile);
  assert.deepEqual(changes, []);
  assert.notEqual(robotSelect.value, value);
});

await test('a programmatic select.value reaches the trigger, without a change event', async () => {
  const { robot, robotSelect, changes } = setup();
  const target = 'unitree_go2/scene.xml';
  const before = robot.label.textContent;
  assert.notEqual(before, ROBOT_CATALOG[target].model, 'control: the label must differ first');
  robotSelect.value = target;
  assert.equal(robotSelect.value, target);
  await tick();
  assert.equal(robot.label.textContent, ROBOT_CATALOG[target].model);
  robot.open();
  assert.equal(tileFor(robot, target).tile.getAttribute('aria-selected'), 'true');
  assert.deepEqual(changes, []);
});

await test('an option added later, as an upload or a restore adds it, appears under Yours', async () => {
  const { robot, robotSelect, document, window } = setup();
  robot.open();
  const chipIds = () => [...robot.chips.querySelectorAll('.tp-chip')].map((c) => c.dataset.group);
  assert.ok(!chipIds().includes('yours'), 'control: no Yours chip before an upload');
  // What ParentBridge._ensureSceneOption does.
  const group = document.createElement('optgroup');
  group.label = 'Uploaded / Custom';
  const option = document.createElement('option');
  option.value = 'custom_scenes/my_arm/scene.xml';
  option.textContent = 'Custom: my_arm';
  group.appendChild(option);
  robotSelect.appendChild(group);
  robotSelect.value = option.value;
  await tick();
  const it = tileFor(robot, option.value);
  assert.ok(it, 'the upload has a tile');
  assert.equal(it.tile.querySelector('.tp-name').textContent, 'my_arm');
  assert.equal(it.tile.getAttribute('aria-selected'), 'true');
  assert.ok(chipIds().includes('yours'));
  click(window, robot.chips.querySelector('.tp-chip[data-group="yours"]'));
  assert.deepEqual(visibleOptions(robot).map((x) => x.value), [option.value]);
  assert.ok(robot.visibleItems().some((x) => x.extra), 'the upload tile stays');
  assert.equal(robot.label.textContent, 'my_arm');
});

await test('a bare path from an old snapshot gets a readable name', () => {
  const { items, document } = setup();
  const option = document.createElement('option');
  option.value = 'custom_scenes/rover/scene.xml';
  option.textContent = 'custom_scenes/rover/scene.xml';
  const d = items.describeRobot(option);
  assert.equal(d.label, 'rover');
  assert.equal(d.group, 'yours');
  assert.equal(d.thumb, null);
});

await test('chips filter to each group, and All shows every robot', () => {
  const { robot, window } = setup();
  robot.open();
  const expected = {};
  for (const e of Object.values(ROBOT_CATALOG)) expected[e.group] = (expected[e.group] || 0) + 1;
  for (const g of ROBOT_GROUPS) {
    click(window, robot.chips.querySelector(`.tp-chip[data-group="${g.id}"]`));
    assert.equal(visibleOptions(robot).length, expected[g.id], g.id);
    assert.ok(visibleOptions(robot).every((it) => it.desc.group === g.id), `${g.id}: a stray tile`);
    const count = robot.chips.querySelector(`.tp-chip[data-group="${g.id}"] .tp-chip-count`).textContent;
    assert.equal(Number(count), expected[g.id]);
  }
  click(window, robot.chips.querySelector('.tp-chip[data-group="all"]'));
  assert.equal(visibleOptions(robot).length, MENAGERIE_MODELS.length);
});

await test('search matches maker and name across groups; no match keeps the upload tile', () => {
  const { robot, window } = setup();
  robot.open();
  click(window, robot.chips.querySelector('.tp-chip[data-group="arms"]'));
  const search = (q) => {
    robot.searchInput.value = q;
    robot.searchInput.dispatchEvent(new window.Event('input', { bubbles: true }));
  };
  search('unitree');
  const hits = visibleOptions(robot);
  assert.ok(hits.length >= 4, `only ${hits.length} Unitree robots`);
  assert.ok(hits.every((it) => /unitree/i.test(it.desc.search)));
  assert.ok(new Set(hits.map((it) => it.desc.group)).size > 1, 'search ignores the chip');
  assert.ok(robot.chips.classList.contains('is-muted'));
  assert.equal(robot.empty.hidden, true);
  search('spot');
  assert.ok(visibleOptions(robot).some((it) => it.value === 'boston_dynamics_spot/scene.xml'));
  search('zzqx');
  assert.equal(visibleOptions(robot).length, 0);
  assert.ok(robot.visibleItems().some((it) => it.extra));
  assert.equal(robot.empty.hidden, false);
  assert.match(robot.empty.textContent, /zzqx/);
  key(window, robot.searchInput, 'Escape');
  assert.equal(robot.searchInput.value, '');
  assert.equal(robot.isOpen, true, 'the first Escape only clears the search');
  const arms = Object.values(ROBOT_CATALOG).filter((e) => e.group === 'arms').length;
  assert.equal(visibleOptions(robot).length, arms, 'cleared: back to the chosen chip');
});

await test('Enter in the search box chooses the first match', () => {
  const { robot, robotSelect, changes, window } = setup();
  robot.open();
  robot.searchInput.value = 'spot';
  robot.searchInput.dispatchEvent(new window.Event('input', { bubbles: true }));
  key(window, robot.searchInput, 'Enter');
  assert.equal(robotSelect.value, 'boston_dynamics_spot/scene.xml');
  assert.equal(changes.length, 1);
});

await test('keyboard: ↓ moves a row of 6, → moves one, Enter chooses, Esc closes', () => {
  const { robot, robotSelect, changes, window } = setup();
  robot.open();
  assert.equal(robot.cols, 6);
  const list = robot.visibleItems();
  assert.equal(robot.activeItem, list[0]);
  key(window, robot.activeItem.tile, 'ArrowDown');
  assert.equal(robot.activeItem, list[6]);
  key(window, robot.activeItem.tile, 'ArrowRight');
  assert.equal(robot.activeItem, list[7]);
  assert.equal(list[7].tile.getAttribute('tabindex'), '0');
  assert.equal(robot.items.filter((it) => it.tile.getAttribute('tabindex') === '0').length, 1, 'roving tabindex');
  key(window, robot.activeItem.tile, 'PageDown');
  assert.equal(robot.activeItem, list[7 + 18]);
  key(window, robot.activeItem.tile, 'End');
  assert.equal(robot.activeItem, list.at(-1));
  key(window, robot.activeItem.tile, 'Home');
  key(window, robot.activeItem.tile, 'ArrowRight');
  const chosen = robot.activeItem.value;
  key(window, robot.activeItem.tile, 'Enter');
  assert.equal(robotSelect.value, chosen);
  assert.deepEqual(changes, [chosen]);
  assert.equal(robot.isOpen, false);
  robot.open();
  key(window, robot.activeItem.tile, 'Escape');
  assert.equal(robot.isOpen, false);
  assert.equal(changes.length, 1);
});

await test("keys pressed in the picker never reach the page's shortcuts", () => {
  const { robot, document, window } = setup();
  const seen = [];
  window.addEventListener('keydown', (e) => seen.push(e.key));
  key(window, document.getElementById('outside'), 'e');
  assert.deepEqual(seen, ['e'], 'control: a key outside reaches the page');
  robot.open();
  key(window, robot.activeItem.tile, 'e');    // would reload the scene
  key(window, robot.activeItem.tile, ' ');    // would pause
  key(window, robot.trigger, 'r');            // would reset
  assert.deepEqual(seen, ['e']);
});

await test('the upload tile opens the upload dialog and changes nothing', () => {
  const { robot, robotSelect, changes, uploads, window } = setup();
  const before = robotSelect.value;
  robot.open();
  click(window, robot.items.at(-1).tile);
  assert.equal(uploads(), 1);
  assert.equal(robot.isOpen, false);
  assert.equal(robotSelect.value, before);
  assert.deepEqual(changes, []);
});

await test('only one picker is open at a time; a click outside closes it', () => {
  const { robot, env, document } = setup();
  robot.open();
  assert.equal(robot.isOpen, true);
  env.open();
  assert.equal(env.isOpen, true);
  assert.equal(robot.isOpen, false);
  document.getElementById('outside').dispatchEvent(new (document.defaultView.Event)('pointerdown', { bubbles: true }));
  assert.equal(env.isOpen, false);
});

// ── the environment cards ────────────────────────────────────────────────────

console.log('\nenvironment cards');

await test('one card for Robot only, then one per room with its picture and description', () => {
  const { env } = setup();
  env.open();
  const rooms = listEnvironments();
  assert.equal(env.items.length, 1 + rooms.length);
  assert.equal(env.items[0].value, '');
  assert.equal(env.items[0].desc.label, 'Robot only');
  for (const room of rooms) {
    const it = tileFor(env, room.id);
    assert.equal(it.desc.sublabel, room.description);
    assert.match(it.tile.querySelector('img')?.getAttribute('src') || '', new RegExp(`rooms/${room.id}`));
  }
});

await test('Robot only shows whichever robot is chosen', async () => {
  const { env, robotSelect } = setup();
  env.open();
  const src = () => env.items[0].tile.querySelector('img')?.getAttribute('src') || '';
  assert.match(src(), /universal_robots_ur5e/);
  robotSelect.value = 'unitree_go2/scene.xml';
  await tick();
  assert.match(src(), /unitree_go2/);
  assert.match(env.thumb.querySelector('img')?.getAttribute('src') || '', /unitree_go2/, 'and on the trigger');
});

await test('choosing a room fires one change on the environment select', () => {
  const { env, envSelect, envChanges, window } = setup();
  env.open();
  click(window, tileFor(env, 'kitchen').tile);
  assert.equal(envSelect.value, 'kitchen');
  assert.deepEqual(envChanges, ['kitchen']);
});

await test('a disabled environment select disables the trigger and gives the reason', async () => {
  const { env, envSelect, window } = setup();
  click(window, env.trigger);
  assert.equal(env.isOpen, true, 'control: an enabled trigger opens');
  click(window, env.trigger);
  assert.equal(env.isOpen, false);
  envSelect.disabled = true;
  envSelect.title = 'No scene is loaded yet.';
  await tick();
  assert.equal(env.trigger.getAttribute('aria-disabled'), 'true');
  assert.equal(env.trigger.getAttribute('title'), 'No scene is loaded yet.');
  click(window, env.trigger);
  assert.equal(env.isOpen, false);
  envSelect.disabled = false;
  await tick();
  assert.equal(env.trigger.getAttribute('aria-disabled'), null);
});

await test('a room being applied shows on the trigger', async () => {
  const { env, envSelect, setBusy } = setup();
  assert.equal(env.root.classList.contains('is-busy'), false);
  setBusy(true);
  envSelect.value = 'warehouse';     // what environmentUI.refresh() does around apply()
  await tick();
  assert.equal(env.root.classList.contains('is-busy'), true);
  assert.equal(env.trigger.getAttribute('aria-busy'), 'true');
  setBusy(false);
  envSelect.value = 'warehouse';
  await tick();
  assert.equal(env.root.classList.contains('is-busy'), false);
});

console.log(`\n${passes} passed, ${failures} failure(s)`);
process.exit(failures ? 1 : 0);
