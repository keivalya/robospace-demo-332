# Toolbar pickers: Robot and Environment

**Last verified: 2026-12-07.** `npm run test:picker` was run that day (24 checks). So was a
headless Chrome 158 session driven over the DevTools protocol against
`python3 -m http.server`, which covered:
- both panels opened at 1440 and 600 px wide, with screenshots;
- choosing a robot by clicking its tile (Dynamixel 2R);
- putting it in the kitchen by clicking the card;
- removing the room with "Robot only".

Not checked: Safari, Firefox, Windows (classic scrollbars), touch devices, and the
embedded project editor.

## What the user sees

The simulator toolbar has two picture pickers where it used to have two native `<select>`s:

- **Robot**: a 6-column grid of transparent renders, three rows visible, scrolling with
  row snapping. It has:
  - search, which matches the name, model, maker, category and folder;
  - filter chips: Arms, Humanoids, Quadrupeds, Hands & grippers, Mobile, More, plus
    Yours once an upload exists.

  Each tile shows the model on line 1 and the maker on line 2. Where Menagerie names no
  maker, line 2 shows the DoF instead. The tooltip gives the full name, the DoF, and the
  first-download size. The last tile is always **Upload robot** (.xml, .urdf, .zip),
  which replaced the toolbar's Upload Robot button.
- **Environment**: four wide cards, "Robot only" (showing the current robot) and one per
  room with its description. The trigger shows a spinner while a room is being applied
  and is disabled, with the reason as its tooltip, when no room can be applied.

Interaction:
- **Hover:** a faint fill and border, plus a 2 px lift of the image.
  `prefers-reduced-motion` drops the lift.
- **Selected tile:** a 1.5 px ring in `#3b82f6`.
- **Unavailable robots** are dimmed, cannot be chosen, and say why in the tooltip:
  `ms_human_700`, and `shadow_dexee` (it needs the PID plugin).
- **Narrow windows:** columns drop to what fits. At 640 px and below the panel spans the
  window.

## How it works: the selects are still the source of truth

`examples/utils/tilePicker.js` is a view over a native `<select>`, which stays in the DOM,
visually hidden (`.picker-native`).

- **No integration point changed.** These all still read and write the select, unaware of
  the picker:
  - `ParentBridge` (snapshot restore, `_ensureSceneOption`);
  - `environmentUI.refresh()`;
  - `FileUploadManager`;
  - the change handler in `main.js`.
- **Choosing a tile** sets `select.value` and dispatches one bubbling `change`, which is
  what a native choice did.
- **The picker follows the select in two ways**, because `select.value = …` fires no event
  and no mutation:
  - a `MutationObserver` covers added or removed options, text changes, and
    `disabled`/`title`;
  - an instance-level wrapper on the select's `value` and `selectedIndex` setters calls
    the native setter, then re-syncs.

  **Do not replace the selects with the pickers' own state**: every caller above would
  need changing, and they would drift.
- **Every keydown inside a picker stops propagating.** The page's single-key shortcuts
  (Space pauses, `e` reloads the scene, `r` resets) only skip `<input>`/`<textarea>`. A
  focused tile is neither, so without this, typing `e` on a tile reloads the scene.
  `test:picker` asserts it, with a control showing that a key outside still reaches the
  page.
- **Text is always set as text.** Option labels can come from an uploaded file's
  `<mujoco model>`. The only `innerHTML` writes are static SVG constants.

`examples/utils/pickerItems.js` builds the Robot options (UR5e first, then by chip group)
and turns each option into a tile description. It takes the catalog as an argument instead
of importing it: a static import would bypass `main.js`'s `?v=` cache-buster (see
"Module caching" in the top-level working notes).

Keyboard:
- On the trigger, Enter or Space toggles the panel; ↓ opens it, with focus in search.
- In the grid:
  - ← and → move by one tile, ↑ and ↓ by a row;
  - PageUp and PageDown move by three rows; Home and End go to the ends;
  - Enter or Space chooses.
- Esc first clears the search, then closes the panel.
- Typing anywhere in the panel goes to search.
- Tiles are `role="option"` in a `role="listbox"` with a roving tabindex.

## Thumbnails and the catalog

```bash
npm run thumbnails                    # render 70 robots + 3 rooms, write the catalog
npm run thumbnails -- --catalog-only  # rewrite examples/utils/robotCatalog.js only
```

`tools/thumbnails/build.mjs` writes `examples/utils/robotCatalog.js` (generated, do not hand
edit) and calls `tools/thumbnails/render.py`. The renderer needs:
- native `mujoco==3.14.0`, the app's version, plus Pillow. The physics venv works:
  `tools/physics/.venv/bin/pip install -r tools/thumbnails/requirements.txt`;
- the local Menagerie checkout (`ROBOSPACE_MENAGERIE_DIR`, default
  `../mujoco_menagerie`).

The output is 70 + 3 WebP files with alpha, 460 KB in total, loaded lazily.

**Review `.cache/thumbnails/contact-sheet.png` before committing a re-render.** It shows
every tile on the panel's own colour.

How the renders are made, each choice earned by a failure:
- **The pack's robot file alone, never its Menagerie scene.** Scenes carry demo objects:
  the Robotiq gripper's cube, Trossen's table. The robot is included from a wrapper in a
  scratch directory of symlinks, so nothing is written into the Menagerie checkout.
- **Floor planes and the model's own lights are deleted**, through MjSpec, and every robot
  gets the same studio lights.
- **The background is a segmentation pass, not a colour key.** MuJoCo reports exactly
  which pixels are the robot. Rendering is 3× supersampled and downsampled in
  premultiplied alpha.
- **Framing is measured.** A low-resolution segmentation render finds where the robot
  landed, and the camera is re-aimed until every robot fills the same share of its tile.
  A bounding-sphere estimate made long arms tiny.
- **Dark robots are lifted for the picture only**: a floor on material luminance, then an
  adaptive gamma on the robot's mean luminance. Without the lift, H1, the Shadow hand and
  Trossen were nearly invisible on the dark panel. The simulator is unaffected.

The tables at the top of `build.mjs`:
- `GROUPS`: chip groups over Menagerie categories.
- `NAMES`: display names for the 7 models missing from Menagerie's README table.
- `LABELS`: the tile's model and maker lines, short enough for a 96 px tile.
- `UNAVAILABLE`: robots that cannot load in the browser, with the reason.
- `VIEW_OVERRIDES`: per-robot camera tweaks; empty today.

Thumbnail URLs carry `main.js`'s `?v=`, so **a re-render ships with an `index.html`
`?v=` bump**, like any change under `examples/`.

**Adding a robot:** regenerate the manifests, add a `LABELS` entry, run
`npm run thumbnails`, and read the contact sheet. `test:picker` fails if any toolbar
robot lacks a catalog entry or a thumbnail file, or if the catalog lists a robot the
toolbar does not offer.

## Known quirks

- **trossen_wxai and aloha** render as two small arms far apart, which is the model.
- **iit_softfoot** is an `entryIsScene` pack, and its yellow cylinder is part of the
  picture.
- **Humanoids are tall and thin** in a landscape tile.
- **"Rainbow Robotics" truncates** on line 2. The tooltip has it in full.
- The robot grid's chip row fits on one line at 6 columns with Inter. With a wider
  fallback font it wraps to a second line rather than widening the panel
  (`contain: inline-size`).
- **Uploads have no render**; they get a line-art glyph.
