# Environments: a room around any robot

**Last verified against the code: 2026-12-07**, on the `environments` branch. All Node
suites passed that day. **Nothing here has been checked in a browser yet**: every Node
suite stubs three.js, so rendering, shadows, the camera and the riser are unverified.

The runtime trace (entry points, step order, ordering constraints, silent failures) is
section F of `robospace-nextjs/docs/ARCHITECTURE.md`. This doc covers the design, the
rules for authoring a room, and how a robot is placed. The physics checks are in
[`physics-accuracy.md`](physics-accuracy.md).

## What it does

After a project has started, the **Environment** picker in the simulator toolbar places
whichever robot is loaded into a living room, a kitchen or a warehouse. "Whichever
robot" covers all of these:

- the 70 robot packs: every Menagerie robot in the Robot picker, plus UR5e, Panda,
  Stretch 3 and SO-101, all commit-pinned;
- any robot the user uploads.

Choosing **None** returns to the robot alone.

```python
print(list_environments())                       # ['living_room', 'kitchen', 'warehouse']
await load_environment('kitchen')                # the robot already loaded
await load_environment('warehouse', robot='stretch_3')
info = environment_info()                        # robot frame, metres, Z up
print(info['surface']['height'], [p['name'] for p in info['props']])
```

`load_environment` must be awaited, because it may fetch a pack. `environment_info()`
returns `None` when no room is loaded.

| Room | Size | Where a fixed robot goes | Where a mobile robot goes | Task props |
|---|---|---|---|---|
| Living room | 6 × 5 m | desk (0.75 m) and coffee table (0.45 m), on the surface | rug, beside the desk, open floor | cup, book, remote |
| Kitchen | 5 × 4.4 m | island and counter (0.90 m), on the surface | aisle by the counter, in front of the island, open floor | mug, bowl, cereal box |
| Warehouse | 10 × 8 m | conveyor (0.80 m) and packing bench (0.85 m), on a pedestal | racking aisle, beside the bench, dock | carton, parcel, tin |

The slots, surfaces, camera angles and props live in `examples/environments/environments.js`.
The geometry is in the three sibling `.xml` files.

## The one design decision: the room moves, the robot does not

The composed scene keeps the robot's own model frame as the world frame. The room is
placed around the robot by a `<frame>` holding the inverse of the chosen spawn pose:

```xml
<mujoco model="RoboSpace kitchen with panda">
  <include file="panda.xml"/>                         <!-- FIRST -->
  <!-- the robot's own scene settings, if any -->
  <default><default class="rs_env"> … MuJoCo's built-in values … </default></default>
  <asset> room materials, prop materials </asset>
  <worldbody>
    <frame name="rs_env" childclass="rs_env" pos="…" quat="…"> the room </frame>
    <geom name="rs_env_pedestal" …/>    <!-- warehouse arms: static, robot frame -->
    <geom name="rs_env_riser" …/>       <!-- visual only, under a lifted base -->
    <body name="mug" childclass="rs_env"> <freejoint/> <inertial …/> … </body>
  </worldbody>
</mujoco>
```

This keeps several things true:

- **`(0, 0, 0)` is the robot base in every room.** A script written in the kitchen runs
  unchanged in the warehouse, and `move_to(pos=[0.5, 0, 0.13])` always means "13 cm
  above the base plane".
- **The robot file is never patched.** It stays byte-for-byte upstream, and the pack cache
  is untouched.
- **Reset and E return the robot to its spawn.** The spawn is the robot's own origin.
- **Snapshots need no robot-pose field.**

The alternative, moving the robot by wrapping its `<include>` in `<body pos>`, **does not
compile**: "Schema violation: unrecognized element 'worldbody'". This was measured natively
and on both WASM builds. `validate.js` used to recommend it and now rejects it as
`include_not_top_level`.

A `<freejoint>` body inside a `<frame>` is still a child of the world, so loose objects in
the room stay free. This was verified natively on MuJoCo 3.6 and on the 3.14 WASM build.

**`<include>` must come first.** `applyHomePose` writes the leading `qpos`/`ctrl` slots,
and `spawnCheck.js` identifies the robot's bodies purely as bodies `1..robotBodyCount-1`.

## Authoring a room

`parseRoomXml` (`examples/utils/environmentComposer.js`) refuses a room that breaks any of
these rules. Each one prevents a silent change to the robot's physics, or a collision
with the robot's names:

| Rule | Why |
|---|---|
| No `<compiler>`, `<option>`, `<default>`, `<visual>` or `<statistic>` | The robot's settings must stay authoritative. A top-level `<default>` would merge into the robot's. |
| Rotations as `quat` only, never `euler` or `axisangle` | The robot's compiler decides whether angles are degrees or radians (Panda says radians). |
| No `file=` anywhere, and no `<include>` | Paths would resolve against the robot's `meshdir`/`texturedir`. Use procedural textures and primitives. |
| Every name starts with `rs_env_` | Panda alone has `white`, `black`, `visual` and `collision`. |
| Exactly one plane, named `rs_env_floor` | Robots that touch the ground only through explicit contact `<pair>`s (apollo, toddlerbot) have those pairs remapped to it. |
| Every body with a joint has an explicit `<inertial>` | A robot whose compiler sets `inertiafromgeom="false"` would otherwise leave it massless. Keep the geom `mass` too. |
| Visual-only detail has `contype="0" conaffinity="0"` | A rug or a floor marking that collides lifts whatever stands on it. |
| Free bodies rest exactly on the surface beneath them, with a realistic mass | The default density of 1000 kg/m³ makes a hollow mug solid. The gate catches 0.5 mm of air. |

Renderer limits apply as well (see "Renderer constraints" in the project's working notes):

- Keep the room inside roughly a 10 m box, because the shadow camera's far plane is 10 m.
- Use thin boxes for walls.
- Keep visible geometry in `geom_group < 3`.

Rooms are cutaways: walls on the back and both sides, with the camera side open.

**The `rs_env` default class.** The frame and every prop carry `childclass="rs_env"`.
That class re-states MuJoCo's built-in geom, joint and site defaults: type, contype,
conaffinity, condim, friction, solref, solimp, margin, gap, rgba, density and so on.
A robot's *main* `<default>` applies to everything after its include, room included. In a
control test, one robot's defaults made the props fall 4.9 m through the floor.

**Adding a room, or changing one:**

1. Write `examples/environments/<id>.xml` to the rules above.
2. Add its entry to `environments.js`:
   - `workstations` for fixed robots, each a `rect` with `top`, an `approach` edge,
     `mount: 'surface' | 'pedestal'`, `along` fractions and a `camera`;
   - `floorAreas` for mobile robots, each a centre, radius, `facing`, `serves` and
     `camera`;
   - `props`.
3. **Bump the room's `version`**, and `ENVIRONMENTS_VERSION` if the library shape changed.
   The version is recorded in every saved scene and in the parity fixtures, so a stale
   reference fails loudly.
4. Run the checks:
   - `npm run test:env`;
   - `npm run test:env:gate`;
   - `npm run test:physics`, regenerating the fixtures if the room is in a parity case
     (see `physics-accuracy.md`);
   - optionally `npm run test:env:sweep`.
5. Bump `?v=N` in `index.html`.

## How a robot is placed

No robot is described by hand. Placement is measured from each robot's compiled model,
which is what makes uploads work.

**1. Profile** (`robotProfile.js`). The robot is compiled alone, together with its scene's
compiler and options, posed at home, and measured from collision geometry. Most fields
are measured at the home pose; `reach` samples random joint configurations.

| Field | Meaning |
|---|---|
| `baseType` | `fixed` if no world-attached body has a joint (arms, hands); `floating` if one has a free joint (Stretch, quadrupeds); `planar` if a base slides on joints (tidybot) |
| `boxes`, `baseBoxes` | World AABBs of the collision geoms; `baseBoxes` covers the base alone |
| `rootZMin`, `zMin` | Lowest point of the base, and lowest collision point overall |
| `baseCenter`, `baseRadius` | Horizontal footprint of the base |
| `height` | Top of the robot at home |
| `reach` | Farthest horizontal distance of any leaf body over 256 seeded random joint samples |
| `manipDir` | The heading the robot works toward. First choice: the side with the longest reach, when that is lopsided (Stretch). Otherwise: the direction of the end effector at home. Otherwise `+x` (`manipSource: "default +x"`). |

Profiles are cached by pack commit or by a hash of the uploaded XML, and by
`PROFILE_VERSION`. **Bump `PROFILE_VERSION` whenever the probe or the measurement
changes.**

**2. Candidates** (`placementCandidates`). Which branch applies depends on the robot:

- **A fixed robot**, unless it is floor-standing (see below), goes on a workstation.
  - Its base centre sits just inside the approach edge: `baseRadius + 2 cm` in for
    `mount: 'surface'`, or beside the edge on a cylinder pedestal for `mount: 'pedestal'`.
  - It faces across the surface.
  - The surface top goes at `supportHeight = min(0, rootZMin, zMin)` in the robot's frame.
    That is the lower of the base and anything else reaching lower at home: UR10e's
    shoulder capsule dips 27 mm below its mounting face, and a hand's fingertips hang
    below its palm.
  - When that lowers the surface below the base, a **visual-only riser** cylinder fills the
    gap (`riserFor`). It is visual only because the robot is welded to the world and
    needs no support, while a collision riser would hit the very geometry that caused
    the lift.
- **A floor-standing fixed robot** is one more than 1.2 m tall above its support
  (`FLOOR_STANDING_HEIGHT`; google_robot is one). It goes on the floor, like a mobile
  robot.
- **A robot with no measured working direction** tries all four quarter turns at every
  workstation. Example: aloha, whose arms face each other across its own middle. Facing
  `+x` alone put aloha's 1.33 m frame across a 0.8 m desk and 93 mm into the wall.
- **Floating and planar robots** go in floor areas.
  - The floor meets the robot's lowest point (`pose.z = -zMin`).
  - A robot that `serves` a surface steps up to it first, with its base edge 10 cm from
    the surface edge, then backs off in 10 cm steps.
  - Its working direction faces the area's `facing`.

**3. Ranking** (`rankCandidates`). Box-clear candidates come first, in slot order. The
rest are sorted by overhang, then by overlap volume.

Boxes only *rank* candidates. They are too coarse to reject one, because an arm reaching
over a bench overlaps the bench's box without touching it. A base overhanging its table
is the one thing boxes can state with certainty, so it is warned about at this stage.

**4. Spawn check** (`spawnCheck.js`). After compiling and posing the real scene, MuJoCo's
own contacts decide. If the robot starts more than 1 mm inside the room, the loader tries
the next box-clear candidate, at most twice. If no candidate is clean, the warning is
shown to the user and saved with the scene.

A fixed arm welded to the world never reports contact with the static room it stands on,
because MuJoCo skips world-world pairs. So "base on the counter" is never a false alarm.

**5. Props and camera.**
- Props go on the robot's work surface, within reach, in the robot frame. They are sized
  for an ~0.85 m arm and scaled down (never up), by `reach / 0.85` with a floor of 0.5.
- The camera looks from the slot's hand-chosen side at the props, so walls and racking
  never block the view.

## Robot sources

**Packs.** `tools/gen-robot-manifests.mjs` generates `robotManifests.js` from the local
`mujoco_menagerie` checkout.

- **File lists.** It follows `<include>` and nested `<model file>` recursively.
- **Scene settings.** It also lifts what each robot's Menagerie `scene.xml` adds to the
  physics into `sceneSettings`:
  - `<compiler>` (minus `meshdir`, `texturedir` and `assetdir`);
  - `<option>`, with `<flag>`;
  - contact `<pair>`/`<exclude>`, and the names of the floor geoms;
  - the first `<key>` as `homePose`.
- **What it refuses.** It refuses a main-level `<default>` in a scene, a contact `class`,
  and a scene `<option>` placed *before* the include whose attribute the robot also sets.
  Copying that option after the include would invert its precedence.
- **Who carries them.** 11 packs carry scene settings today: trossen_wxai,
  robotiq_2f85, robotiq_2f85_v4, tetheria_aero_hand_open, apptronik_apollo, unitree_h1,
  fourier_n1, toddlerbot_2xc, toddlerbot_2xm, rainbow_robotics_rby1 and google_barkour_vb.

When composing:
- floor pairs are pointed at `rs_env_floor`;
- anything naming an object the robot does not have is dropped and logged;
- the home pose is truncated to the robot's own `nq`/`nu`.

Four Robot-picker entries are a scene with the robot inline (`entryIsScene`: iit_softfoot, the
Panda and xArm7 hands, realsense_d435i). Their floor is removed rather than stacking two
floors at different heights.

**Uploads** are composed in place, inside their own `custom_scenes/<name>/`, so their
meshes resolve:

- `robospace_robot.xml` is a cleaned copy of the upload. Keyframes are stripped, and the
  pose is kept, because a keyframe sized for the robot aborts the module once the room
  adds a joint. World ground planes are removed, and any floor `<pair>`s that named them
  are lifted.
- `robospace_environment.xml` and `robospace_env.json` sit beside it.
- The upload's own options and compiler come with it, because it is its own scene.
- Choosing **None** reloads the upload's own entry and deletes the three files.
- An upload into an active room recomposes it (`FileUploadManager.js`).

**Persistence** needs no new snapshot field.
- **The room's own files** sit in the scene directory: the composed XML and
  `robospace_env.json`, which holds the room, robot source, slot, props, surface, camera
  and warnings. They are saved inline.
- **The pack** stays a `{id, commit}` reference.
- **On restore**, the bridge re-fetches the pack, reloads the scene, and sets both
  pickers from `robospace_env.json`.

Pack scenes alternate between `custom_scenes/environment` and `custom_scenes/environment_b`.
`writeGeneratedScene` wipes its directory before fetching, and a failed apply must not wipe
the scene that is still running (ARCHITECTURE §F, "Silent failures").

## Tests

| Command | What it proves | Network |
|---|---|---|
| `npm run test:env` | Composer output, room rules, placement maths with synthetic profiles, scene settings, the `rs_env` class, the heap message. 183 checks, each risky one with a "must happen" control. | no |
| `npm run test:env:gate` | Every room × Panda, UR5e, SO-101, Stretch 3 and a synthetic upload, through `applyEnvironment`. Checks a clean spawn (≤ 1 mm), props at rest, settling, and a 5 s hold. 174 checks. | first run only |
| `npm run test:env:snapshot` | Save → wipe → restore for a pack and an upload. A failed switch leaves the running scene, its files and a save untouched. | first run only |
| `npm run test:env:sweep` | All 70 packs × 3 rooms, one worker process per robot, reading pack files from the local `mujoco_menagerie` checkout. Writes `.cache/env-sweep/report.md`. **Not a gate.** | no (`ROBOSPACE_SWEEP_NETWORK=1` to use the CDN) |

Packs are cached on disk under `.cache/robot-packs` (`ROBOSPACE_PACK_CACHE` to move it).

**Sweep, 2026-12-07:** 70 robots × 3 rooms in 83 s: **ok 170, WARN 33, FAIL 7.**

- **FAIL:**
  - `ms_human_700` × 3: "memory access out of bounds", even with no room.
  - `shadow_dexee` × 3: needs the `mujoco.pid` plugin, which the official WASM build does
    not ship.
  - `apptronik_apollo` in the kitchen: hits the 2 GB heap ceiling (see below).
- **WARN:** uncontrolled legged robots falling or twitching (cassie, the humanoids, go2,
  flybody), and aloha, which is 0.6 mm from rest in every room. A WARN repeated identically
  in all three rooms is the robot, not the placement.

## Known limits

- **The 2 GB WASM heap.** It never shrinks, and every compile keeps some of it.
  - apptronik_apollo's bare scene reaches 1.56 GB, and fourier_n1 is similar. Starting from
    UR5e in a room (264 MB), both fail to fit, while toddlerbot fits once.
  - The failure is an allocation error, not an abort, and the previous scene keeps running.
  - The user sees `ENV_OUT_OF_MEMORY` with the megabytes in use and a suggestion to reload
    the page.
  - Measure the heap only with `heapBytes(model)` (`wasmHeap.js`): touching
    `mujoco.HEAPU8` aborts the module.
- **`?mj=legacy` has no environments.** Profiling needs `geom_aabb` and `mj_kinematics`,
  which the 3.3.2 binding lacks.
- **Articulated fixtures.** Drawers and doors that open are out of scope for authored
  rooms, as they are for the agent.
- **Uncontrolled legged robots fall.** Placement puts them on the floor correctly; they need
  a controller to stand.
- **Browser checks are still needed:**
  - each room with UR5e, Panda, Stretch, SO-101 and a quadruped;
  - the floor rotating with the room, shadows, the riser and the camera;
  - Reset and **E**;
  - a URDF upload placed in the kitchen;
  - `load_environment` and `environment_info()` from Python;
  - save and reload restoring the room.
