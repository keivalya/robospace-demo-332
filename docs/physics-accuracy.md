# Physics accuracy: what is verified, and how

**Last verified against the code: 2026-12-07.** `test:physics`, `test:env:gate`,
`test:env:snapshot`, `test:scene` and `test:env` all passed that day. `test:metaworld`
was not run, because it needs the Meta-World asset tree (`MW_ASSETS`).

**Partly re-verified 2026-12-11** on the `scene-switching` branch: section 6 is new
(`test:physics-options`), section 5 was rerun with its new robot-only column, the
live-loop timing item under "Not verified" was measured in headless Chrome and fixed, and
section 7 (`test:export`) is new.

"Accurate" covers three claims, each with its own test:

1. **The browser computes what native MuJoCo computes.** The browser runs the official
   `@mujoco/mujoco` 3.14.0 WASM build; native means `pip install mujoco==3.14.0`.
2. **Every scene we ship is physically sound.** Nothing starts inside anything, props are
   at rest, and nothing drifts or blows up.
3. **Prop parameters are realistic.** Masses are explicit, and inertias are explicit and
   correct.

**What is not claimed:** that the simulation matches a real robot (sim-to-real), anything
about rendering, or that contact friction has real materials' values (it is MuJoCo's
default, μ = 1; see section 6). See "Not verified" at the end.

## 1. Engine parity: `npm run test:physics`

Each case is a robot placed in a room by the product's own `applyEnvironment`
(`tools/physics/parityCase.mjs`). The case is driven for 2 s by a recorded control
schedule (a sinusoid per actuator, inside `ctrlrange`), starting from a recorded state.
The native trajectory is a fixture in `test/fixtures/physics/`.

The robot columns below compare its dofs; the props columns compare every prop's position
and angle.

| Case | Robot: WASM vs native | Robot: native nudge | Props: WASM vs native | Props: native nudge |
|---|---|---|---|---|
| `kitchen__upload_arm` | 3.47e-18 | 2.54e-13 | 7.57e-5 | 8.50e-5 |
| `kitchen__franka_panda` | 4.44e-16 | 1.47e-12 | 6.98e-5 | 5.86e-5 |
| `living_room__robotstudio_so101` | 6.09e-11 | 1.51e-6 | 2.03e-4 | 2.39e-4 |
| `warehouse__stretch_3` | 4.77e-14 | 3.97e-12 | 3.31e-16 | 1.90e-4 |

Every value is the largest `qpos` error over 2 s. **Nudge** is how far two *native* runs
drift apart when one starts 1e-12 away, the worst of four directions. It measures how
fast the scene amplifies a rounding-sized difference.

**Reading the table.** On the robot dofs, the browser agrees with native to between 1e-18
and 6e-11, always well under the nudge. On the props it agrees to within the nudge itself,
around 1e-4. That figure is resting-contact chatter, not an engine difference: a
1e-12 nudge produces as much. **A pass on a chaotic case says less than a pass on a calm
one**, which is why both numbers are printed.

### Two gates, because there are two engines in one

- **Compile parity.**
  - Every body's mass, centre of mass and inertia tensor (`R·diag·Rᵀ`, which does not depend
    on the frame) is compared against native's.
  - Bit-identical is not expected everywhere, because an ill-conditioned mesh can integrate
    differently. Stretch's `link_SG3_gripper_body` differs by 0.122 mm in COM and 0.081% in
    tensor, the only body of 85 across the four cases that differs by more than 1e-9.
  - Any difference above 1e-9 is listed. It is a **FAIL** only above COM 1 mm, tensor 1% of
    the largest moment, or any mass difference.
- **Step parity.**
  - The native reference steps with **WASM's compiled inertials injected**
    (`native_reference.py`, `inject_wasm_inertials`), so this gate compares stepping alone.
  - Without that injection, Stretch's 0.12 mm mesh COM difference would show up as a
    "stepping" divergence.
  - Mesh geometry is not injected. A differing mesh that comes into contact would show up
    here.

**Tolerance.** At each sample it is `max(1e-9, 10 × nudge divergence so far)`, applied
separately to the robot dofs and to the props. One combined maximum let a 1% timestep
change pass, because chattering props dominated it.

**Positive controls:** each runs per case and must be caught.

| Control | Must be caught by |
|---|---|
| The timestep scaled by 1.01 | step parity, in the robot dofs by t = 0.05 s |
| The heaviest body's COM shifted by 2 mm | compile parity |

If either passes, the tolerance cannot tell a different simulation from the same one.

**A case fails outright if its scene changed.** The fixture records the sha256 of the
composed XML and of the robot file. Any composer or room change that alters a parity
scene invalidates the reference loudly, instead of quietly comparing two different
scenes.

### Regenerating the fixtures

Regenerate them after a deliberate change to the composer, a room, a pack commit or the
MuJoCo version:

```bash
# once: native MuJoCo, pinned to the WASM build's version
python3 -m venv tools/physics/.venv
tools/physics/.venv/bin/pip install -r tools/physics/requirements.txt

# write each case's exact composed scene directory + case.json to .cache/physics-cases/
node --import ./test/register.mjs tools/physics/export-case.mjs            # [case_id ...]

# replay natively, with the nudge baseline, into test/fixtures/physics/<case>.json
for c in kitchen__upload_arm kitchen__franka_panda living_room__robotstudio_so101 warehouse__stretch_3; do
  tools/physics/.venv/bin/python -I tools/physics/native_reference.py .cache/physics-cases/$c
done

npm run test:physics
```

`requirements.txt` pins `mujoco==3.14.0` to match `package.json`, so a difference is always
an engine-build difference and never a version bump. The test also checks that both sides
report the same `mj_versionString()`.

Packs come from `.cache/robot-packs`. Set `ROBOSPACE_LOCAL_MENAGERIE=1` to read them from
the local `mujoco_menagerie` checkout instead.

## 2. Meta-World vs the inference board: `npm run test:metaworld`

This compares the browser against **the board's** native MuJoCo, not against the same
version.

| Build | Agreement with the board (MuJoCo 3.3.0) |
|---|---|
| Legacy 3.3.2 (`?mj=legacy`) | **4.17e-7** over 300 steps |
| Default 3.14.0 | **1.5e-4** after settling; a persistent **~2.6 mm** hand offset while driving |

The gap is the version difference, 3.3.0 to 3.14.0, not a defect in this build.

The test keeps two kinds of numbers apart:
- `BROWSER_*` asserts this build against itself at 1e-3, which catches any regression;
- `BOARD_*_TOL` says how far the two engines have drifted.

**The "4.17e-7 parity" figure applies to the legacy build only.** It used to be quoted for
the default build in the project's working notes, `main.js`, `metaworldManifest.js` and a prelude comment.
All four were corrected on 2026-12-07.

Without the asset tree the test prints `SKIPPED … Nothing was checked.` and **exits 1**.
Set `ALLOW_SKIP=1` to make a skip exit 0. It used to exit 0 silently, which looked like a
pass.

## 3. Scene health: `npm run test:env:gate`

The gate runs every room with Panda, UR5e, SO-101, Stretch 3 and a synthetic upload,
through `applyEnvironment`. Each check carries its positive control:

| Check | Limit | Control that must fail |
|---|---|---|
| Spawn: robot-vs-room and room-vs-room contact | ≤ 1 mm deep (MuJoCo's own contacts) | a prop sunk 2 cm into a counter |
| At rest: every prop dof's peak `\|qvel\|` over the first second, after a 10 ms contact transient | `max(2e-2, g·dt)` | a prop dropped from 5 cm (~1 m/s at landing) |
| At rest: how far a prop moves in that second | < 0.5 mm | 0.5 mm of air under a prop (moves 1.07–1.16 mm) |
| Settles | within the product's settle budget | — |
| Hold home `ctrl` for 5 s | props < 1 mm and < 0.5°; fixed arm tip < 5 mm; mobile base < 5 mm planar, < 2 mm vertical; prop KE < 1e-4 J; all finite | — |

**Why the rest limit is 2e-2 and not 1e-3.** The kitchen kettle chatters at 3.7e-3 rad/s
on its contact while drifting 0.004 mm in 10 s, which is solver noise, not motion.
Resting chatter also scales with the timestep: SO-101's 5 ms props peak at 2.1e-2. The
displacement check covers what speed alone misses. Props sitting flush sink 0.18–0.39 mm
into soft contact; props with 0.5 mm of air under them move 1.07–1.16 mm.

**Props are made realistic by construction.**
- Every free body carries an explicit `<inertial>`, with mass and diagonal inertia from
  `primitiveInertia`. That function was checked against MuJoCo's own result for box,
  cylinder and sphere.
- A room is refused if a moving body lacks an `<inertial>` (`parseRoomXml`). A robot whose
  compiler sets `inertiafromgeom="false"` would otherwise leave geom-mass-only props
  massless; `test:env` compiles such an upload to prove it.
- Masses are real-world: a 0.30 kg mug and a 0.40 kg carton, not 1000 kg/m³ solids.

## 4. The agent's scene gate: `npm run test:scene`

`tools/check-scene.mjs` runs a candidate scene through the agent's pipeline:
validate, write, compile, home pose, settle, then **3 s of simulated time**. It prints
`UNSTABLE: …` and exits 1 on any of the following:

- non-finite state;
- **MuJoCo resetting the simulation itself**, i.e. time going backwards: its auto-reset
  after a numerical blow-up leaves a state that looks plausible;
- peak `|qvel|` over the **whole window** above 0.05, rather than at the last step only;
- a free body drifting more than 5 mm or turning more than 1°, measured with quaternions;
- never coming to rest while settling.

It used to fail only on NaN, so a scene that never stopped moving passed.
`test/check-scene.test.mjs` asserts two cases:
- the reference kitchen passes;
- the same kitchen with an undamped, non-colliding pendulum fails.

A *colliding* pendulum came to rest against the cabinets and proved nothing.

## 5. Every robot: `npm run test:env:sweep` (report, not gate)

All 70 packs run in all 3 rooms, one worker process per robot. A single module for all 210
pairings ran out of its 2 GB heap partway through. Every robot after that point then
failed with "Error opening file", which was a dead module, not 119 placement bugs. The
2026-12-07 result is in `environments.md`: ok 170, WARN 33, FAIL 7, with every FAIL
explained.

Since 2026-12-11 each robot also has a robot-only column (its own scene, as the Robot
picker loads it), so 280 cells, and each cell is judged by `sceneHealth.checkScene`:
the support gap under a floating robot, a fixed base drawn floating, a robot that cannot
stand unaided, the pop in the first 100 ms, and the gap after a Reset. The 2026-12-11
result: **ok 228, WARN 43, FAIL 9.** The FAILs are the three known ones: ms_human_700
and shadow_dexee cannot load on this build (4 each), and fourier_n1 runs out of heap in
the kitchen. The WARNs are almost all legged robots with no controller falling over, which
is the physics; `environments.md` has the rest.

## 6. Solver settings, integrators and friction: `npm run test:physics-options`

Python's `physics_options()` reads MuJoCo's `model.opt` by name, and
`set_physics(**settings)` writes it (`examples/utils/physicsOptions.js`). Every value is
checked before any is written, so one bad value changes nothing. A change lasts until the
scene is loaded again, because each robot file is tuned for its own settings. The suite
checks the plumbing against the real WASM model: MuJoCo's defaults read back by name;
gravity is written in place and used (a ball falls 0.2025 m in 0.5 s at lunar gravity,
1.22625 m at Earth's, both exact); and timestep 0 is refused, since it would hang the
step loop.

It also checks two lessons with numbers measured on this build.

**Energy drift on an undamped pendulum** (1.2 rad start, 20 s, largest |E − E₀|, with
E₀ = 8.92 J):

| Integrator | dt 0.01 | dt 0.002 | Step 5× smaller |
|---|---|---|---|
| Euler (MuJoCo's default) | 3.93e-2 | 7.73e-3 | 5.1× less drift: first order |
| RK4 | 1.10e-5 | 6.75e-8 | 163× less drift |
| implicit, implicitfast | same as Euler | | nothing here depends on velocity |

**Friction on an incline.** Gravity is tilted, which is the same as tilting the plane. A
box with μ = 0.5 on both geoms should hold while tan θ < μ, and otherwise accelerate at
g(sin θ − μ cos θ). The table gives millimetres moved in the second after 0.5 s of
settling:

| Settings | 0.5 μ | 0.9 μ | 0.95 μ | 1.1 μ (Coulomb: 429.7) |
|---|---|---|---|---|
| pyramidal cone (default) | 0.88 | 5.10 | 5.86 | 431.2 |
| elliptic | 0.62 | 1.44 | 1.57 | 429.9 |
| elliptic, impratio 10 | 0.06 | 0.14 | 0.16 | 430.4 |
| elliptic, impratio 100 | 0.01 | 0.01 | 0.02 | 430.3 |
| elliptic, noslip_iterations 10 | 0.00 | 0.00 | 0.96 | 430.0 |
| pyramidal, noslip_iterations 10 | 0.72 | 5.11 | 5.79 | 431.2 |

Sliding follows Coulomb's law to within 0.5%. Below the threshold, MuJoCo's soft contacts
**creep**: with the default settings, 5 mm per second at 90% of the slip angle. That is
why a cup on a slightly tilted tray slowly walks off it.
`set_physics(cone='elliptic', impratio=10)` cuts the creep tenfold. On the elliptic cone
`noslip_iterations` removes it up to 90% of the slip angle (0.00 mm at 0.9 μ), but not at
95% (0.96 mm, against 1.57 without it). It does nothing on the pyramidal cone.

**Per-material friction was not set, and why.** The plan was a cited coefficient for each
prop and surface. The best reference found is the Engineering ToolBox table, which names
no primary source. It has wood on wood (0.25 to 0.5), glass, metals, plastics on steel and
rubber, but **no ceramic or porcelain at all**, and nothing for cardboard on wood. Those
are the mug, cup, bowl, cereal box, carton and parcel. Values for them would be guesses
presented as physics. Changing only the surfaces does nothing either, because MuJoCo takes
the **larger** μ of two touching geoms, and every prop has 1. So props and rooms keep
MuJoCo's default of 1, which is higher than most real dry pairs, and this document says
so instead.

**The live render loop and real time.** This was measured in headless Chrome on
2026-12-11. The loop resynced whenever a frame was more than 35 ms late, and a resync
took no steps. Below about 28 frames a second, every frame resynced and **the physics
stopped**: 0.12 simulated seconds in 3 wall seconds at 9 fps, and exactly 0 under 4× and
10× CPU throttling. The robot just stayed wherever it had been placed. Replay had the
matching fault: one recorded frame of about 16 ms per rendered frame, so a 2 s motion took
7.9 s at 16 fps and 25 s at 5 fps, and would run at double speed on a 120 Hz display.

Now (`examples/utils/realTime.js`):
- **Stepping** (`stepFrame`): a late frame catches up at most 100 ms of simulated time, and
  spends at most 30 ms of wall time stepping, always at least one step. Capping only the
  simulated debt left a step's cost unbounded: on a device that needs 1.2 ms of wall per
  simulated ms, every frame stepped the full 100 ms and the page fell to 9 fps (modelled);
  with the budget it draws 29 fps at 0.76× real time. One step at 75 ms, which
  `set_physics()` can produce, gives 13 fps instead of a frame every few seconds. Both
  are modelled in `test:physics-options`, not measured in a browser.
- **No bursts:** paused and replay frames ask for a resync, so Play, `skip_playback()` or a
  Reset during a replay starts stepping from now instead of catching up 100 ms at once.
- **Replay:** placed by simulated time, from each frame's recorded time (`advanceReplay`).
  A motion appended while another replays starts from where that one really ended
  (`motionRunner.js`): before, it started from the replayed pose with zero velocity, and
  a thrown ball's second motion began mid-air at rest.
- **Who owns the state during a replay** (since 2026-12-12): the simulation holds the true
  state at all times except inside one draw. To draw a recorded frame, the render loop
  borrows the simulation (`withReplayPose` in `motionRunner.js`):
  1. it keeps the true `qpos` and `qvel` aside (`playback.borrowed`);
  2. it writes the recorded pose, with zero velocity, and runs `forward`;
  3. it draws the screen and the picture-in-picture;
  4. it puts the true state back and runs `forward` again, in a `finally`.

  Nothing else ever sees a recorded pose. This replaced a rule that left the recorded
  pose in the simulation between frames and restored the true state only at the call
  sites that remembered to ask (`syncPlayback`). An independent review (2026-12-12)
  found that the list of sites was never complete:
  - a save or autosave, which lands about 4 s after Run and so usually mid-replay,
    stored the drawn pose with every velocity zero;
  - Python after any `await` other than `yield_control()` read the drawn pose, and
    `set_joint` wrote it back as the state;
  - the JavaScript writers (`simSetObjectPose`, the Meta-World reset and actions)
    started from the drawn pose;
  - `camera_image()` mixed the true camera with bodies posed from the replay;
  - a drag while paused mid-replay was lost when the replay ended;
  - the run summary sent to the parent (`RUN_COMPLETE`) included an earlier script's
    path.

  `syncPlayback` is still called at those sites and is now a no-op between frames. A
  drag while paused ends the replay first. A save reads `trueState(demo)`, which is
  right even inside a draw. A capture during a replay poses the bodies from the true
  state before it renders. A script's run summary uses only the frames recorded after
  it started (`runStart`).

  `forward` between steps does not change a trajectory: 1,500 steps with `mj_forward`
  and the energy calls run every 7th step are bit-identical to 1,500 without, under
  both friction cones. So the extra `forward` per drawn frame costs time, not accuracy.

  The rule before that one restored the last motion's end state unconditionally, and so
  threw away whatever a script wrote between two motions: `run(.5)`,
  `set_qvel(up 10 m/s)`, `run(.5)` ended at −9.81 m/s instead of +5.10 m/s, and a
  `step(250)` between two runs was discarded while the clock kept it (review E).

  `test:physics-options` checks the rule against a real model in Node, 23 checks with
  controls:
  - the state between frames is bit-exact, while the drawn pose differs;
  - a write or `step` between frames survives;
  - a draw that throws still releases;
  - clearing the replay loses nothing;
  - a pause holds its frame;
  - source scans check that only `withReplayPose` borrows, that a drag while paused ends
    the replay, and that saves, exports and captures use the true state.

  `npm run test:browser:replay` (14 checks) checks the real page in headless Chrome. It
  covers a save mid-replay, Python after `asyncio.sleep`, a pause, a write then
  `skip_playback()`, `camera_image()` bytes mid-replay against after it, and a script
  started with Run mid-replay. Each fix was removed once to confirm its test then fails.
- **Readout:** the status bar shows a real-time factor to two decimals whenever it falls
  below 0.9, and Python's `real_time_factor()` reads it. It counts only what the render
  loop stepped (Python's `step()` and `run()` used to inflate it), drops a window with a
  gap over 1 s between frames (a compile or a long script is not slowness), and forgets
  its reading when a new model loads. The chip is compared with what it shows rather than
  with the last reading, so it also clears on the first frame after a reload.
- **One call steps at most 200,000 times** (400 s at the default 2 ms timestep, 2 s at
  1e-5). A longer `run()` or `move_joints()` is refused with the numbers; it used to stop
  early without a word.

Measured after the change, in the same harness:

| Measurement | Result |
|---|---|
| Stepping at ~10 fps, CPU throttle 1× / 4× / 10× | 0.99× / 0.97× / 0.93× real time |
| A 2 s motion's replay at ~9 fps / ~4.5 fps | 2.2 s / 2.4 s |
| Readout at a forced 4 fps | "0.4× real time", when it printed one decimal; it prints two now, and a later check at 600 px showed "0.40×" with the suffix hidden |

The suite runs the real `stepFrame`, `advanceReplay`, `RealTimeMeter` and `runMotion`
(the last on a real model). Its controls: the old rule, which must freeze in the same
harness; the same loop with no wall budget, which must fall below 10 fps; a replay that
really has moved the live state before a motion is appended; and, for state written
between motions, the old unconditional restore, which fails five of its checks with the
numbers above. Removing the release from `withReplayPose` fails six. It also scans
`main.js` to check that the render loop uses them, since `_renderFrame` needs WebGL.

`set_physics()` checks types instead of coercing them: `gravity="123"` used to become
`[1, 2, 3]`, and `""`, `[]` and Python's `True` became 0 or 1. NaN and infinity are
refused in Python with the setting's name.

## 7. Exported scenes in native MuJoCo: `npm run test:export`

`export_scene()` downloads the running scene as a zip: the scene's folder as compiled, the
live physics options, the state now (with the solver warm start) and the spawn state,
and `load_in_mujoco.py`. The test places the uploaded fixture arm in the kitchen, drives
it for 0.5 s with the integrator switched to RK4, exports, and steps 1 s more on both
sides with the same controls. Measured 2026-12-11:

| | max difference after 1 s |
|---|---|
| the arm's 3 dofs, from the export | 0 (bit-identical) |
| the drawer and props, from the export | 2.1e-5 (resting contact) |
| control: the XML alone, from a fresh `MjData` | 2.4e-6 |
| control: the exported state, without the exported options (Euler) | 2.1e-4 |

Both controls must be at least 1000 times further than the export, or the comparison
could not see what the export carries. Not covered: a pack robot (the case uses the
offline upload), and a mesh whose inertia native compiles differently (Stretch's
`link_SG3_gripper_body`, section 1).

## Not verified

- **Sim-to-real.** No claim is made about real robots. Robot dynamics are whatever
  Menagerie's models say.
- **Rendering.** Every Node suite stubs three.js.
- **Live-loop timing on real hardware.** Section 6 was measured in headless Chrome with
  SwiftShader, at 4–10 fps, and the wall budget is modelled in Node. Neither a real laptop
  nor a phone has been measured. Controls set through `control_loop` are still applied
  once per rendered frame, not once per step.
- **Real materials' friction.** Contacts use μ = 1; see section 6 for why.
- **Mesh contact in step parity, separately.** Inertials are injected but meshes are not.
  A mesh that compiles differently and touches something during a run would show up only
  as a step-parity divergence, with nothing pointing at the mesh.
- **The legacy build's environments.** They are disabled there (no `geom_aabb`).
