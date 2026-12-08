# Physics accuracy: what is verified, and how

**Last verified against the code: 2026-12-07.** `test:physics`, `test:env:gate`,
`test:env:snapshot`, `test:scene` and `test:env` all passed that day. `test:metaworld`
was not run, because it needs the Meta-World asset tree (`MW_ASSETS`).

"Accurate" covers three claims, each with its own test:

1. **The browser computes what native MuJoCo computes.** The browser runs the official
   `@mujoco/mujoco` 3.14.0 WASM build; native means `pip install mujoco==3.14.0`.
2. **Every scene we ship is physically sound.** Nothing starts inside anything, props are
   at rest, and nothing drifts or blows up.
3. **Prop parameters are realistic.** Masses are explicit, and inertias are explicit and
   correct.

**What is not claimed:** that the simulation matches a real robot (sim-to-real), anything
about rendering, or that the live render loop keeps real time. See "Not verified" at the
end.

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

## Not verified

- **Sim-to-real.** No claim is made about real robots. Robot dynamics are whatever
  Menagerie's models say.
- **Rendering.** Every Node suite stubs three.js.
- **Live-loop timing.** The render loop drops simulated time on frames over 35 ms and
  applies controls once per frame. That is deliberately left for the next pass. Motion
  calls (`move_to`, `run`) are unaffected, because they step synchronously.
- **Mesh contact in step parity, separately.** Inertials are injected but meshes are not.
  A mesh that compiles differently and touches something during a run would show up only
  as a step-parity divergence, with nothing pointing at the mesh.
- **The legacy build's environments.** They are disabled there (no `geom_aabb`).
