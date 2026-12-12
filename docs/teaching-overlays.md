# Teaching overlays and live-plot sources

**Last verified: 2026-12-12**, in Node against the default build (MuJoCo 3.14.0) and in
headless Chrome (SwiftShader). Nobody has looked at them on a real GPU, a laptop or a
phone. Ask a human to do that.

The overlays draw what the physics is doing on top of the scene. The plot sources graph
it. Both are for teaching: "why does the robot fall over?" has an answer you can see.
The code is `examples/utils/visualizers.js` and `examples/utils/plotSources.js`.

## What there is

| Overlay | Drawn | Read from Python |
|---|---|---|
| `contacts` | a red dot at every contact the solver uses, and an orange arrow for its force, normal and friction together | `contacts()` |
| `com` | a yellow ball at each robot's centre of mass. For a robot that stands on its own (one with a free joint), also a line down to the point under it and a disc there | — |
| `joint_axes` | an arrow along every hinge (green) and slide (blue) joint, centred on the joint | — |
| `frames` | each robot body's frame: x red, y green, z blue | — |

Turn them on from the toolbar (**Show**, four checkboxes) or from Python:

```python
visualize(contacts=True, com=True)
print(contacts()[0])        # geom1, geom2, body1, body2, pos, normal, dist, normal_force, force
print(energy())             # {'potential': ..., 'kinetic': ..., 'total': ...}
plot('energy')              # or 'contact_force', or 'joints' (the default)
```

`plot()` sources:

| Source | Traces |
|---|---|
| `joints` | the first eight joint positions, sampled every physics step (as before) |
| `energy` | potential, kinetic and total, in joules |
| `contact_force` | the summed normal force on the robot from anything that is not the robot, in newtons. For a robot with a free joint, its weight too: standing still, the two are equal |

## Rules the code keeps

- **Screen only.**
  - Every overlay object is on three.js layer 1, and only the main camera enables it.
  - `CameraViewer`'s camera keeps layer 0 alone. It draws the picture-in-picture and every
    capture: `camera_image()`, the VLA loop and thumbnails.
  - So a capture is the same bytes with the overlays on and off, checked in the browser.
  - Raycasts default to layer 0, so a drag never grabs an arrow.
  - This matters because a policy must never see an arrow (`rendering.md`).
- **The reads never change the physics.**
  - `energy()` and `contacts()` run `mj_forward` first, so they describe the state as it
    is now, including a `set_qpos()` since the last step.
  - `forward` writes only derived quantities. 1,500 steps that read energy, contacts and
    centres of mass every 7th step are bit-identical to 1,500 that do not, under both
    friction cones.
  - The control: a 1e-12 nudge at step 300 does show.
- **What is drawn during a replay is the replayed pose.**
  - The overlays are drawn inside the render loop's borrow (`withReplayPose`,
    `motionRunner.js`), so they match the robot on screen.
  - The energy and contact-force plots are not sampled during a replay: it has no
    velocities, so it has no kinetic energy to plot. They sample while the simulation
    steps live, once per drawn frame.
- **A fixed arm gets neither a line under its centre of mass nor a weight trace.** It is
  held by its mount, which is not a contact, so neither would mean anything. This was
  found by looking at the screenshots. The first version drew a disc on the UR5e's base,
  and a 206 N weight beside 0 N of contact force.
- **A failure turns the overlays off** with a console warning, and a failing plot source
  falls back to `joints`. Neither counts as a render fault, three of which pause the
  simulation.
- **Bad input is refused whole.** `visualize(com=1)` raises: a boolean is required. An
  unknown name raises too. A refused change changes nothing, not even its valid half.

## Which bodies are the robot

A room's bodies are named `rs_env_*`, and a prop's geoms use an `rs_env_prop_*` material.
`environmentComposer` enforces both, and `environmentBodies()` reads them, including
children (the kitchen drawer is inside a room body). Centres of mass and frames are drawn
for the robot only. Contacts and joint axes are drawn for everything, so the drawer's slide
shows.

## How it is checked

`npm run test:visualizers` (Node, real WASM, real three.js r150, no WebGL):
- **Contact forces.**
  - A resting 2 kg box: the normal forces sum to 19.62 N.
  - On a 20° incline, the world forces with friction sum to straight up.
  - Control: the normal force alone leans 6.3 N downhill, so the friction rows are read.
  - A contact with no constraint row is left out.
- **Centres of mass.**
  - The point under the centre of mass is found through the robot's own geoms. Control:
    an unfiltered ray stops on the robot.
  - A ball above a room table finds the table top.
- **Joint axes and energy** against analytic values: ½mv², ½Iω², mgz.
- **Drawing.** Every overlay object is on layer 1 alone, and neither a capture camera nor
  a raycaster sees them. Control: a scene mesh is seen by both.
- **Source scans** check that the overlays are drawn only inside `withReplayPose`, and
  that `CameraViewer` never enables another layer.

Removing each of three fixes was checked to fail its test:
- reading the contact frame by columns;
- not skipping the robot's own geoms;
- leaving the overlays on layer 0.

`npm run test:browser:overlays` (headless Chrome):
- **The UR5e in the kitchen:**
  - the screen changes when the overlays come on, while `camera_image()` keeps the same
    bytes;
  - `contacts()` lists 20, with a dot drawn for each;
  - the checkboxes follow `visualize()`, and real clicks work;
  - the plots sample on every stepping frame;
  - all four overlays cost 0.27 ms a frame to update.
- **H1 on a floor:** its centre of mass has its line down to the floor.
- Screenshots are saved in `.cache/overlays/`.

## Not verified

- Real GPUs and phones. SwiftShader drew the kitchen at about 5 fps with everything on.
  The overlays' own update is 0.27 ms, so the rendering is what costs.
- Whether the arrow scale reads well for very large or very small robots. It is set from
  the robot's extent (0.1 to 3 m) and weight. The weight arrow is half the robot's size.
- Overlays in lab mode: they are hidden there with the other view buttons, and lab mode
  has not been tried with them.
