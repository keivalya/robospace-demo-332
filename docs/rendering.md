# Rendering: two profiles, and how they are checked

**Last verified: 2026-12-11**, in headless Chrome (SwiftShader) and against native MuJoCo 3.14.0.
Nothing here has been judged on a real GPU, a laptop or a phone. Ask a human to do that.

The simulator draws every scene in one of two ways:

| Profile | Used for | What it is |
|---|---|---|
| `studio` | the screen, by default | colour-managed, tone-mapped, image-lit, PBR materials, filtered textures |
| `mujoco` | every camera capture: `camera_image()`, the VLA loop, thumbnails | exactly what the capture drew before profiles existed |

`?render=mujoco` puts the capture's materials, textures and floor tiling on screen, with no
tone mapping or image lighting, for comparing. It is **not** the captured pixels:
- the screen still encodes to sRGB, while a capture stays linear, so the screen is brighter;
- a capture adds MuJoCo's headlight and zeroes the app's ambient light; the screen does
  neither.

For the exact pixels a policy sees, call `camera_image()`. From Python:
- `set_render_profile('mujoco' | 'studio')` changes the screen;
- `set_lighting('noon' | 'morning' | 'evening')` changes the studio mood;
- `camera_image(..., profile='studio')` asks for a studio capture.

The code is `examples/utils/renderProfile.js`.

## Why there are two

The capture was tuned frame by frame against MuJoCo's own renderer on the inference board.
- The board's 8×8 luma signature agrees with it to 0.3 of 255.
- Textures alone moved a vision policy from 0/4 to 4/4, measured on the board with one
  policy and only the textures changed.

**Anything that changes the pixels a policy sees has to be measured on the board first.** So
realism goes into `studio`, and `mujoco` stays as it was. The render-parity check (below)
fails if a capture changes by a single byte.

## What `studio` changes

All of it is renderer state, a uniform, a light setting, or which of two textures a material
samples. A capture switches to `mujoco` for its one render and back. Nothing is rebuilt and
nothing is re-uploaded.

- **Colour.** MuJoCo's colours and texels are display (sRGB) values. A shader patch decodes
  them to linear before lighting, so the output encoding is right. Without it, everything
  looked washed out on screen.
- **Tone mapping and lighting.**
  - ACES Filmic tone mapping (three r150 has no AgX).
  - Image-based lighting from three's `RoomEnvironment` through PMREM. Nothing is downloaded.
- **Materials.**
  - MJCF's PBR values where the model sets them: `metallic` and `roughness`. Unset values
    read as -1 and fall back to the old mapping.
  - `emission`, which is a multiple of the material colour.
  - `reflectance`, shown as image-light intensity.
- **Shadows.** Each shadow-casting light's frustum is fitted to the scene's bounds on every
  load, and refitted every 120 frames. It used to be three's fixed 10 m box. Bias is tuned
  from the texel size.
- **Textures.** Filtered, mipmapped and anisotropic, as MuJoCo's own renderer draws them.
  - The capture keeps three's default for a `DataTexture`: nearest texel, no mipmaps.
  - The two copies share pixel data. The studio copy is uploaded only when a studio frame
    first draws it. A reload disposes both (`disposeThree.js`); it used to dispose only
    the one in use.
- **Plane tiling as MuJoCo does it** (below), on the studio copy only.
- **The selection tint** (double-click a body) is re-applied after every profile switch,
  so a capture no longer wipes it, and clearing it restores the studio emission rather
  than black (`setHighlight`). Captures show the tint, as they always did.
- **Studio captures.** r150 writes every render target linear, because its output encoding
  applies to the canvas only. So a studio capture:
  - renders to a float target where the device allows;
  - is encoded to sRGB on readback;
  - has its clear colour decoded first, so the background matches the screen.

  Before this, a studio capture came out visibly darker than the screen.

## Plane tiling: on screen now, in captures after a board run

MuJoCo's rule, measured natively with a top-down camera:
- With `texuniform="true"`, a plane repeats its texture `texrepeat` × half-size times.
- Without it, a finite plane repeats `texrepeat` times edge to edge.
- An infinite plane (size 0) tiles as if its half-size were 1, either way.

The browser ignored `texuniform`. Every Menagerie floor (`texuniform`, `texrepeat 5`,
infinite, drawn as a 100 m quad) was tiled 50× too coarsely: each check was 10 m across
instead of 0.2 m.

`mujocoUtils.js` computes both and keeps them apart. The studio copy of the texture gets
MuJoCo's tiling (`rsStudioRepeat`); the capture's copy keeps the old one. Two reasons:
- The Panda and SO-101 policies see these floors, and nobody has run them on the board
  against the new tiling.
- At 0.2 m checks, the texture's 1-texel edge lines alias under the capture's nearest-texel
  sampling (a 224–320 px capture minifies it 2–4×), where native MuJoCo mipmaps them. So the
  change would bring a new difference from native along with the fix.

Meta-World's floor does not set `texuniform`, so it was never affected. To move captures
to native tiling: set the capture copy's repeat in `mujocoUtils.js`, ideally with mipmaps,
measure on the board, then update G2 below.

## Fixes that apply to both profiles

Each was measured against native MuJoCo, and each changes captures of the scenes it
touches. They are listed so that nobody mistakes the change for a regression.

- **`mat_texuniform` is readable.** On the official build every `bool` array throws a
  BindingError. `mujocoCompat.js` rebuilds it from the per-element accessors, like the other
  seven.
- **Textures with 1, 2 or 4 channels** (`tex_nchannel`) are no longer read as RGB. They were
  scrambled before.
- **Height fields are drawn.** `hfieldGeometry()` builds a grid of `nrow × ncol` heights.
  Before, they drew nothing.

## The render-parity check

```bash
npm run render:parity                                   # this checkout
npm run render:parity -- --base /path/to/other/checkout # also prove captures are unchanged
```

It needs Chrome, the network (Pyodide and three.js come from CDNs) and
`tools/physics/.venv`. It writes `.cache/render-parity/report.md` and every image.

The scene is `test/fixtures/render_parity.xml`:
- a checker floor;
- red, green and blue materials with different specular and shininess;
- a half-transparent box;
- one directional light that casts shadows;
- two cameras: `parity_cam` (three-quarter view) and `top_cam` (straight down at bare
  floor).

The tool fills in placeholders to make three variants:
- **policy:** floor tiled per object, like Meta-World's;
- **uniform:** floor tiled per metre, like every Menagerie floor;
- **recolour:** policy with one checker colour changed.

| Gate | What it checks | Positive control |
|---|---|---|
| G0 | no page exception or console error | — |
| G1 | two captures of a paused scene are identical; a `mujoco` capture after a `studio` capture is unchanged | — |
| G2 | with `--base`: the captures of both floors (per object, like Meta-World's; per metre, like Menagerie's) are byte-identical to the base checkout's | G3 |
| G3 | recolouring one texture moves the 8×8 luma signature by > 3/255, natively and in the browser | it is the control |
| G4 | the screen's floor (a studio capture from `top_cam`) has native's checker period within 5%, in both tiling modes | native with `texrepeat` doubled differs by > 30% |

Results on 2026-12-11, against the `environments` branch (`5ea1f60`) as the base: **all gates
pass.**

| | native | screen (studio) | capture (mujoco) | base capture |
|---|---|---|---|---|
| checker period, uniform floor (px) | 37 | 38 | 57 | 57 |
| checker period, per-object floor (px) | 57 | 56 | 57 | 57 |
| G3 luma8 shift: native / browser | 34.0 / 26.8 | | | |

## Teaching overlays are screen only

The contact, centre-of-mass, joint-axis and frame overlays (`visualize()`,
[`teaching-overlays.md`](teaching-overlays.md)) are on three.js layer 1. Only the main
camera enables that layer. `CameraViewer`'s camera keeps layer 0 alone, so a capture is
the same bytes with the overlays on and off: `npm run test:browser:overlays` compares
them. **Never enable layer 1 on the capture camera.** `test:visualizers` scans for it.

## Synthetic cameras are aimed from the previous capture

Found 2026-12-12, while checking captures during a replay. **Fixed on the
`capture-camera-aim` branch, which must not merge before a board run**, because the fix
changes what the Panda policy sees.

A robot with no camera of its own gets three synthetic ones: `front_camera`,
`overhead_camera` and `gripper_camera` (`CameraViewer._updateVirtualCamera`). They are
what the Panda VLA loop sees, which captures the front and gripper cameras alternately.
Meta-World uses its MJCF camera `corner4`, which takes the other path and is unaffected.

The cause is in three r150's `Object3D.lookAt`:
1. After the first capture, the capture camera has `matrixAutoUpdate = false`.
2. `lookAt` calls `updateWorldMatrix`, which recomputes the matrix only when
   `matrixAutoUpdate` is on. So `matrixWorld` still holds the previous capture's
   position.
3. `lookAt` takes the camera's position from `matrixWorld`. It therefore computes the
   rotation that aims from the **previous** capture's position at the new target.
4. `updateMatrix()` then puts the new position together with that rotation.

So each capture is aimed from wherever the last one stood:
- the first capture after the robot or the framing moves differs from the second;
- alternating cameras, each image is aimed from the other camera's position.

Measured on UR5e at 256×256, as the mean absolute difference out of 255 between a
capture taken after itself and one taken after the other camera:

| Camera | Mean difference |
|---|---|
| front | 31.7 |
| gripper | 36.4 |

In the second case the front image shows almost none of the robot, and the gripper image
shows a wall. The same lag is on `main` (`61bda86`). Ruled out as the cause: shadows, the
headlight and the studio shadow refit, each turned off in turn.

The fix is one line at the top of `_updateVirtualCamera`: `matrixAutoUpdate = true`,
so `lookAt` reads the new position. It changes what the Panda policy sees, possibly for
the better, since the policy was trained on MuJoCo's own renderer, which has no such
lag. Measure it on the board before merging.

`npm run test:browser:cameras [-- <checkout>]` captures each synthetic camera after
itself and after each other camera, paused, and compares the images. Its controls:
- no image is blank;
- the three views differ from each other.

Results on UR5e at 256×256:

| Checkout | Result |
|---|---|
| with the fix | all six pairs identical |
| without it (`a11405b`) | all six differ, mean 22–74 of 255: front after overhead 58.6, overhead after gripper 73.6 |

`render:parity`'s G2 does not cover this. Its captures use cameras defined in the model
(`parity_cam`, `top_cam`), which take the other path, and they stay byte-identical with
the fix.

`test:browser:replay` compares the second of two captures, so this defect cannot make
its check pass or fail.

## Known differences from native MuJoCo

These are measured or seen, not fixed. Each would change policy images.

| Difference | Where | Why it stays |
|---|---|---|
| Background is the app's blue-grey; native is black (or the model's skybox) | both | the board-tuned capture has it; Meta-World sets its own clear colour |
| Capture textures are nearest-texel with no mipmaps; native filters | `mujoco` | changes every textured capture; needs a board run |
| A `texuniform` plane (every Menagerie floor) tiles 50× too coarsely in captures | `mujoco` | see "Plane tiling"; needs a board run |
| The `mujoco` screen (`?render=mujoco`) is sRGB-encoded and lit by the app's ambient light; a capture is linear, with MuJoCo's headlight and no ambient | screen | it is a comparison view; `camera_image()` is the policy's pixels |
| In a studio capture, fog is mixed after encoding and translucent geoms blend in linear space | studio captures | not policy-facing; read from three r150's code, not measured |
| Box, sphere and cylinder textures use three's per-face UVs; MuJoCo maps 2D textures in object space | both | rare in Menagerie (meshes carry their own UVs) and in Meta-World (cube textures); not yet measured |
| No specular term from the headlight | `mujoco` | worth 0.3 of 255 on the board's signature (CameraViewer.js) |
| `skybox` textures are not drawn | both | not implemented |
| A synthetic camera (`front_camera`, `gripper_camera`, `overhead_camera`) is aimed from the previous capture's position | both | see "Synthetic cameras are aimed from the previous capture"; the fix changes Panda policy images, so it needs a board run |

On the fixture, the capture against native is 110/255 mean absolute difference for the
per-object floor and 79/255 for the per-metre one (2026-12-11). Most of it is the background
and the overall lighting level. Do not use that number as a quality
score: it is there to show when something moves. For the policy question, use the board's
own luma signature (`npm run test:metaworld` with `MW_ASSETS`).

## Not verified

- **Real GPUs.** SwiftShader cannot judge GPU cost, banding on a real panel, or how
  anisotropic filtering looks on a trackpad-scrolled floor.
- **The VLA board.** No policy has been run against these changes. The parity check proves
  the captures of both kinds of floor are byte-identical to before. That is the claim; a
  board run would confirm it.
- **Lighting moods** have only been seen in screenshots.
