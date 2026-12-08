"""Render the robot and room thumbnails the toolbar pickers show.

Called by tools/thumbnails/build.mjs, which writes the job list and the catalog:

    tools/physics/.venv/bin/python -I tools/thumbnails/render.py JOBS.json OUT_DIR

Each robot is its pack's robot file alone, never its Menagerie scene: scenes carry demo
objects (the Robotiq gripper's cube, Trossen's table). The robot file is included from a
wrapper in a scratch directory of symlinks, with the scene's compiler settings the app
also applies (an angle unit changes the robot's shape), so nothing is written into the
Menagerie checkout. Floor planes and the model's own lights are deleted (MjSpec) and
every robot gets the same studio lights, so 70 robots from 40 makers read as one set. The background is made transparent from a
segmentation pass rather than by keying a colour, which is what makes "no background"
clean: MuJoCo says exactly which pixels are the robot. Supersampled 3x and downsampled,
so the edges are soft.

Framing is measured, not guessed: a low-resolution segmentation render finds where the
robot actually landed on screen, and the camera is moved and zoomed until it fills the
same share of every tile, centred. A bounding-sphere estimate makes long arms tiny.

Rooms are the environment files as authored (their floor is part of the picture), seen
from the open south side.
"""
import json
import math
import os
import shutil
import sys
from xml.sax.saxutils import quoteattr
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

SUPERSAMPLE = 3
ROBOT_SIZE = (192, 152)     # 2x the 96x76 CSS image well
ROOM_SIZE = (320, 200)      # 2x the 160x100 CSS card image
FILL = 0.84                 # share of the tile the robot's larger extent takes
ROOM_FILL = 0.94


def unit(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def add_studio_lights(spec):
    """Key from the camera's upper left, a dimmer fill from its right, a soft headlight."""
    wb = spec.worldbody
    for name, direction, diffuse, shadow in (
        ('rs_thumb_key', unit([-0.35, 0.75, -0.95]), 0.66, True),
        ('rs_thumb_fill', unit([-0.95, -0.25, -0.35]), 0.34, False),
        # From behind the robot: edges catch light, so a black robot still has a
        # silhouette against the dark panel.
        ('rs_thumb_rim', unit([-0.7, 0.75, -0.15]) * -1, 0.85, False),
    ):
        light = wb.add_light()
        light.name = name
        light.type = mujoco.mjtLightType.mjLIGHT_DIRECTIONAL
        light.dir = direction
        light.pos = -direction * 5.0
        light.diffuse = [diffuse] * 3
        light.specular = [0.12] * 3
        light.ambient = [0.0] * 3
        light.castshadow = shadow
    spec.visual.headlight.ambient = [0.42, 0.42, 0.43]
    spec.visual.headlight.diffuse = [0.30, 0.30, 0.30]
    spec.visual.headlight.specular = [0.05, 0.05, 0.05]
    spec.visual.headlight.active = 1


def robot_wrapper(job, work):
    """A scratch directory that looks like the robot's own folder, plus a wrapper file."""
    if work.exists():
        shutil.rmtree(work)
    work.mkdir(parents=True)
    source = Path(job['dir'])
    for item in source.iterdir():
        os.symlink(item, work / item.name)
    compiler = ''.join(f' {k}={quoteattr(str(v))}' for k, v in (job.get('compiler') or {}).items())
    wrapper = work / 'rs_thumb.xml'
    wrapper.write_text(f'<mujoco model="thumbnail">\n  <include file={quoteattr(job["entry"])}/>\n'
                       + (f'  <compiler{compiler}/>\n' if compiler else '') + '</mujoco>\n')
    return wrapper


def robot_spec(path):
    spec = mujoco.MjSpec.from_file(str(path))
    for geom in list(spec.geoms):
        if geom.type == mujoco.mjtGeom.mjGEOM_PLANE:
            spec.delete(geom)
    for light in list(spec.lights):
        spec.delete(light)
    add_studio_lights(spec)
    return spec


def room_spec(path):
    spec = mujoco.MjSpec.from_file(str(path))
    spec.visual.headlight.ambient = [0.32, 0.32, 0.33]
    spec.visual.headlight.diffuse = [0.30, 0.30, 0.30]
    return spec


def prepare(spec, width, height, home_qpos=None):
    spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, width * SUPERSAMPLE)
    spec.visual.global_.offheight = max(spec.visual.global_.offheight, height * SUPERSAMPLE)
    spec.visual.quality.shadowsize = 4096
    spec.visual.rgba.haze = [0, 0, 0, 0]
    model = spec.compile()
    data = mujoco.MjData(model)
    if model.nkey:
        mujoco.mj_resetDataKeyframe(model, data, 0)
    elif home_qpos:
        # Four robots keep their home key in the scene wrapper (robotManifests sceneSettings).
        q = np.asarray(home_qpos[:model.nq], dtype=float)
        data.qpos[:len(q)] = q
    mujoco.mj_forward(model, data)
    return model, data


DARK_FLOOR = 0.2    # luminance a robot colour is lifted to, for the picture only


def lift_dark_colours(model):
    """A black robot on a dark panel is a hole in the grid; product photography lights
    black objects up for the same reason. Lifts only colours darker than DARK_FLOOR,
    toward grey, keeping their hue. The simulation never sees this model."""
    def lift(rgba):
        r, g, b = rgba[:3]
        lum = 0.2126 * r + 0.7152 * g + 0.0722 * b
        if lum < DARK_FLOOR:
            rgba[:3] = np.clip(rgba[:3] + (DARK_FLOOR - lum), 0, 1)
    for i in range(model.nmat):
        lift(model.mat_rgba[i])
    for g in range(model.ngeom):
        if model.geom_matid[g] < 0:
            lift(model.geom_rgba[g])


def visible_bounds(model, data):
    """World AABB of what the app would draw: group < 3, not transparent, not a plane."""
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for g in range(model.ngeom):
        if model.geom_group[g] >= 3 or model.geom_rgba[g][3] == 0:
            continue
        if model.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
            continue
        center, half = model.geom_aabb[g][:3], model.geom_aabb[g][3:]
        rot = data.geom_xmat[g].reshape(3, 3)
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half + center
        world = corners @ rot.T + data.geom_xpos[g]
        lo, hi = np.minimum(lo, world.min(0)), np.maximum(hi, world.max(0))
    if not np.all(np.isfinite(lo)):
        lo, hi = data.xpos.min(0) - 0.1, data.xpos.max(0) + 0.1
    return lo, hi


def camera_frame(azimuth, elevation):
    az, el = math.radians(azimuth), math.radians(elevation)
    forward = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    right = unit(np.cross(forward, [0, 0, 1]))
    up = np.cross(right, forward)
    return forward, right, up


def segment(renderer, data, cam):
    renderer.enable_segmentation_rendering()
    renderer.update_scene(data, camera=cam)
    seg = renderer.render()
    renderer.disable_segmentation_rendering()
    return seg[:, :, 0] >= 0


def frame_camera(model, data, size, azimuth, elevation, fill, zoom=1.0):
    """Place a free camera so the model fills `fill` of the frame, centred."""
    w, h = size
    lo, hi = visible_bounds(model, data)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.azimuth, cam.elevation = azimuth, elevation
    cam.lookat[:] = (lo + hi) / 2
    radius = max(np.linalg.norm(hi - lo) / 2, 0.02)
    fovy = math.radians(model.vis.global_.fovy)
    cam.distance = radius / math.tan(fovy / 2) * 1.1
    _, right, up = camera_frame(azimuth, elevation)
    with mujoco.Renderer(model, height=h, width=w) as renderer:
        for _ in range(4):
            mask = segment(renderer, data, cam)
            ys, xs = np.nonzero(mask)
            if not len(xs):
                cam.distance *= 1.5
                continue
            x0, x1, y0, y1 = xs.min(), xs.max() + 1, ys.min(), ys.max() + 1
            current = max((x1 - x0) / w, (y1 - y0) / h)
            view_h = 2 * cam.distance * math.tan(fovy / 2)
            view_w = view_h * w / h
            cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
            cam.lookat[:] = cam.lookat + right * ((cx - w / 2) / w * view_w) - up * ((cy - h / 2) / h * view_h)
            cam.distance *= current / (fill * zoom)
    return cam


def render_rgba(model, data, cam, size):
    w, h = size
    W, H = w * SUPERSAMPLE, h * SUPERSAMPLE
    with mujoco.Renderer(model, height=H, width=W) as renderer:
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = False
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = False
        renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
        renderer.update_scene(data, camera=cam)
        rgb = renderer.render()
        mask = segment(renderer, data, cam)
    rgb = lift_shadows(rgb, mask)
    rgba = np.dstack([rgb, (mask * 255).astype(np.uint8)])
    image = Image.fromarray(rgba, 'RGBA').convert('RGBa')        # premultiplied for the resize
    return image.resize((w, h), Image.Resampling.LANCZOS).convert('RGBA')


MEAN_FLOOR = 0.34   # mean luminance below which a robot's picture is brightened


def lift_shadows(rgb, mask):
    """Brighten a dark robot (textured black: Shadow hand, Trossen) by a gamma curve
    chosen so its mean luminance reaches MEAN_FLOOR. Highlights barely move and robots
    already brighter than that are untouched, so white arms stay white."""
    if not mask.any():
        return rgb
    x = rgb.astype(np.float32) / 255.0
    lum = (0.2126 * x[..., 0] + 0.7152 * x[..., 1] + 0.0722 * x[..., 2])[mask]
    if lum.mean() >= MEAN_FLOOR:
        return rgb
    lo, hi = 0.35, 1.0                      # gamma < 1 brightens
    for _ in range(24):
        mid = (lo + hi) / 2
        if (lum ** mid).mean() < MEAN_FLOOR:
            hi = mid
        else:
            lo = mid
    return (np.clip(x ** lo, 0, 1) * 255 + 0.5).astype(np.uint8)


def dof_count(model):
    return int(sum(1 for j in range(model.njnt)
                   if model.jnt_type[j] in (mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE)))


def main():
    jobs = json.loads(Path(sys.argv[1]).read_text())
    out = Path(sys.argv[2])
    results = []
    for job in jobs['robots'] + jobs['rooms']:
        kind = 'room' if job in jobs['rooms'] else 'robot'
        try:
            if kind == 'robot':
                wrapper = robot_wrapper(job, Path(sys.argv[1]).parent / 'work' / Path(job['file']).stem)
                spec, size, fill = robot_spec(wrapper), ROBOT_SIZE, FILL
            else:
                spec, size, fill = room_spec(job['path']), ROOM_SIZE, ROOM_FILL
            model, data = prepare(spec, *size, job.get('homeQpos'))
            if kind == 'robot':
                lift_dark_colours(model)
            view = job.get('view', {})
            cam = frame_camera(model, data, size, view.get('azimuth', 135 if kind == 'robot' else 90),
                               view.get('elevation', -20 if kind == 'robot' else -36), fill, view.get('zoom', 1.0))
            image = render_rgba(model, data, cam, size)
            target = out / job['file']
            target.parent.mkdir(parents=True, exist_ok=True)
            image.save(target, 'WEBP', quality=82, method=6)
            results.append({'id': job['id'], 'kind': kind, 'ok': True, 'file': job['file'],
                            'bytes': target.stat().st_size, 'dof': dof_count(model)})
            print(f"ok    {kind:5} {job['id']}  {target.stat().st_size // 1024} KB", flush=True)
        except Exception as error:   # one robot failing must not lose the other 69
            results.append({'id': job['id'], 'kind': kind, 'ok': False, 'error': str(error)})
            print(f"FAIL  {kind:5} {job['id']}: {error}", flush=True)
    (Path(sys.argv[1]).parent / 'results.json').write_text(json.dumps(results, indent=2))
    contact_sheet(out, results, Path(sys.argv[1]).parent / 'contact-sheet.png')


def contact_sheet(out, results, target, columns=10):
    """Every thumbnail on the picker's own panel colour, for review by eye."""
    from PIL import ImageDraw
    panel, well = (28, 28, 34), (36, 36, 44)
    robots = [r for r in results if r['ok'] and r['kind'] == 'robot']
    rooms = [r for r in results if r['ok'] and r['kind'] == 'room']
    cw, ch = ROBOT_SIZE[0] + 12, ROBOT_SIZE[1] + 30
    rows = math.ceil(len(robots) / columns) if robots else 0
    room_h = ROOM_SIZE[1] + 30 if rooms else 0
    sheet = Image.new('RGB', (max(columns * cw, len(rooms) * (ROOM_SIZE[0] + 12)) + 12, rows * ch + room_h + 12), panel)
    draw = ImageDraw.Draw(sheet)
    for i, r in enumerate(robots):
        x, y = 12 + (i % columns) * cw, 12 + (i // columns) * ch
        draw.rounded_rectangle([x, y, x + ROBOT_SIZE[0], y + ROBOT_SIZE[1]], 14, fill=well)
        im = Image.open(out / r['file'])
        sheet.paste(im, (x, y), im)
        draw.text((x + 2, y + ROBOT_SIZE[1] + 4), r['id'][:30], fill=(150, 150, 160))
    for i, r in enumerate(rooms):
        x, y = 12 + i * (ROOM_SIZE[0] + 12), 12 + rows * ch
        draw.rounded_rectangle([x, y, x + ROOM_SIZE[0], y + ROOM_SIZE[1]], 14, fill=well)
        im = Image.open(out / r['file'])
        sheet.paste(im, (x, y), im)
        draw.text((x + 2, y + ROOM_SIZE[1] + 4), r['id'], fill=(150, 150, 160))
    sheet.save(target)


if __name__ == '__main__':
    main()
