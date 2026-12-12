"""Render a scene XML with native MuJoCo from a named camera, to a PNG.

    tools/physics/.venv/bin/python tools/render/native_render.py <scene.xml> <camera> <out.png> [w h]

Used by tools/render/parity.mjs as the reference image.
"""
import sys

import mujoco
from PIL import Image

xml_path, camera, out = sys.argv[1], sys.argv[2], sys.argv[3]
w, h = (int(sys.argv[4]), int(sys.argv[5])) if len(sys.argv) > 5 else (320, 240)
model = mujoco.MjModel.from_xml_path(xml_path)
data = mujoco.MjData(model)
mujoco.mj_forward(model, data)
with mujoco.Renderer(model, height=h, width=w) as renderer:
    renderer.update_scene(data, camera=camera)
    Image.fromarray(renderer.render()).save(out)
print(f"{out} {w}x{h} mujoco {mujoco.__version__}")
