"""Studio hero shot of the airframe.

The model already carries everything needed for a good render: a 1920x1280
offscreen buffer, 4096 shadow maps, 8x anti-aliasing, and a key light that
casts. render_hifi.py asked for none of it, which is why its output looks
flat and ungrounded.

This asks for all of it, and frames the aircraft rather than cropping it.
"""
import os
import sys

import mujoco
import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(ROOT)

W, H = 1920, 1280
m = mujoco.MjModel.from_xml_path("sim/quadrotor_render.xml")
d = mujoco.MjData(m)
d.qpos[2] = 1.30

# Stagger the blades so they read as propellers rather than plates.
for j, a in enumerate((0.0, 0.8, 1.6, 2.4)):
    adr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"s{j+1}")]
    d.qpos[adr] = a
mujoco.mj_forward(m, d)

r = mujoco.Renderer(m, H, W)
cam = mujoco.MjvCamera()
cam.type = mujoco.mjtCamera.mjCAMERA_FREE


def shot(az, el, dist, lookat):
    cam.azimuth, cam.elevation, cam.distance = az, el, dist
    cam.lookat[:] = lookat
    r.update_scene(d, cam)
    # Everything the model was configured for and the old script never asked
    # for. The shadow is what puts the aircraft on the ground instead of
    # floating it against a backdrop.
    r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 1
    r.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 1
    r.scene.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 1
    return Image.fromarray(r.render())


hero = shot(138, -16, 0.70, [0, 0, 1.28])
hero.save("results/hero.png")
print(f"  results/hero.png   {hero.size[0]}x{hero.size[1]}")

VIEWS = [
    ("three quarter", 138, -16, 0.70, [0, 0, 1.28]),
    ("low front",     182, -4,  0.60, [0, 0, 1.29]),
    ("plan, X layout", 90, -87, 0.58, [0, 0, 1.30]),
    ("rotor detail",   48, -24, 0.26, [-0.080, -0.080, 1.31]),
]
tiles = [shot(az, el, dist, la) for _, az, el, dist, la in VIEWS]
tw, th = tiles[0].size
sheet = Image.new("RGB", (tw * 2, th * 2), "white")
for i, im in enumerate(tiles):
    sheet.paste(im, ((i % 2) * tw, (i // 2) * th))
sheet.resize((tw, th), Image.LANCZOS).save("results/hero_views.png")
print(f"  results/hero_views.png")
