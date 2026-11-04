"""Studio renders of the detailed airframe."""
import os, sys, numpy as np, mujoco
from PIL import Image
ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(ROOT)

m = mujoco.MjModel.from_xml_path("sim/quadrotor_render.xml")
d = mujoco.MjData(m)
d.qpos[2] = 1.3
# spin the blades a little so they read as propellers, not plates
for j,a in enumerate((0.0, 0.8, 1.6, 2.4)):
    adr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"s{j+1}")]
    d.qpos[adr] = a
mujoco.mj_forward(m, d)

r = mujoco.Renderer(m, 900, 1200)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE

VIEWS = [
  ("three-quarter",  135, -22, 0.62),
  ("front",          180,  -8, 0.55),
  ("top (X layout)",  90, -88, 0.52),
  ("underside",      135,  58, 0.60),
  ("detail: nose",   165, -14, 0.26),
  ("detail: rotor",   45, -26, 0.24),
]
shots=[]
for name, az, el, dist in VIEWS:
    cam.azimuth, cam.elevation, cam.distance = az, el, dist
    cam.lookat[:] = [0.045, 0, 1.30] if "nose" in name else (
                    [-0.080, -0.080, 1.31] if "rotor" in name else [0, 0, 1.30])
    r.update_scene(d, cam)
    shots.append((name, Image.fromarray(r.render())))
    print(f"  {name}")

W,H = shots[0][1].size
sheet = Image.new("RGB", (W*3, H*2), "white")
for i,(n,im) in enumerate(shots): sheet.paste(im, ((i%3)*W, (i//3)*H))
sheet = sheet.resize((W*3//2, H), Image.LANCZOS)
sheet.save("results/hifi_views.png")
shots[0][1].save("results/hifi_hero.png")
print(f"  wrote results/hifi_views.png and results/hifi_hero.png")
