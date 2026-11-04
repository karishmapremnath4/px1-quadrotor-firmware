"""Render the quadrotor from several angles."""
import mujoco, numpy as np
from PIL import Image

m = mujoco.MjModel.from_xml_path("sim/quadrotor.xml")
d = mujoco.MjData(m)
d.qpos[2] = 1.4                      # lift it to hover height for the shots
mujoco.mj_forward(m, d)

r   = mujoco.Renderer(m, 480, 640)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE

shots = []
for az, el, dist, look, tag in [
        (135, -18, 0.55, [0,0,1.40], "three-quarter"),
        ( 90, -89, 0.50, [0,0,1.40], "top (X layout)"),
        (180,  -4, 0.50, [0,0,1.40], "side"),
        (140, -22, 5.00, [1.5,1.0,0.7], "scene + landing pad")]:
    cam.azimuth, cam.elevation, cam.distance = az, el, dist
    cam.lookat[:] = look
    r.update_scene(d, cam)
    shots.append((tag, r.render()))

W, H = 640, 480
sheet = Image.new("RGB", (W*2, H*2), "white")
for i,(tag,px) in enumerate(shots):
    sheet.paste(Image.fromarray(px), ((i%2)*W, (i//2)*H)); print(" ", tag)
sheet.save("results/model_views.png")

# onboard FPV camera
rc = mujoco.Renderer(m, 120, 160)
rc.update_scene(d, camera="fpv")
Image.fromarray(rc.render()).resize((640,480), Image.NEAREST).save("results/fpv.png")
print("wrote results/model_views.png and results/fpv.png")
