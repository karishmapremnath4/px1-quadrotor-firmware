"""Re-fly the planned route and render it to a GIF, with the A* path drawn in."""
import sys, os, ctypes
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
from PIL import Image
from fly import Sim, lib, MODE

F = lambda v: ctypes.c_float(float(v))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(ROOT)

START, GOAL = (-3.0, -1.0, 1.2), (3.0, 3.0, 1.2)

# --- draw the planned waypoints into the scene as small markers ---
src = open("sim/quadrotor_wall.xml").read()

lib.px1_map_reset()
lib.px1_map_add_box(F(-0.25), F(-6.0), F(0), F(0.25), F(0.5), F(3.0), F(0.25))
lib.px1_map_add_box(F(-0.25), F( 1.5), F(0), F(0.25), F(6.0), F(3.0), F(0.25))
pts = (ctypes.c_float*(3*128))(); cnt = ctypes.c_int(); ln = ctypes.c_float()
exp = ctypes.c_uint(); gen = ctypes.c_uint()
st = lib.px1_plan(F(START[0]),F(START[1]),F(START[2]),F(GOAL[0]),F(GOAL[1]),F(GOAL[2]),
                  ctypes.c_int(1), pts, ctypes.c_int(128), ctypes.byref(cnt),
                  ctypes.byref(ln), ctypes.byref(exp), ctypes.byref(gen))
assert st == 0, st
P = np.array(pts[:3*cnt.value]).reshape(-1,3)

marks = "".join(
    f'    <site name="wp{i}" pos="{w[0]:.3f} {w[1]:.3f} {w[2]:.3f}" size="0.06" '
    f'rgba="0.95 0.45 0.08 0.85"/>\n' for i, w in enumerate(P))
open("sim/quadrotor_render.xml","w").write(src.replace("  </worldbody>", marks + "  </worldbody>"))

# --- fly it, capturing frames ---
s = Sim("sim/quadrotor_render.xml")
s.d.qpos[:3] = [START[0], START[1], 0.12]
mujoco.mj_forward(s.m, s.d); lib.px1_reset(); s.tick()
lib.px1_waypoint(F(START[0]), F(START[1]), F(1.2), F(0)); lib.px1_arm()

r = mujoco.Renderer(s.m, 600, 900)
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
# Look down steeply from well back: the walls are 3 m tall and block a low
# camera, and the airframe is only 0.22 m across so it needs the whole scene
# in frame to read as a flight rather than a dot.
cam.distance, cam.elevation, cam.azimuth = 15.0, -52.0, 125.0

frames, trail = [], []
tick_count = [0]
EVERY = 40                                   # capture every 40 ms -> 25 fps

def step_and_capture():
    o, _ = s.tick()
    tick_count[0] += 1
    if tick_count[0] % EVERY == 0:
        p = s.pos
        trail.append(p.copy())
        cam.lookat[:] = [p[0], p[1], max(0.8, p[2])]
        r.update_scene(s.d, cam)
        frames.append(Image.fromarray(r.render()))
    return o

for _ in range(5000):                        # take off and settle
    step_and_capture()
for i, w in enumerate(P[1:], 1):
    lib.px1_waypoint(F(w[0]), F(w[1]), F(w[2]), F(0))
    for _ in range(20000):
        step_and_capture()
        if np.linalg.norm(s.pos - w) < 0.12: break
lib.px1_land()
for _ in range(8000):
    o = step_and_capture()
    if int(o[4]) == 0 and tick_count[0] > 100: break

print(f"  flew {s.t:.1f} s, captured {len(frames)} frames")
frames[0].save("results/flight_wall.gif", save_all=True, append_images=frames[1:],
               duration=40, loop=0, optimize=True)
print(f"  wrote results/flight_wall.gif  ({os.path.getsize('results/flight_wall.gif')/1e6:.1f} MB)")

# a contact sheet of six moments
idx = np.linspace(0, len(frames)-1, 6).astype(int)
W,H = frames[0].size
sheet = Image.new("RGB", (W*3, H*2), "white")
for n,i in enumerate(idx): sheet.paste(frames[i], ((n%3)*W, (n//3)*H))
sheet.save("results/flight_keyframes.png")
print("  wrote results/flight_keyframes.png")
