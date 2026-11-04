"""Render the planned obstacle mission.

Physics run on the rigid, validated model. A second model instance - identical
but with the rotors on hinges - is driven kinematically from the free-joint
state and the commanded thrust, purely to draw spinning blades. The dynamics
are therefore exactly the ones every measured result came from.
"""
import os, sys, ctypes
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, mujoco
from PIL import Image
from fly import Sim, lib
F = lambda v: ctypes.c_float(float(v))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(ROOT)

START, GOAL = (-3.0, -1.0, 1.2), (3.0, 3.0, 1.2)
lib.px1_map_reset()
lib.px1_map_add_box(F(-0.25), F(-6.0), F(0), F(0.25), F(0.5), F(3.0), F(0.25))
lib.px1_map_add_box(F(-0.25), F( 1.5), F(0), F(0.25), F(6.0), F(3.0), F(0.25))
pts=(ctypes.c_float*(3*128))(); cnt=ctypes.c_int(); ln=ctypes.c_float()
exp=ctypes.c_uint(); gen=ctypes.c_uint()
st=lib.px1_plan(F(START[0]),F(START[1]),F(START[2]),F(GOAL[0]),F(GOAL[1]),F(GOAL[2]),
                ctypes.c_int(1),pts,ctypes.c_int(128),ctypes.byref(cnt),
                ctypes.byref(ln),ctypes.byref(exp),ctypes.byref(gen))
assert st==0, st
P=np.array(pts[:3*cnt.value]).reshape(-1,3)
print(f"  plan: {cnt.value} waypoints, {ln.value:.2f} m")

s = Sim("sim/quadrotor_hifi_wall.xml")                 # physics: rigid, validated
rm = mujoco.MjModel.from_xml_path("sim/quadrotor_render_wall.xml")  # visuals only
rd = mujoco.MjData(rm)
spin_adr = [rm.jnt_qposadr[mujoco.mj_name2id(rm, mujoco.mjtObj.mjOBJ_JOINT, f"s{i}")] for i in (1,2,3,4)]
angle = np.zeros(4)

s.d.qpos[:3] = [START[0], START[1], 0.12]; mujoco.mj_forward(s.m, s.d)
lib.px1_reset(); s.tick()
lib.px1_waypoint(F(START[0]), F(START[1]), F(1.2), F(0)); lib.px1_arm()

r = mujoco.Renderer(rm, 640, 960)
# the rangefinder beam is drawn by default and reads as a stray yellow line
scn = mujoco.MjvOption()
scn.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = False
cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
# close enough that a 0.22 m airframe actually reads; the camera trails the
# direction of travel so the route is still legible behind it
cam.distance, cam.elevation = 2.3, -14.0
last_az = [118.0]
frames=[]; n=[0]
SIGN=np.array([ 1,-1,-1, 1])      # CCW, CW, CW, CCW

def step():
    o,_ = s.tick(); n[0]+=1
    angle[:] += SIGN * (18.0 + 55.0*np.sqrt(np.maximum(o[:4],0)/2.0)) * 0.001
    if n[0] % 40 == 0:
        rd.qpos[:7] = s.d.qpos[:7]
        for a,adr in zip(angle, spin_adr): rd.qpos[adr] = a
        mujoco.mj_forward(rm, rd)
        p = s.pos
        cam.lookat[:] = [p[0], p[1], p[2]]
        v = s.sens("vel")[:2]
        if np.linalg.norm(v) > 0.15:                     # trail the motion
            tgt = np.degrees(np.arctan2(v[1], v[0])) + 180.0
            d_az = (tgt - last_az[0] + 180) % 360 - 180
            last_az[0] += 0.04 * d_az
        cam.azimuth = last_az[0]
        r.update_scene(rd, cam, scn)
        frames.append(Image.fromarray(r.render()))
    return o

for _ in range(5000): step()
for w in P[1:]:
    lib.px1_waypoint(F(w[0]), F(w[1]), F(w[2]), F(0))
    for _ in range(20000):
        step()
        if np.linalg.norm(s.pos - w) < 0.12: break
lib.px1_land()
for _ in range(9000):
    o = step()
    if int(o[4]) == 0 and n[0] > 100: break

print(f"  flew {s.t:.1f} s, {len(frames)} frames")
small = [f.resize((480,320), Image.LANCZOS) for f in frames]
small[0].save("results/mission.gif", save_all=True, append_images=small[1:],
              duration=40, loop=0, optimize=True)
print(f"  results/mission.gif  {os.path.getsize('results/mission.gif')/1e6:.1f} MB")
idx=np.linspace(0,len(frames)-1,6).astype(int)
W,H=frames[0].size
sheet=Image.new("RGB",(W*3,H*2),"white")
for k,i in enumerate(idx): sheet.paste(frames[i], ((k%3)*W,(k//3)*H))
sheet.resize((W*3//2,H),Image.LANCZOS).save("results/mission_keyframes.png")
print("  results/mission_keyframes.png")
