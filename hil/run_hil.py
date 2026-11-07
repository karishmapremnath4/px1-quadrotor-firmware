"""Fly the MuJoCo model with the firmware running on the other side of a link.

Identical to sim/fly.py except that px1_tick is not a function call into a
shared library - it is a framed request over a pipe (loopback) or a UART
(real board). Same firmware, same physics, link in the path.

    python3 hil/run_hil.py                      # loopback, no hardware
    python3 hil/run_hil.py --port /dev/cu.usbmodem1234   # real board
"""
import os, sys, argparse
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sim"))
import numpy as np, mujoco
from hil_host import Link
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(ROOT)

ap = argparse.ArgumentParser()
ap.add_argument("--port", default=None, help="serial port; omit for loopback")
ap.add_argument("--secs", type=float, default=12.0)
ap.add_argument("--exe", default="build/hil_loopback")
a = ap.parse_args()

m = mujoco.MjModel.from_xml_path("sim/quadrotor.xml")
d = mujoco.MjData(m)
d.qpos[2] = 0.12
mujoco.mj_forward(m, d)
adr = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SENSOR, i):
       (m.sensor_adr[i], m.sensor_dim[i]) for i in range(m.nsensor)}
def sens(n):
    i, k = adr[n]; return np.array(d.sensordata[i:i+k])

link = Link(port=a.port) if a.port else Link(exe=a.exe)
print(f"  link: {'serial ' + a.port if a.port else 'loopback subprocess'}")

cycles = []; traj = []; faults = 0
n = int(a.secs * 1000)
for k in range(n):
    agl = float(sens("agl")[0]); agl = agl if agl >= 0 else 99.0
    frame = dict(gyro=tuple(sens("gyro")), accel=tuple(sens("accel")),
                 mag=tuple(sens("mag")), agl=agl,
                 pos=tuple(sens("pos")), vel=tuple(sens("vel")),
                 lag_ms=0.0, sigma_m=0.0001, sigma_v=0.0001,
                 pos_valid=True)
    r = link.exchange(frame)
    faults |= r["faults"]
    cycles.append(r["cycles"])
    for i in range(4): d.ctrl[i] = r["thrust"][i]
    for _ in range(2): mujoco.mj_step(m, d)
    traj.append(d.qpos[:3].copy())
link.close()

T = np.array(traj)
print(f"  flew {a.secs:.1f} s, {n} frames, faults = {faults}")
print(f"  altitude settled {T[-4000:,2].mean():.4f} m  +-{T[-4000:,2].std()*1000:.2f} mm")
print(f"  horizontal drift {np.hypot(T[-1,0], T[-1,1])*1000:.1f} mm")
if a.port:
    c = np.array(cycles, dtype=np.int64)
    print(f"  cycles/tick: p50 {np.percentile(c,50):.0f}  p99 {np.percentile(c,99):.0f}  max {c.max()}")
else:
    print("  (cycle figures are meaningless on loopback - host nanoseconds, not chip cycles)")
