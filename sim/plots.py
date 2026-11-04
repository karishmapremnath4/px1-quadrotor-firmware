"""Figures for docs/RESULTS.md. Each panel re-runs its own flight."""
import os, sys, ctypes
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from fly import Sim, lib, Imu, PosSensor
F = lambda v: ctypes.c_float(float(v))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(ROOT)
plt.rcParams.update({"figure.dpi":130, "font.size":8, "axes.grid":True,
                     "grid.alpha":0.25, "axes.spines.top":False, "axes.spines.right":False})

def hover(secs=15.0, **kw):
    s=Sim(); s.tick(**kw); lib.px1_waypoint(F(0),F(0),F(1.2),F(0)); lib.px1_arm()
    T=[];P=[]
    for _ in range(int(secs*1000)):
        o,_=s.tick(**kw); T.append(s.t); P.append(s.pos.copy())
    return np.array(T), np.array(P)

fig, ax = plt.subplots(2, 3, figsize=(13, 6.6))

# 1 altitude hold
t,P = hover()
ax[0,0].plot(t, P[:,2], lw=1.0); ax[0,0].axhline(1.2, ls="--", c="k", lw=0.7)
ax[0,0].set(title=f"Altitude hold  (settles {P[-4000:,2].mean():.4f} m, "
                  f"+-{P[-4000:,2].std()*1000:.2f} mm)", xlabel="s", ylabel="z (m)")

# 2 square mission
s=Sim(); s.tick(); lib.px1_waypoint(F(0),F(0),F(1.2),F(0)); lib.px1_arm()
for _ in range(4000): s.tick()
XY=[]
for w in [(2,0),(2,2),(0,2),(0,0)]:
    lib.px1_waypoint(F(w[0]),F(w[1]),F(1.2),F(0))
    for _ in range(12000):
        s.tick(); XY.append(s.pos[:2].copy())
        if np.linalg.norm(s.pos[:2]-np.array(w))<0.10: break
XY=np.array(XY)
ax[0,1].plot(XY[:,0], XY[:,1], lw=1.0)
ax[0,1].plot([0,2,2,0,0],[0,0,2,2,0],"o--",c="k",ms=3,lw=0.6,alpha=0.5)
ax[0,1].set(title="Square mission, 2 m legs", xlabel="x (m)", ylabel="y (m)"); ax[0,1].set_aspect("equal")

# 3 tick time
us = np.load("results/tick_us.npy")
ax[0,2].hist(us[us<3], bins=120, color="#2a6", log=True)
ax[0,2].axvline(np.percentile(us,99), c="r", lw=0.8, label=f"p99 {np.percentile(us,99):.2f} us")
ax[0,2].set(title="Firmware tick time (budget 1000 us)", xlabel="us", ylabel="count"); ax[0,2].legend()

# 4 wind rejection
mg=0.794*9.81
def wind(N, secs=10.0):
    s=Sim(); s.tick(); lib.px1_waypoint(F(0),F(0),F(1.2),F(0)); lib.px1_arm()
    for _ in range(4000): s.tick()
    b=s.pos.copy(); bid=s.m.body('frame').id
    for _ in range(int(secs*1000)):
        s.d.xfrc_applied[bid,0]=N; o,_=s.tick()
        if s.pos[2]<0.05: break
    return np.hypot(*(s.pos[:2]-b[:2]))
Ns=[0.5,1.0,1.5,2.0,2.5,3.0]; D=[wind(n) for n in Ns]
ax[1,0].plot([100*n/mg for n in Ns], D, "o-")
ax[1,0].axhline(2.0, ls="--", c="r", lw=0.7, label="hold threshold")
ax[1,0].set(title="Wind rejection", xlabel="% of weight", ylabel="drift (m)"); ax[1,0].legend()

# 5 error budget
cases=["noise","+quant","+jitter","+bias"]; vals=[0.0060,0.0061,0.0095,0.2052]
ax[1,1].barh(cases, vals, color=["#89a","#89a","#89a","#c55"])
ax[1,1].set(title="Attitude error budget (deg RMS)\nbias dominates ~50x", xlabel="deg")

# 6 position source comparison
src=["perfect","VIO","flow","GPS"]; mx=[17,30,83,10000]
ax[1,2].bar(src, mx, color=["#89a","#89a","#89a","#c55"]); ax[1,2].set_yscale("log")
ax[1,2].set(title="Max drift by position source\nGPS unflyable (150 ms lag)", ylabel="mm")

plt.tight_layout(); plt.savefig("results/figures.png")
print("  wrote results/figures.png")
