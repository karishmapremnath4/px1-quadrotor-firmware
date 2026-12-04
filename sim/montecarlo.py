"""Randomised hover trials: how often does it hold, and how badly does it miss?

WHY THIS EXISTS

  Every other number in this project comes from one run of one scenario with
  one set of parameters. A single clean figure says nothing about whether the
  controller holds when the vehicle is not the one it was tuned for.

  So the same hover is flown many times with the things that are never known
  exactly on a real aircraft drawn at random each time:

    mass            +-10 percent, for a battery swap or an added payload
    position sensor VIO or optical flow, each with its own rate, lag and noise
    IMU             noise, 16 bit quantisation, turn on bias, and scheduler
                    jitter up to 200 us
    start point     up to 15 cm off the setpoint in each axis
    wind            a steady horizontal push plus gusts, up to 1.5 N against
                    a 7.8 N vehicle, so about 19 percent of weight sideways,
                    which needs roughly 11 degrees of lean to hold against

  The result is a distribution rather than a number, and the number worth
  quoting is a percentile, not a best case.

Usage:  .venv/bin/python sim/montecarlo.py [runs]
"""
import ctypes
import os
import sys

import mujoco
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fly import Sim, lib, Imu, PosSensor          # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.chdir(ROOT)
F = lambda v: ctypes.c_float(float(v))            # noqa: E731

TARGET = np.array([0.0, 0.0, 1.2])
SECS = 10.0
SETTLE_FROM = 6.0          # judge the hold only after it has settled
PASS_CM = 10.0             # a hold inside 10 cm radial is "held"


def trial(seed):
    rng = np.random.default_rng(seed)
    s = Sim()

    # Mass the controller was not tuned for.
    mass_scale = float(1.0 + rng.uniform(-0.10, 0.10))
    s.m.body_mass[:] = s.m.body_mass * mass_scale

    preset = str(rng.choice(["vio", "optical_flow"]))
    imu = Imu(noise=True, quant=True, bias=True,
              jitter_us=float(rng.uniform(0.0, 200.0)))
    pos = PosSensor(preset=preset)
    kw = dict(imu=imu, pos_sensor=pos)

    # Start somewhere other than the setpoint.
    s.reset(z=1.2 + float(rng.uniform(-0.15, 0.15)))
    s.d.qpos[0] = float(rng.uniform(-0.15, 0.15))
    s.d.qpos[1] = float(rng.uniform(-0.15, 0.15))

    # Wind, as a force on the airframe. A steady component with gusts on
    # top, because a controller that rejects a constant push may still be
    # thrown by the change.
    body = mujoco.mj_name2id(s.m, mujoco.mjtObj.mjOBJ_BODY, "frame")
    heading = float(rng.uniform(0.0, 2.0 * np.pi))
    steady = float(rng.uniform(0.0, 1.0))
    gust_amp = float(rng.uniform(0.0, 0.5))
    gust_hz = float(rng.uniform(0.2, 1.5))

    s.tick(**kw)
    lib.px1_waypoint(F(TARGET[0]), F(TARGET[1]), F(TARGET[2]), F(0))
    lib.px1_arm()

    err = []
    n = int(SECS * 1000)
    start = int(SETTLE_FROM * 1000)
    for k in range(n):
        f = steady + gust_amp * np.sin(2.0 * np.pi * gust_hz * s.t)
        s.d.xfrc_applied[body, 0] = f * np.cos(heading)
        s.d.xfrc_applied[body, 1] = f * np.sin(heading)
        s.tick(**kw)
        if k >= start:
            err.append(np.linalg.norm(s.pos - TARGET))
    e = np.array(err)
    return dict(seed=seed, mass=mass_scale, preset=preset,
                wind_n=steady + gust_amp,
                rms_cm=float(np.sqrt((e ** 2).mean()) * 100.0),
                max_cm=float(e.max() * 100.0),
                lost=bool(not np.isfinite(e).all() or e.max() > 2.0))


def main():
    runs = int(sys.argv[1]) if len(sys.argv) > 1 else 200
    out = []
    for i in range(runs):
        out.append(trial(20261204 + i))
        if (i + 1) % 25 == 0:
            print(f"  {i+1}/{runs}", file=sys.stderr, flush=True)

    rms = np.array([r["rms_cm"] for r in out])
    mx = np.array([r["max_cm"] for r in out])
    lost = sum(r["lost"] for r in out)
    held = int((mx <= PASS_CM).sum())

    print(f"\n{runs} randomised hover trials: mass +-10%, VIO or optical "
          f"flow, IMU noise, quantisation, bias, up to 200 us of jitter, "
          f"and wind to 1.5 N\n")
    print(f"  held within {PASS_CM:.0f} cm      {held}/{runs}  "
          f"({100.0*held/runs:.1f}%)")
    print(f"  lost control            {lost}/{runs}\n")
    print(f"  radial error, RMS over the settled window")
    for p in (50, 90, 95, 99):
        print(f"    p{p:<3d} {np.percentile(rms, p):7.2f} cm")
    print(f"    worst {rms.max():6.2f} cm\n")
    print(f"  radial error, worst instant in a run")
    for p in (50, 90, 95, 99):
        print(f"    p{p:<3d} {np.percentile(mx, p):7.2f} cm")
    print(f"    worst {mx.max():6.2f} cm\n")

    wind = np.array([r["wind_n"] for r in out])
    print(f"  by wind load")
    for lo, hi in ((0.0, 0.5), (0.5, 1.0), (1.0, 1.6)):
        sel = (wind >= lo) & (wind < hi)
        if sel.any():
            print(f"    {lo:.1f} to {hi:.1f} N  {sel.sum():3d} runs, "
                  f"median {np.median(rms[sel]):5.2f} cm, "
                  f"worst {rms[sel].max():5.2f} cm")
    print()

    for name in ("vio", "optical_flow"):
        sel = [r for r in out if r["preset"] == name]
        if sel:
            a = np.array([r["rms_cm"] for r in sel])
            print(f"  {name:<14s} {len(sel):3d} runs, "
                  f"median {np.median(a):5.2f} cm, worst {a.max():5.2f} cm")

    np.save("results/montecarlo_rms_cm.npy", rms)
    np.save("results/montecarlo_max_cm.npy", mx)
    print("\n  wrote results/montecarlo_rms_cm.npy and montecarlo_max_cm.npy")


if __name__ == "__main__":
    main()
