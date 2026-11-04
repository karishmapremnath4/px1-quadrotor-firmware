"""Closed-loop frequency response of the position loop.

Drives a sinusoidal position setpoint and measures the amplitude ratio and
phase shift of the response. Gives the real bandwidth and resonant peak
instead of inferring them from the gains, and lets the lag an estimator may
spend be budgeted from data.
"""
import os, sys, ctypes
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from fly import Sim, lib, Imu, PosSensor
F = lambda v: ctypes.c_float(float(v))
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); os.chdir(ROOT)

def response(f_hz, amp=0.30, cycles=6, mode=0, preset=None, seed=3):
    """Returns (amplitude ratio, phase lag in degrees)."""
    np.random.seed(seed)
    imu = Imu(noise=True, quant=True, jitter_us=50, bias=True); imu.reset()
    ps  = PosSensor(preset) if preset else None
    kw  = dict(imu=imu, pos_sensor=ps) if ps else dict(imu=imu)
    s = Sim(); lib.px1_set_estimator(mode)
    s.tick(**kw); lib.px1_waypoint(F(0),F(0),F(1.2),F(0)); lib.px1_arm()
    for _ in range(8000): s.tick(**kw)

    T = cycles / f_hz
    n = int(T*1000)
    t0 = s.t
    u = np.empty(n); y = np.empty(n)
    for k in range(n):
        tt = s.t - t0
        sp = amp*np.sin(2*np.pi*f_hz*tt)
        lib.px1_waypoint(F(sp), F(0), F(1.2), F(0))
        o,_ = s.tick(**kw)
        u[k] = sp; y[k] = s.pos[0]
        if s.pos[2] < 0.3: return np.nan, np.nan
    # discard the first cycle, then correlate against the reference
    skip = int(1000/f_hz)
    u = u[skip:]; y = y[skip:]
    tt = np.arange(len(u))/1000.0
    c = np.cos(2*np.pi*f_hz*tt); sn = np.sin(2*np.pi*f_hz*tt)
    ys = 2*np.mean(y*sn); yc = 2*np.mean(y*c)
    mag = np.hypot(ys, yc)/amp
    ph  = np.degrees(np.arctan2(-yc, ys))
    return mag, ph

if __name__ == "__main__":
    lib.px1_set_estimator.argtypes=[ctypes.c_int]
    freqs = [0.05,0.08,0.12,0.18,0.25,0.35,0.5,0.7,1.0,1.4]
    print("  closed-loop position response, raw measurements, perfect sensor\n")
    print(f"  {'f (Hz)':>7} {'w (rad/s)':>10} {'gain':>8} {'dB':>7} {'phase':>8}")
    rows=[]
    for f in freqs:
        m,p = response(f)
        rows.append((f,m,p))
        print(f"  {f:7.2f} {2*np.pi*f:10.2f} {m:8.3f} {20*np.log10(m) if m>0 else -99:7.1f} {p:7.1f}d")
    # -3 dB bandwidth and the frequency where phase hits -180
    arr=np.array([(r[0],r[1],r[2]) for r in rows if np.isfinite(r[1])])
    f3=None
    for i in range(1,len(arr)):
        if arr[i-1,1]>=0.707>arr[i,1]:
            f3 = np.interp(0.707, [arr[i,1],arr[i-1,1]], [arr[i,0],arr[i-1,0]]); break
    peak = arr[np.argmax(arr[:,1])]
    print(f"\n  -3 dB bandwidth      {f3:.2f} Hz  ({2*np.pi*f3:.2f} rad/s)" if f3 else "\n  -3 dB bandwidth: beyond sweep")
    print(f"  resonant peak        {peak[1]:.2f} ({20*np.log10(peak[1]):+.1f} dB) at {peak[0]:.2f} Hz")
    # how much extra delay drives phase to -180 at the -3 dB point
    if f3:
        ph3 = np.interp(f3, arr[:,0], arr[:,2])
        margin_deg = 180 + ph3
        tau = np.radians(margin_deg)/(2*np.pi*f3)
        print(f"  phase at bandwidth   {ph3:.0f} deg  -> {margin_deg:.0f} deg of margin")
        print(f"  extra delay that consumes it: {tau*1000:.0f} ms")
