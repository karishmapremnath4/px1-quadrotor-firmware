"""Host harness: drive the PX-1 firmware against the MuJoCo model at 1 kHz.

MuJoCo steps at 0.5 ms, the firmware ticks at 1 ms, so two physics steps run
per control tick - the same relationship a real flight controller has with the
world. Nothing here is firmware; this file only moves numbers across the
C ABI boundary.
"""
import ctypes, os, time
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)

# ---------------------------------------------------------------- firmware
lib = ctypes.CDLL(os.path.join(ROOT, "firmware", "libpx1.dylib"))
F32 = ctypes.POINTER(ctypes.c_float)
lib.px1_tick.argtypes     = [F32, F32]
lib.px1_waypoint.argtypes = [ctypes.c_float]*4
lib.px1_map_add_box.argtypes = [ctypes.c_float]*7
lib.px1_map_occupied.restype = ctypes.c_uint
lib.px1_plan.argtypes = [ctypes.c_float]*6 + [ctypes.c_int, F32, ctypes.c_int,
                          ctypes.POINTER(ctypes.c_int), F32,
                          ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint)]
lib.px1_plan.restype = ctypes.c_int

MODE = {0:"DISARMED",1:"TAKEOFF",2:"HOVER",3:"MISSION",4:"LAND",5:"FAILSAFE"}
FAULT = {1:"TILT",2:"IMU",4:"ALT",8:"SAT",16:"DEADLINE"}

def fault_str(bits):
    bits = int(bits)
    if not bits: return "-"
    return "|".join(n for b,n in FAULT.items() if bits & b)

# ---------------------------------------------------------------- model
class Sim:
    def __init__(self, xml="sim/quadrotor.xml"):
        self.m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, xml))
        self.d = mujoco.MjData(self.m)
        self.sub = self.m.opt.timestep          # 0.5 ms
        self.dt  = 1.0 / 1000.0                 # firmware tick
        self.n_sub = int(round(self.dt / self.sub))
        assert abs(self.n_sub * self.sub - self.dt) < 1e-12, "tick must be a whole number of physics steps"
        self.adr = {}
        for i in range(self.m.nsensor):
            name = mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_SENSOR, i)
            self.adr[name] = (self.m.sensor_adr[i], self.m.sensor_dim[i])
        self.inbuf  = (ctypes.c_float * 20)()
        self.outbuf = (ctypes.c_float * 38)()
        self.reset()

    def reset(self, z=0.12):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[2] = z
        mujoco.mj_forward(self.m, self.d)
        lib.px1_reset()

    def sens(self, name):
        a, n = self.adr[name]
        return np.array(self.d.sensordata[a:a+n])

    def build_input(self, pos_valid=True, noise=None, freeze_imu=False, imu=None,
                    pos_sensor=None):
        g = self.sens("gyro"); a = self.sens("accel"); mg = self.sens("mag")
        agl = float(self.sens("agl")[0]); agl = agl if agl >= 0 else 99.0
        p = self.sens("pos"); v = self.sens("vel")
        if imu is not None:
            g, a = imu.apply(g, a, self.t)
        if pos_sensor is not None:
            p, v, pos_valid = pos_sensor.apply(p, v, self.t, pos_valid)
        if noise:
            g  = g  + np.random.normal(0, noise.get("gyro", 0), 3)
            a  = a  + np.random.normal(0, noise.get("accel", 0), 3)
        if freeze_imu:
            g, a = self._frozen_g, self._frozen_a
        else:
            self._frozen_g, self._frozen_a = g.copy(), a.copy()
        vals = [*g, *a, *mg, agl, *p, *v, 1.0 if pos_valid else 0.0,
                (pos_sensor.lag_ms if pos_sensor is not None else 0.0),
                (pos_sensor.sigma_m if pos_sensor is not None else 0.0001),
                (pos_sensor.sigma_v if pos_sensor is not None else 0.0001)]
        for i, x in enumerate(vals): self.inbuf[i] = float(x)
        return self.inbuf

    def step(self, thrust):
        for i in range(4): self.d.ctrl[i] = float(thrust[i])
        for _ in range(self.n_sub):
            mujoco.mj_step(self.m, self.d)

    def tick(self, **kw):
        self.build_input(**kw)
        t0 = time.perf_counter_ns()
        lib.px1_tick(self.inbuf, self.outbuf)
        us = (time.perf_counter_ns() - t0) / 1000.0
        o = np.array(self.outbuf)
        self.step(o[:4])
        return o, us

    @property
    def pos(self): return np.array(self.d.qpos[:3])
    @property
    def t(self):   return self.d.time


class Imu:
    """A realistic IMU in front of the firmware.

    Defaults follow an ICM-42688-class part:
      gyro  noise density 0.0028 deg/s/rtHz, 16-bit over +-2000 deg/s
      accel noise density 70 ug/rtHz,        16-bit over +-16 g
    Each impairment can be switched on alone so its contribution is separable.
    """
    G = 9.80665
    def __init__(self, noise=False, quant=False, jitter_us=0.0, bias=False,
                 gyro_fs_dps=2000.0, accel_fs_g=16.0, bits=16, bw_hz=500.0):
        self.noise, self.quant, self.jitter_us, self.bias = noise, quant, jitter_us, bias
        self.g_lsb = np.radians(2*gyro_fs_dps / (2**bits))
        self.a_lsb = 2*accel_fs_g*self.G / (2**bits)
        self.g_sig = np.radians(0.0028) * np.sqrt(bw_hz)      # rad/s RMS
        self.a_sig = 70e-6 * self.G * np.sqrt(bw_hz)          # m/s^2 RMS
        self.g_bias = np.random.normal(0, np.radians(0.5), 3) if bias else np.zeros(3)
        self.a_bias = np.random.normal(0, 0.02, 3)            if bias else np.zeros(3)
        self._hold_g = None; self._hold_a = None; self._next = -1.0

    def reset(self):
        """Clear per-run state. Reusing an Imu across two sims without this
        leaves _next holding an absolute time from the previous run, so the
        model returns one frozen sample forever."""
        self._hold_g = None; self._hold_a = None; self._next = -1.0

    def apply(self, g, a, t):
        g = g + self.g_bias; a = a + self.a_bias
        if self.noise:
            g = g + np.random.normal(0, self.g_sig, 3)
            a = a + np.random.normal(0, self.a_sig, 3)
        if self.quant:
            g = np.round(g / self.g_lsb) * self.g_lsb
            a = np.round(a / self.a_lsb) * self.a_lsb
        if self.jitter_us > 0:
            # a late SPI transfer means the firmware re-reads the previous sample
            if self._hold_g is None or t >= self._next:
                self._hold_g, self._hold_a = g.copy(), a.copy()
                self._next = t + 0.001 + np.random.normal(0, self.jitter_us*1e-6)
            return self._hold_g, self._hold_a
        return g, a

    def describe(self):
        return (f"gyro {np.degrees(self.g_lsb)*1000:.1f} mdeg/s/LSB, "
                f"{np.degrees(self.g_sig)*1000:.1f} mdeg/s RMS;  "
                f"accel {self.a_lsb*1000:.2f} mm/s2/LSB, {self.a_sig*1000:.1f} mm/s2 RMS")


class PosSensor:
    """Position and velocity as they actually arrive, not as ground truth.

    Three impairments, each separable:
      rate_hz  - the fix arrives far slower than the 1 kHz control loop, so the
                 firmware is told pos_valid=False on every tick in between
      sigma_m  - horizontal/vertical noise on each fix
      lag_ms   - the fix describes where the vehicle WAS, not where it is

    Presets reflect real hardware:
      GPS         10 Hz, 0.5 m,  150 ms
      optical flow 50 Hz, 0.05 m, 30 ms
      VIO / mocap 100 Hz, 0.01 m, 10 ms
    """
    PRESETS = {
        "perfect":      dict(rate_hz=1000, sigma_m=0.0,  sigma_v=0.0,  lag_ms=0),
        "vio":          dict(rate_hz=100,  sigma_m=0.01, sigma_v=0.03, lag_ms=10),
        "optical_flow": dict(rate_hz=50,   sigma_m=0.05, sigma_v=0.05, lag_ms=30),
        "gps":          dict(rate_hz=10,   sigma_m=0.50, sigma_v=0.10, lag_ms=150),
    }

    def __init__(self, preset="perfect", **over):
        cfg = dict(self.PRESETS[preset]); cfg.update(over)
        self.__dict__.update(cfg)
        self.preset = preset
        self.reset()

    def reset(self):
        self._next = -1.0
        self._hist = []                 # (t, pos, vel) ring for the lag model
        self._held_p = None; self._held_v = None

    def apply(self, p, v, t, valid):
        self._hist.append((t, p.copy(), v.copy()))
        if len(self._hist) > 4000: self._hist.pop(0)
        if t >= self._next:
            self._next = t + 1.0/self.rate_hz
            # pick the sample from lag_ms ago - the fix is already stale on arrival
            want = t - self.lag_ms*1e-3
            src = self._hist[0]
            for h in self._hist:
                if h[0] <= want: src = h
                else: break
            self._held_p = src[1] + np.random.normal(0, self.sigma_m, 3)
            self._held_v = src[2] + np.random.normal(0, self.sigma_v, 3)
            return self._held_p, self._held_v, valid
        if self._held_p is None:
            return p, v, False
        # between fixes the firmware is told there is nothing new
        return self._held_p, self._held_v, False

    def describe(self):
        return (f"{self.preset}: {self.rate_hz} Hz, {self.sigma_m*100:.0f} cm noise, "
                f"{self.lag_ms} ms lag")
