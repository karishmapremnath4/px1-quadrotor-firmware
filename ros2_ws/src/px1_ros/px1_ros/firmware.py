"""ctypes binding to the PX-1 firmware.

The C ABI shim in firmware/capi.cpp already exists for the simulation
harness; the ROS node reuses it unchanged. The firmware does not know ROS
exists, which is the point - a node is a transport, not a rewrite.
"""
import ctypes, os

# PX1_ROOT is set by env.sh. The fallback walks up from this file, which is
# correct when running from the source tree and wrong once colcon has installed
# the package, because install/px1_ros is four levels from nothing useful.
# Rather than fail later with a confusing path, check here and say what to do.
ROOT = os.environ.get("PX1_ROOT",
    os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", "..")))
if not os.path.isdir(os.path.join(ROOT, "firmware")):
    raise RuntimeError(
        f"PX1_ROOT does not look like the project root: {ROOT}\n"
        f"  Source the workspace environment first:\n"
        f"      cd ros2_ws && source env.sh\n"
        f"  or set it explicitly:\n"
        f"      export PX1_ROOT=/path/to/px1-quadrotor-firmware")
LIB = os.path.join(ROOT, "firmware", "libpx1.dylib")

MODE = {0: "DISARMED", 1: "TAKEOFF", 2: "HOVER", 3: "MISSION", 4: "LAND", 5: "FAILSAFE"}
FAULT = {1: "TILT", 2: "IMU", 4: "ALT", 8: "SAT", 16: "DEADLINE"}

def fault_str(bits):
    bits = int(bits)
    return "-" if not bits else "|".join(n for b, n in FAULT.items() if bits & b)

class Firmware:
    IN, OUT = 20, 38

    def __init__(self, path=LIB):
        if not os.path.exists(path):
            raise FileNotFoundError(
                f"{path} not found. Build it with:\n"
                "  c++ -std=c++17 -O2 -fno-exceptions -fno-rtti -shared -fPIC "
                "firmware/*.cpp -o firmware/libpx1.dylib")
        self.lib = ctypes.CDLL(path)
        F32 = ctypes.POINTER(ctypes.c_float)
        self.lib.px1_tick.argtypes = [F32, F32]
        self.lib.px1_waypoint.argtypes = [ctypes.c_float] * 4
        self.lib.px1_set_estimator.argtypes = [ctypes.c_int]
        self.lib.px1_map_add_box.argtypes = [ctypes.c_float] * 7
        self.lib.px1_map_occupied.restype = ctypes.c_uint
        self.lib.px1_plan.argtypes = ([ctypes.c_float] * 6 + [ctypes.c_int, F32, ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), F32,
            ctypes.POINTER(ctypes.c_uint), ctypes.POINTER(ctypes.c_uint)])
        self.lib.px1_plan.restype = ctypes.c_int
        self._in = (ctypes.c_float * self.IN)()
        self._out = (ctypes.c_float * self.OUT)()
        self.lib.px1_reset()

    def arm(self):  self.lib.px1_arm()
    def land(self): self.lib.px1_land()
    def waypoint(self, x, y, z, yaw=0.0):
        self.lib.px1_waypoint(*[ctypes.c_float(float(v)) for v in (x, y, z, yaw)])

    def tick(self, gyro, accel, mag, agl, pos, vel, pos_valid,
             lag_ms=0.0, sigma_m=1e-4, sigma_v=1e-4):
        v = [*gyro, *accel, *mag, agl, *pos, *vel,
             1.0 if pos_valid else 0.0, lag_ms, sigma_m, sigma_v]
        for i, x in enumerate(v):
            self._in[i] = float(x)
        self.lib.px1_tick(self._in, self._out)
        o = self._out
        return dict(thrust=[o[0], o[1], o[2], o[3]],
                    mode=int(o[4]), faults=int(o[5]), armed=bool(o[6]),
                    rpy=(o[8], o[9], o[10]), tilt_deg=o[14],
                    sp=(o[15], o[16], o[17]))

    def set_map(self, boxes, pad=0.25):
        self.lib.px1_map_reset()
        for b in boxes:
            self.lib.px1_map_add_box(*[ctypes.c_float(float(x)) for x in (*b, pad)])
        return int(self.lib.px1_map_occupied())

    def plan(self, start, goal, shortcut=True, max_pts=128):
        pts = (ctypes.c_float * (3 * max_pts))()
        cnt = ctypes.c_int(); ln = ctypes.c_float()
        exp = ctypes.c_uint(); gen = ctypes.c_uint()
        st = self.lib.px1_plan(*[ctypes.c_float(float(v)) for v in (*start, *goal)],
                               ctypes.c_int(1 if shortcut else 0), pts,
                               ctypes.c_int(max_pts), ctypes.byref(cnt),
                               ctypes.byref(ln), ctypes.byref(exp), ctypes.byref(gen))
        n = cnt.value
        return dict(status=st,
                    points=[(pts[3*i], pts[3*i+1], pts[3*i+2]) for i in range(n)],
                    length=ln.value, expanded=exp.value, generated=gen.value)
