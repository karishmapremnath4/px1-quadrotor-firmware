#!/usr/bin/env python3
"""Record the live ROS 2 flight to an MP4.

Subscribes to /odom while the stack is running, keeps the pose the controller
actually flew, then plays those poses back through the detailed MuJoCo
airframe and writes a video. Nothing here is animated by hand: every frame is
a pose that arrived over DDS.

    source env.sh
    ros2 launch px1_ros flight.launch.py &
    python record_video.py
"""
import os, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry, Path

import cv2
import mujoco

from px1_ros.firmware import ROOT

SECONDS = float(os.environ.get("PX1_RECORD_S", "12"))
FPS     = 60
W, H    = 1280, 720
MODEL   = os.path.join(ROOT, "sim", "quadrotor_hifi_wall.xml")
OUT     = os.path.join(ROOT, "results", "ros2_flight.mp4")
GIF     = os.path.join(ROOT, "results", "ros2_flight.gif")
GIF_FPS = 12
GIF_W   = 560


class Recorder(Node):
    def __init__(self):
        super().__init__("px1_video")
        self.track, self.path = [], None
        self.t0 = None
        sensor  = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Odometry, "odom", self.on_odom, sensor)
        self.create_subscription(Path, "planned_path", self.on_path, latched)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        self.track.append((t - self.t0, p.x, p.y, p.z, q.w, q.x, q.y, q.z))

    def on_path(self, m):
        self.path = [(q.pose.position.x, q.pose.position.y, q.pose.position.z)
                     for q in m.poses]


CACHE = os.path.join(ROOT, "results", "ros2_track.npy")


def main():
    # Re-render from the last recorded flight instead of flying again. Useful
    # when only the camera is being changed.
    if os.environ.get("PX1_REPLAY") and os.path.exists(CACHE):
        print(f"  replaying {CACHE}")
        return render(np.load(CACHE))

    rclpy.init()
    n = Recorder()
    print(f"  recording {SECONDS:.0f} s of /odom ...")
    t_end = time.time() + SECONDS
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    tr = np.array(n.track)
    n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()

    if len(tr) < 10:
        sys.exit("  no odometry received - is the launch file running?\n"
                 "      ros2 launch px1_ros flight.launch.py &")
    print(f"  {len(tr)} poses over {tr[-1,0]:.1f} s")
    np.save(CACHE, tr)
    render(tr)


def render(tr):

    # Resample onto the video's frame times. /odom runs near 1 kHz; a 60 fps
    # video wants one pose every 16.7 ms, so pick the nearest sample to each.
    ts = np.arange(0.0, tr[-1, 0], 1.0 / FPS)
    idx = np.searchsorted(tr[:, 0], ts).clip(0, len(tr) - 1)
    poses = tr[idx, 1:]

    m = mujoco.MjModel.from_xml_path(MODEL)
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, H, W)
    scn = mujoco.MjvOption()
    scn.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = False
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE

    # Spin the rotors so they read as propellers rather than discs.
    spin = []
    for j in range(4):
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f"s{j+1}")
        spin.append(m.jnt_qposadr[jid] if jid >= 0 else None)

    four = cv2.VideoWriter_fourcc(*"mp4v")
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    vw = cv2.VideoWriter(OUT, four, FPS, (W, H))
    if not vw.isOpened():
        sys.exit(f"  could not open {OUT} for writing")

    for k, (x, y, z, qw, qx, qy, qz) in enumerate(poses):
        d.qpos[0:3] = (x, y, z)
        d.qpos[3:7] = (qw, qx, qy, qz)
        for j, adr in enumerate(spin):
            if adr is not None:
                d.qpos[adr] = (k * 0.9 + j * 1.6) % (2 * np.pi)
        mujoco.mj_forward(m, d)

        # Fixed heading, following position. The camera keeps one compass
        # bearing so the wall sweeps across frame as the aircraft passes
        # through the gap; a camera that orbits with the aircraft hides that.
        # It rides above the 3 m wall so nothing is ever occluded.
        cam.lookat[:] = (x, y, 1.1)
        cam.azimuth = -108.0
        cam.elevation = -40.0
        cam.distance = 4.6
        r.update_scene(d, cam, scn)
        vw.write(cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
        if k % (FPS * 5) == 0:
            print(f"    {k/FPS:5.1f} s")

    vw.release()
    print(f"  wrote {OUT}  ({len(poses)} frames, {len(poses)/FPS:.1f} s)")
    write_gif()


def write_gif():
    """A README needs something that plays without being downloaded."""
    from PIL import Image
    c = cv2.VideoCapture(OUT)
    step = max(1, int(round(FPS / GIF_FPS)))
    frames, k = [], 0
    while True:
        ok, f = c.read()
        if not ok:
            break
        if k % step == 0:
            im = Image.fromarray(cv2.cvtColor(f, cv2.COLOR_BGR2RGB))
            im = im.resize((GIF_W, GIF_W * im.height // im.width), Image.LANCZOS)
            frames.append(im.convert("P", palette=Image.ADAPTIVE, colors=128))
        k += 1
    c.release()
    frames[0].save(GIF, save_all=True, append_images=frames[1:],
                   duration=int(1000 / GIF_FPS), loop=0, optimize=True)
    mb = os.path.getsize(GIF) / 1e6
    print(f"  wrote {GIF}  ({len(frames)} frames, {mb:.1f} MB)")


if __name__ == "__main__":
    main()
