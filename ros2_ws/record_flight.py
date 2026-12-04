"""Subscribe to the live ROS 2 topics during a flight and plot the result.

rviz2 shows this interactively; this writes the same information to a file so
it can go in the README and be looked at without starting the stack.

Everything here comes off the wire: the occupancy grid the planner published,
the path it planned, and the odometry the simulation reported as the aircraft
actually flew it.

    source env.sh
    ros2 launch px1_ros flight.launch.py &
    python3 record_flight.py 25
"""
import os
import sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, Path, OccupancyGrid

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Write beside the project's other figures, not beside wherever this was run
# from. PX1_ROOT is set by env.sh.
ROOT = os.environ.get("PX1_ROOT",
                      os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
OUT = os.path.join(ROOT, "results", "ros2_flight.png")


class Recorder(Node):
    def __init__(self):
        super().__init__("px1_recorder")
        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.track, self.path, self.grid = [], None, None
        self.path_z = None
        # sim_node publishes the sensor-style topics BEST_EFFORT with depth 1.
        # A RELIABLE subscriber is incompatible with a BEST_EFFORT publisher
        # and receives nothing at all, with only a warning to say so.
        sensor = QoSProfile(depth=50,
                            reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
        self.t0 = None
        self.create_subscription(Odometry, "odom", self.on_odom, sensor)
        self.create_subscription(Path, "planned_path", self.on_path, latched)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)

    def on_odom(self, m):
        p = m.pose.pose.position
        # Stamp each sample with the message's own time, not a sample index:
        # /odom runs at the physics rate, not the rate this recorder spins at.
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.t0 is None:
            self.t0 = t
        self.track.append((p.x, p.y, p.z, t - self.t0))

    def on_path(self, m):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        self.path_z = [p.pose.position.z for p in m.poses]

    def on_map(self, m):
        self.grid = m


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
    rclpy.init()
    n = Recorder()
    end = n.get_clock().now().nanoseconds + secs * 1e9
    while rclpy.ok() and n.get_clock().now().nanoseconds < end:
        rclpy.spin_once(n, timeout_sec=0.05)

    t = np.array(n.track)
    print(f"  odom samples {len(t)}   path points "
          f"{len(n.path) if n.path else 0}   grid "
          f"{'yes' if n.grid else 'no'}")
    if len(t) < 10:
        print("  not enough data; is the stack running?")
        return

    fig, ax = plt.subplots(1, 2, figsize=(13, 5.6), dpi=130,
                           gridspec_kw={"width_ratios": [1.25, 1]})
    for a in ax:
        a.grid(alpha=0.25); a.spines[["top", "right"]].set_visible(False)

    if n.grid is not None:
        g = n.grid
        d = np.array(g.data, dtype=np.int8).reshape(g.info.height, g.info.width)
        ox, oy = g.info.origin.position.x, g.info.origin.position.y
        r = g.info.resolution
        ax[0].imshow(np.ma.masked_where(d <= 0, d), origin="lower",
                     extent=[ox, ox + g.info.width * r,
                             oy, oy + g.info.height * r],
                     cmap="Greys", alpha=0.65, vmin=0, vmax=100)

    if n.path:
        p = np.array(n.path)
        ax[0].plot(p[:, 0], p[:, 1], "o--", color="#2bb673", ms=5, lw=1.4,
                   label=f"planned path, {len(p)} waypoints")
    ax[0].plot(t[:, 0], t[:, 1], color="#e8a317", lw=1.8, label="flown")
    ax[0].plot(t[0, 0], t[0, 1], "ko", ms=5)
    ax[0].set(xlabel="x (m)", ylabel="y (m)",
              title="Planned against flown, from /map, /planned_path, /odom")
    ax[0].legend(fontsize=8, loc="best"); ax[0].set_aspect("equal")

    ax[1].plot(t[:, 3], t[:, 2], color="#3b7dd8", lw=1.6)
    # The commanded altitude is whatever the planner published, which is not
    # the requested 1.2 m: the search quantises waypoints onto its grid.
    zc = n.path_z[-1] if n.path_z else 1.2
    ax[1].axhline(zc, ls="--", c="k", lw=0.8,
                  label=f"commanded {zc:.2f} m, from /planned_path")
    ax[1].set(xlabel="time (s)", ylabel="z (m)", title="Altitude, from /odom")
    ax[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(OUT)
    print(f"  wrote {OUT}")


if __name__ == "__main__":
    main()
