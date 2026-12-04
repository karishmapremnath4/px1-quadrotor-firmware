"""Subscribes everything the system publishes and reports what arrives.

Exists because the ros2 CLI's discovery daemon is unreliable on macOS - it
hangs rather than listing the graph. A subscriber node proves the data flow
directly, which is the thing that actually matters.
"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Imu, MagneticField, Range
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from std_msgs.msg import Float32MultiArray, String


class MonitorNode(Node):
    def __init__(self):
        super().__init__("px1_monitor")
        self.declare_parameter("seconds", 20.0)
        self.n = {}
        self.last = {}
        self.t0 = time.time()
        self.path_len = 0
        self.map_cells = 0
        self.state = ""

        be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def count(topic):
            def cb(msg):
                self.n[topic] = self.n.get(topic, 0) + 1
                self.last[topic] = msg
            return cb

        self.create_subscription(Imu, "imu/data_raw", count("imu/data_raw"), be)
        self.create_subscription(MagneticField, "imu/mag", count("imu/mag"), be)
        self.create_subscription(Range, "rangefinder", count("rangefinder"), be)
        self.create_subscription(Odometry, "odom", count("odom"), be)
        self.create_subscription(Float32MultiArray, "rotor_thrust", count("rotor_thrust"), be)
        self.create_subscription(String, "flight_state", self.on_state, 1)
        self.create_subscription(Path, "planned_path", self.on_path, latched)
        self.create_subscription(OccupancyGrid, "map", self.on_map, latched)

        self.create_timer(0.5, self.tick)

    def on_state(self, m):
        self.n["flight_state"] = self.n.get("flight_state", 0) + 1
        self.state = m.data
    def on_path(self, m):
        self.n["planned_path"] = self.n.get("planned_path", 0) + 1
        self.path_len = len(m.poses)
    def on_map(self, m):
        self.n["map"] = self.n.get("map", 0) + 1
        self.map_cells = int(sum(1 for v in m.data if v > 50))

    def tick(self):
        el = time.time() - self.t0
        if el >= self.get_parameter("seconds").value:
            self.report(el)
            raise SystemExit

    def report(self, el):
        print("\n  topic              msgs      Hz")
        for t in ("imu/data_raw", "imu/mag", "rangefinder", "odom",
                  "rotor_thrust", "flight_state", "planned_path", "map"):
            c = self.n.get(t, 0)
            print(f"  {t:18s} {c:6d}  {c/el:7.1f}")
        od = self.last.get("odom")
        if od:
            p = od.pose.pose.position
            print(f"\n  final odom: ({p.x:+.3f}, {p.y:+.3f}, {p.z:.3f}) m")
        th = self.last.get("rotor_thrust")
        if th:
            print(f"  rotor thrust: {[round(x,3) for x in th.data]} N")
        print(f"  planned path: {self.path_len} waypoints")
        print(f"  occupancy grid: {self.map_cells} occupied cells")
        print(f"  flight state: {self.state}")


def main():
    rclpy.init()
    n = MonitorNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
