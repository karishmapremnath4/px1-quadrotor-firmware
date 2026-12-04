"""The flight controller as a ROS 2 node.

Subscribes the sensor topics, calls the real firmware through its C ABI, and
publishes rotor thrusts. The firmware is the same binary the simulation
harness and the Cortex-M4 build use - no ROS types reach it.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, MagneticField, Range
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float32MultiArray, String
from geometry_msgs.msg import PoseStamped

from px1_ros.firmware import Firmware, MODE, fault_str


class ControlNode(Node):
    def __init__(self):
        super().__init__("px1_control")
        self.declare_parameter("takeoff_z", 1.2)
        self.declare_parameter("arm_on_start", True)

        self.fw = Firmware()
        self.gyro = np.zeros(3); self.accel = np.array([0.0, 0.0, 9.81])
        self.mag = np.array([0.5, 0.0, 0.0]); self.agl = 1.2
        self.pos = np.zeros(3); self.vel = np.zeros(3)
        self.have_odom = False
        self.path = []; self.wp_i = 0
        self.last_report = None

        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, "imu/data_raw", self.on_imu, q)
        self.create_subscription(MagneticField, "imu/mag", self.on_mag, q)
        self.create_subscription(Range, "rangefinder", self.on_rng, q)
        self.create_subscription(Odometry, "odom", self.on_odom, q)
        self.create_subscription(Path, "planned_path", self.on_path, 1)
        self.pub_thrust = self.create_publisher(Float32MultiArray, "rotor_thrust", q)
        self.pub_state  = self.create_publisher(String, "flight_state", 1)

        z = self.get_parameter("takeoff_z").value
        self.fw.waypoint(0.0, 0.0, z)
        if self.get_parameter("arm_on_start").value:
            self.fw.arm()
            self.get_logger().info(f"armed, climbing to {z:.2f} m")

        self.create_timer(0.001, self.tick)          # 1 kHz
        self.create_timer(0.5, self.report)

    def on_imu(self, m):
        self.gyro = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        self.accel = np.array([m.linear_acceleration.x, m.linear_acceleration.y,
                               m.linear_acceleration.z])
    def on_mag(self, m):
        self.mag = np.array([m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z])
    def on_rng(self, m):
        self.agl = m.range if np.isfinite(m.range) else 99.0
    def on_odom(self, m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        self.pos = np.array([p.x, p.y, p.z]); self.vel = np.array([v.x, v.y, v.z])
        self.have_odom = True

    def on_path(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y, p.pose.position.z)
                     for p in msg.poses]
        self.wp_i = 0
        self.get_logger().info(f"accepted path with {len(self.path)} waypoints")

    def tick(self):
        if not self.have_odom:
            return
        o = self.fw.tick(self.gyro, self.accel, self.mag, self.agl,
                         self.pos, self.vel, pos_valid=True)
        self.pub_thrust.publish(Float32MultiArray(data=[float(x) for x in o["thrust"]]))
        self.last = o

        # advance along the path once each waypoint is reached
        if self.path and self.wp_i < len(self.path):
            w = np.array(self.path[self.wp_i])
            if np.linalg.norm(self.pos - w) < 0.15:
                self.wp_i += 1
                if self.wp_i < len(self.path):
                    n = self.path[self.wp_i]
                    self.fw.waypoint(*n)
                    self.get_logger().info(
                        f"waypoint {self.wp_i}/{len(self.path)-1} -> "
                        f"({n[0]:+.2f}, {n[1]:+.2f}, {n[2]:.2f})")
            elif self.wp_i == 0:
                self.fw.waypoint(*self.path[0])

    def report(self):
        o = getattr(self, "last", None)
        if o is None: return
        s = (f"{MODE.get(o['mode'],'?')} faults={fault_str(o['faults'])} "
             f"pos=({self.pos[0]:+.3f},{self.pos[1]:+.3f},{self.pos[2]:.3f}) "
             f"tilt={o['tilt_deg']:.1f}deg")
        self.pub_state.publish(String(data=s))
        if s.split()[0] != self.last_report:
            self.get_logger().info(s)
            self.last_report = s.split()[0]


def main():
    rclpy.init(); n = ControlNode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    # On Ctrl-C the launch system has already shut the context down, and a
    # second rclpy.shutdown() raises instead of exiting quietly.
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
