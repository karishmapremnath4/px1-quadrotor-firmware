"""MuJoCo physics as a ROS 2 node.

Publishes what a real airframe's sensors would, on the standard message
types, and subscribes to rotor thrusts. Everything downstream sees a normal
ROS system and does not care that the plant is simulated.
"""
import numpy as np, mujoco, os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, MagneticField, Range
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from px1_ros.firmware import ROOT


class SimNode(Node):
    def __init__(self):
        super().__init__("px1_sim")
        self.declare_parameter("model", os.path.join(ROOT, "sim", "quadrotor.xml"))
        self.declare_parameter("rate_hz", 1000.0)
        # Spawn clear of any obstacle in the model. The wall model puts a box
        # across the origin, so a drone left at (0, 0) starts inside it and is
        # pinned by contact no matter how hard the rotors push.
        self.declare_parameter("spawn", [-3.0, -1.0, 0.12])

        # A launch file naturally writes a project-relative path, but a node's
        # working directory is wherever ros2 was invoked. Resolve against the
        # project root so both forms work.
        path = self.get_parameter("model").value
        if not os.path.isabs(path):
            path = os.path.join(ROOT, path)
        if not os.path.exists(path):
            raise FileNotFoundError(
                f"model not found: {path}\n"
                f"  PX1_ROOT is {ROOT}. If that is not the project root, the\n"
                f"  workspace environment has not been sourced:\n"
                f"      cd ros2_ws && source env.sh")
        self.m = mujoco.MjModel.from_xml_path(path)
        self.d = mujoco.MjData(self.m)
        spawn = list(self.get_parameter("spawn").value)
        self.d.qpos[0:3] = spawn
        mujoco.mj_forward(self.m, self.d)
        if self.d.ncon:
            self.get_logger().warn(
                f"spawn {spawn} is in contact with the scene "
                f"({self.d.ncon} contacts) - the aircraft may not be able to lift")
        self.adr = {mujoco.mj_id2name(self.m, mujoco.mjtObj.mjOBJ_SENSOR, i):
                    (self.m.sensor_adr[i], self.m.sensor_dim[i])
                    for i in range(self.m.nsensor)}
        self.sub_steps = int(round((1.0 / self.get_parameter("rate_hz").value)
                                   / self.m.opt.timestep))
        self.thrust = np.zeros(4)

        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_imu  = self.create_publisher(Imu, "imu/data_raw", q)
        self.pub_mag  = self.create_publisher(MagneticField, "imu/mag", q)
        self.pub_rng  = self.create_publisher(Range, "rangefinder", q)
        self.pub_odom = self.create_publisher(Odometry, "odom", q)
        self.create_subscription(Float32MultiArray, "rotor_thrust", self.on_thrust, q)
        self.tf = TransformBroadcaster(self)

        self.timer = self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.step)
        self.get_logger().info(f"physics: {os.path.basename(path)}, "
                               f"{self.sub_steps} steps per tick")

    def sens(self, n):
        a, k = self.adr[n]
        return np.array(self.d.sensordata[a:a+k])

    def on_thrust(self, msg):
        if len(msg.data) == 4:
            self.thrust = np.array(msg.data, dtype=float)

    def step(self):
        for i in range(4):
            self.d.ctrl[i] = float(self.thrust[i])
        for _ in range(self.sub_steps):
            mujoco.mj_step(self.m, self.d)

        now = self.get_clock().now().to_msg()
        g, a, mg = self.sens("gyro"), self.sens("accel"), self.sens("mag")
        q, p, v = self.sens("quat"), self.sens("pos"), self.sens("vel")
        agl = float(self.sens("agl")[0])

        imu = Imu(); imu.header.stamp = now; imu.header.frame_id = "base_link"
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = g
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = a
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = q
        self.pub_imu.publish(imu)

        mf = MagneticField(); mf.header = imu.header
        mf.magnetic_field.x, mf.magnetic_field.y, mf.magnetic_field.z = mg
        self.pub_mag.publish(mf)

        r = Range(); r.header.stamp = now; r.header.frame_id = "lidar"
        r.radiation_type = Range.INFRARED; r.min_range = 0.03; r.max_range = 50.0
        r.range = agl if agl >= 0 else float("inf")
        self.pub_rng.publish(r)

        od = Odometry(); od.header.stamp = now; od.header.frame_id = "world"
        od.child_frame_id = "base_link"
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = p
        od.pose.pose.orientation.w, od.pose.pose.orientation.x, \
            od.pose.pose.orientation.y, od.pose.pose.orientation.z = q
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = v
        self.pub_odom.publish(od)

        t = TransformStamped(); t.header.stamp = now
        t.header.frame_id = "world"; t.child_frame_id = "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p
        t.transform.rotation.w, t.transform.rotation.x, \
            t.transform.rotation.y, t.transform.rotation.z = q
        self.tf.sendTransform(t)


def main():
    rclpy.init(); n = SimNode()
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
