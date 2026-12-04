"""The A* planner as a ROS 2 node.

Publishes the occupancy grid as nav_msgs/OccupancyGrid and the plan as
nav_msgs/Path, both standard types, so rviz2 renders them with no custom
plugin. The planner itself is the firmware's - bounded pools, no heap.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path, OccupancyGrid
from geometry_msgs.msg import PoseStamped

from px1_ros.firmware import Firmware

STATUS = {0:"Ok",1:"NoStart",2:"NoGoal",3:"StartBlocked",4:"GoalBlocked",
          5:"PoolExhausted",6:"HeapExhausted",7:"Unreachable"}


class PlannerNode(Node):
    def __init__(self):
        super().__init__("px1_planner")
        self.declare_parameter("start", [-3.0, -1.0, 1.2])
        self.declare_parameter("goal",  [ 3.0,  3.0, 1.2])
        self.declare_parameter("wall", True)
        self.fw = Firmware()

        boxes = []
        if self.get_parameter("wall").value:
            boxes = [(-0.25, -6.0, 0.0, 0.25, 0.5, 3.0),
                     (-0.25,  1.5, 0.0, 0.25, 6.0, 3.0)]
        cells = self.fw.set_map(boxes)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(Path, "planned_path", latched)
        self.pub_map  = self.create_publisher(OccupancyGrid, "map", latched)

        s = list(self.get_parameter("start").value)
        g = list(self.get_parameter("goal").value)
        r = self.fw.plan(s, g)
        self.get_logger().info(
            f"map {cells} occupied cells; plan {STATUS.get(r['status'],r['status'])}, "
            f"{len(r['points'])} waypoints, {r['length']:.2f} m, "
            f"expanded {r['expanded']}, generated {r['generated']}")

        self.publish_map(boxes)
        if r["status"] == 0:
            self.publish_path(r["points"])
        else:
            self.get_logger().error("no path published - planner returned "
                                    f"{STATUS.get(r['status'])}")

    def publish_path(self, pts):
        m = Path(); m.header.frame_id = "world"
        m.header.stamp = self.get_clock().now().to_msg()
        for x, y, z in pts:
            p = PoseStamped(); p.header = m.header
            p.pose.position.x, p.pose.position.y, p.pose.position.z = x, y, z
            p.pose.orientation.w = 1.0
            m.poses.append(p)
        self.pub_path.publish(m)

    def publish_map(self, boxes, res=0.25, nx=64, ny=64, z=1.2):
        """A horizontal slice of the firmware's 3D grid, as a 2D OccupancyGrid."""
        g = OccupancyGrid(); g.header.frame_id = "world"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = res; g.info.width = nx; g.info.height = ny
        g.info.origin.position.x = -8.0; g.info.origin.position.y = -8.0
        g.info.origin.orientation.w = 1.0
        cells = np.zeros((ny, nx), dtype=np.int8)
        for (x0, y0, z0, x1, y1, z1) in boxes:
            if not (z0 - 0.25 <= z <= z1 + 0.25):
                continue
            ax = int(np.floor((x0 - 0.25 + 8.0) / res)); bx = int(np.ceil((x1 + 0.25 + 8.0) / res))
            ay = int(np.floor((y0 - 0.25 + 8.0) / res)); by = int(np.ceil((y1 + 0.25 + 8.0) / res))
            cells[max(ay,0):min(by,ny), max(ax,0):min(bx,nx)] = 100
        g.data = cells.flatten().tolist()
        self.pub_map.publish(g)


def main():
    rclpy.init(); n = PlannerNode()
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
