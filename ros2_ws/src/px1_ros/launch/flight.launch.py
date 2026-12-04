"""Bring up the whole system: physics, planner, controller, and a view of it.

    ros2 launch px1_ros flight.launch.py                # nodes only
    ros2 launch px1_ros flight.launch.py rviz:=true     # and watch it fly
    ros2 launch px1_ros flight.launch.py wall:=false

With rviz:=true this starts rviz2 against a saved config and a visual URDF,
so there is nothing to configure by hand. Anyone with the workspace built can
run one command and see the aircraft, its path and the obstacle map.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory("px1_ros")
URDF = os.path.join(SHARE, "urdf", "px1.urdf")
RVIZ = os.path.join(SHARE, "rviz", "px1.rviz")


def generate_launch_description():
    wall = LaunchConfiguration("wall")
    model = LaunchConfiguration("model")
    rviz = LaunchConfiguration("rviz")
    # The planner's first waypoint and the physics spawn have to agree, or the
    # aircraft starts somewhere the path does not begin - and, with the wall
    # model, possibly inside the wall.
    START = [-3.0, -1.0, 1.2]
    with open(URDF) as f:
        urdf = f.read()
    return LaunchDescription([
        DeclareLaunchArgument("wall", default_value="true",
                              description="put the obstacle wall in the map"),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="open rviz2 on the saved config"),
        DeclareLaunchArgument("model", default_value="sim/quadrotor_wall.xml",
                              description="MJCF model, relative to the project root"),
        Node(package="px1_ros", executable="sim_node", name="px1_sim",
             output="screen",
             parameters=[{"model": model,
                          "spawn": [START[0], START[1], 0.12]}]),
        Node(package="px1_ros", executable="planner_node", name="px1_planner",
             output="screen", parameters=[{"wall": wall, "start": START}]),
        Node(package="px1_ros", executable="control_node", name="px1_control",
             output="screen"),
        # Publishes the visual URDF so rviz2 draws an airframe rather than a
        # bare set of axes. Latched, so rviz can start in any order.
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             name="px1_description", output="log",
             condition=IfCondition(rviz),
             parameters=[{"robot_description": urdf}]),
        Node(package="rviz2", executable="rviz2", name="px1_rviz",
             output="log", condition=IfCondition(rviz),
             arguments=["-d", RVIZ]),
    ])
