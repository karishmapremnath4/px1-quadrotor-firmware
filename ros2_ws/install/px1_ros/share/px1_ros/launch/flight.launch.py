"""Bring up the whole system: physics, planner, controller.

    ros2 launch px1_ros flight.launch.py
    ros2 launch px1_ros flight.launch.py wall:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    wall = LaunchConfiguration("wall")
    model = LaunchConfiguration("model")
    return LaunchDescription([
        DeclareLaunchArgument("wall", default_value="true",
                              description="put the obstacle wall in the map"),
        DeclareLaunchArgument("model", default_value="sim/quadrotor_wall.xml",
                              description="MJCF model, relative to the project root"),
        Node(package="px1_ros", executable="sim_node", name="px1_sim",
             output="screen", parameters=[{"model": model}]),
        Node(package="px1_ros", executable="planner_node", name="px1_planner",
             output="screen", parameters=[{"wall": wall}]),
        Node(package="px1_ros", executable="control_node", name="px1_control",
             output="screen"),
    ])
