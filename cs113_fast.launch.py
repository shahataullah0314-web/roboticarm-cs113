"""CS-113 fast RViz2 + joint sliders: light config (10 fps, 900 x 650 window), no Gazebo.

    cs113 fast      (same as: ros2 launch ~/roboticarm-cs113/cs113_fast.launch.py)
"""
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# cs113_fast.rviz = the package RViz config with Frame Rate 10 and a 900 x 650 window
RVIZ_CONFIG = os.path.join(os.path.dirname(os.path.realpath(__file__)), "cs113_fast.rviz")


def generate_launch_description():
    share = get_package_share_directory("cs113_arm_description")
    xacro_file = os.path.join(share, "urdf", "cs113_arm.urdf.xacro")
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", shlex.quote(xacro_file), " sim_mode:=none"]),
        value_type=str)
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             output="screen"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", RVIZ_CONFIG], output="screen"),
    ])
