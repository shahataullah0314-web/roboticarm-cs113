"""ros2_control with mock hardware + RViz2 (no Gazebo needed).

Same controllers as the simulation, so the demo node and your own trajectories can be tested
on any machine:   ros2 launch cs113_arm_description mock_control.launch.py
"""
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("cs113_arm_description")
    xacro_file = os.path.join(share, "urdf", "cs113_arm.urdf.xacro")
    controllers = os.path.join(share, "config", "controllers.yaml")
    rviz_config = os.path.join(share, "rviz", "cs113_arm.rviz")

    # quoted, so a workspace path with spaces still works
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", shlex.quote(xacro_file), " sim_mode:=mock"]), value_type=str)

    def spawner(controller):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[controller, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "60"],
            output="screen",
        )

    return LaunchDescription([
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[{"robot_description": robot_description}, controllers],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        spawner("joint_state_broadcaster"),
        spawner("arm_controller"),
        spawner("gripper_controller"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_config], output="screen"),
    ])
