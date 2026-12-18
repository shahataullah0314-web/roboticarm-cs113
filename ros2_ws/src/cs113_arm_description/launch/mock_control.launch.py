"""ros2_control with mock hardware + RViz2 (no Gazebo needed).

Same controllers as the simulation, so the demo node and your own trajectories can be tested
on any machine:   ros2 launch cs113_arm_description mock_control.launch.py
"""
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("cs113_arm_description")
    xacro_file = PathJoinSubstitution([share, "urdf", "cs113_arm.urdf.xacro"])
    controllers = PathJoinSubstitution([share, "config", "controllers.yaml"])
    rviz_config = PathJoinSubstitution([share, "rviz", "cs113_arm.rviz"])

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file, " sim_mode:=mock"]), value_type=str)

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
