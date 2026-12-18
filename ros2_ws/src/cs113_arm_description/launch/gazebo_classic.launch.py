"""Gazebo Classic 11 (ROS 2 Humble only) with gazebo_ros2_control.

    ros2 launch cs113_arm_description gazebo_classic.launch.py
"""
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("cs113_arm_description")
    xacro_file = os.path.join(share, "urdf", "cs113_arm.urdf.xacro")
    rviz_config = os.path.join(share, "rviz", "cs113_arm.rviz")
    default_world = os.path.join(share, "worlds", "cs113_world_classic.world")
    model_path = os.pathsep.join([p for p in (os.environ.get("GAZEBO_MODEL_PATH", ""), os.path.dirname(share)) if p])

    world = LaunchConfiguration("world")
    use_rviz = LaunchConfiguration("rviz")

    # quoted, so a workspace path with spaces still works
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", shlex.quote(xacro_file), " sim_mode:=classic"]), value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py")),
        launch_arguments={"world": world}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-topic", "robot_description", "-entity", "cs113_arm"],
        output="screen",
    )

    def spawner(controller):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[controller, "--controller-manager", "/controller_manager",
                       "--controller-manager-timeout", "120"],
            output="screen",
        )

    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[spawner("joint_state_broadcaster"), spawner("arm_controller"), spawner("gripper_controller")],
        )
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_rviz),
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world, description="Gazebo Classic world"),
        DeclareLaunchArgument("rviz", default_value="false", description="Also open RViz2"),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path),
        gazebo,
        robot_state_publisher,
        spawn_robot,
        start_controllers,
        rviz,
    ])
