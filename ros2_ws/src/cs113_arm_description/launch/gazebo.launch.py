"""New Gazebo (gz sim): Fortress on ROS 2 Humble, Harmonic on ROS 2 Jazzy.

Starts Gazebo with the CS-113 world, spawns the arm with ros2_control (gz_ros2_control),
loads joint_state_broadcaster + arm_controller + gripper_controller, bridges /clock and opens RViz2.

    ros2 launch cs113_arm_description gazebo.launch.py
    ros2 launch cs113_arm_description gazebo.launch.py rviz:=false
    ros2 launch cs113_arm_description gazebo.launch.py gui:=false rviz:=false   # headless (server only)
"""
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _with_path(variable, path):
    current = os.environ.get(variable, "")
    return os.pathsep.join([p for p in (current, path) if p])


def generate_launch_description():
    share = get_package_share_directory("cs113_arm_description")
    xacro_file = os.path.join(share, "urdf", "cs113_arm.urdf.xacro")
    rviz_config = os.path.join(share, "rviz", "cs113_arm.rviz")
    default_world = os.path.join(share, "worlds", "cs113_world.sdf")
    clock_type = "ignition.msgs.Clock" if os.environ.get("ROS_DISTRO", "") == "humble" else "gz.msgs.Clock"

    world = LaunchConfiguration("world")
    use_rviz = LaunchConfiguration("rviz")
    use_gui = LaunchConfiguration("gui")

    # quoted, so a workspace path with spaces still works
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", shlex.quote(xacro_file), " sim_mode:=gz"]), value_type=str)

    # -r: start running, -s: server only (no Gazebo window)
    gz_flags = PythonExpression(["'-r -v 3' if '", use_gui, "'.lower() in ('true', '1') else '-r -s -v 3'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": [gz_flags, " '", world, "'"]}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "cs113_arm", "-z", "0.0"],
        output="screen",
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[" + clock_type],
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
        DeclareLaunchArgument("world", default_value=default_world, description="Gazebo world file (SDF)"),
        DeclareLaunchArgument("rviz", default_value="true", description="Also open RViz2"),
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo window (false = headless server)"),
        # meshes use file:// URIs, these paths are only a fallback for package:// lookups
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", _with_path("GZ_SIM_RESOURCE_PATH", os.path.dirname(share))),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", _with_path("IGN_GAZEBO_RESOURCE_PATH", os.path.dirname(share))),
        gazebo,
        robot_state_publisher,
        clock_bridge,
        spawn_robot,
        start_controllers,
        rviz,
    ])
