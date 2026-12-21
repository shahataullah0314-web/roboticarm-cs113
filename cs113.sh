#!/usr/bin/env bash
# CS-113 foreground commands for ROS 2 Jazzy / Gazebo Harmonic.
# In Bash: alias cs113="$HOME/roboticarm-cs113/cs113.sh"
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
custom="$root/cs113_custom.py"

usage() {
    cat <<'HELP'
CS-113   |   Gazebo simulation
  cs113 gz_sim                       start Gazebo and RViz2 (terminal 1)
  cs113 demo                         move the main cube from pick to drop (terminal 2)
  cs113 setup_point_loc_p X Y 0      save the pick point in metres
  cs113 setup_point_loc_d X Y 0      save the drop point in metres
  cs113 points                       show the saved floor coordinates
  cs113 cube_loc [cube_2]            read the live model pose in Gazebo
  cs113 rst                          reset the main cube, not the saved points
  cs113 rviz                         use the sliders instead of Gazebo
  cs113 test                         run the gripper test from a fresh simulation
Points: x forward, y left, z=0. Input radius 0.22-0.32 m; use 0.24-0.31 m for the demo.
HELP
}

command=${1:-help}
if (( $# )); then
    shift
fi
# Point storage and help work offline, without sourcing ROS.
case "$command" in
    help|-h|--help)     usage; exit 0 ;;
    points)             exec python3 "$custom" show ;;
    setup_point_loc_p)  exec python3 "$custom" p "$@" ;;
    setup_point_loc_d)  exec python3 "$custom" d "$@" ;;
    gz_sim|demo|cube_loc|rst|rviz|test) ;;
    *)                  usage >&2; exit 2 ;;
esac

if [[ -n ${CS113_WS:-} ]]; then
    workspace=$CS113_WS
elif [[ -f "$root/ros2_ws/install/setup.bash" ]]; then
    workspace="$root/ros2_ws"
else
    workspace="$HOME/cs113_ws"
fi
setup="$workspace/install/setup.bash"
if [[ ! -f "$setup" ]]; then
    echo 'No built CS-113 workspace. Follow the build step in the project README.' >&2
    exit 1
fi
source "$setup" || exit 1
export FASTDDS_BUILTIN_TRANSPORTS=${FASTDDS_BUILTIN_TRANSPORTS:-SHM}

case "$command" in
    gz_sim)    exec ros2 launch cs113_arm_description gazebo.launch.py "$@" ;;
    rviz)      exec ros2 launch cs113_arm_description display.launch.py "$@" ;;
    demo)      exec python3 "$custom" run --ros-args -p use_sim_time:=true ;;
    rst)       exec python3 "$custom" rst ;;
    cube_loc)  exec gz model -m "${1:-target_cube}" -p ;;
    test)
        test_script="$root/tools/gazebo_gripper_test.py"
        if [[ ! -f "$test_script" ]]; then
            echo 'Missing tools: in a sparse checkout, run git sparse-checkout add tools.' >&2
            exit 1
        fi
        exec python3 "$test_script" --out "$HOME/gripper_test_report.json"
        ;;
esac
