#!/usr/bin/env bash
# CS-113 short commands for ROS 2 Jazzy / Gazebo Harmonic.
# In Bash: alias cs113="$HOME/roboticarm-cs113/cs113.sh"
root=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
custom="$root/cs113_custom.py"
objects="$root/cs113_objects.py"

usage() {
    cat <<'HELP'
CS-113   |   Gazebo simulation
  cs113 gz_sim                       start Gazebo and RViz2 (terminal 1)
  cs113 demo                         move the green cube from pick to drop (terminal 2)
  cs113 setup_point_loc_p X Y 0      save the pick point in metres
  cs113 setup_point_loc_d X Y 0      save the drop point in metres
  cs113 points                       show the saved pick and drop points
  cs113 cube_loc [NAME]              live pose of the green cube (or of a tray/object)
  cs113 rst                          put the green cube back at 0.26 0
  cs113 ad_bx NAME [X Y]             add an open tray (default: drop point)
  cs113 ad_obj NAME [X Y]            add a 4x4x4 cm object (default: pick point)
  cs113 obj_sz [NAME] X Y Z          resize the last (or named) object, in cm
  cs113 test                         gripper test on a fresh simulation
CS-113   |   Conveyor colour sorting (its own Gazebo scene)
  cs113 gz_belt                      start Gazebo with the conveyors (terminal 1)
  cs113 sort [N]                     sort blue, red and black boxes until Ctrl+C, or N boxes (terminal 2)
  cs113 sort --help                  belt speed, share of sorted colours, boxes per bin
CS-113   |   RViz2 + joint sliders (no Gazebo)
  cs113 fast                         light settings: 10 fps, small window
  cs113 rviz   (= cs113 sliders)     normal settings: 30 fps, big window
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
    gz_sim|demo|gz_belt|sort|cube_loc|rst|rviz|sliders|fast|test|ad_bx|ad_obj|obj_sz) ;;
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
    gz_belt)   exec ros2 launch cs113_arm_description gazebo.launch.py world:="$root/cs113_belt.sdf" rviz:=false "$@" ;;
    sort)      exec python3 "$root/cs113_sort.py" "$@" ;;
    rviz|sliders) exec ros2 launch cs113_arm_description display.launch.py gui:=true "$@" ;;
    fast)      exec ros2 launch "$root/cs113_fast.launch.py" "$@" ;;
    demo)      exec python3 "$custom" run --ros-args -p use_sim_time:=true ;;
    rst)       exec python3 "$custom" rst ;;
    cube_loc)  exec gz model -m "${1:-target_cube}" -p ;;
    ad_bx|ad_obj|obj_sz) exec python3 "$objects" "$command" "$@" ;;
    test)
        test_script="$root/tools/gazebo_gripper_test.py"
        if [[ ! -f "$test_script" ]]; then
            echo 'Missing tools: in a sparse checkout, run git sparse-checkout add tools.' >&2
            exit 1
        fi
        exec python3 "$test_script" --out "$HOME/gripper_test_report.json"
        ;;
esac
