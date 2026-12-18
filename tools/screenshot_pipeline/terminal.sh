#!/bin/bash
ln -sfn "/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/ros2_ws" /tmp/cs113_ws
ln -sfn "/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/cs113_views_6oj_d3ha" /tmp/cs113_work
source /opt/ros/jazzy/setup.bash
source /tmp/cs113_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
W=/tmp/cs113_work/wsl
T=/tmp/cs113_work/terminal
mkdir -p "$T"
Xvfb :97 -screen 0 1280x720x24 -nolisten tcp < /dev/null > "$W/xvfb_97.log" 2>&1 &
sleep 2
cleanup() {
  kill -INT -$GZ_PID 2>/dev/null
  sleep 4
  pkill -f "gz sim"; pkill -f robot_state_publisher; pkill -f parameter_bridge; pkill -f spawner; pkill Xvfb
}
trap cleanup EXIT
DISPLAY=:97 setsid ros2 launch cs113_arm_description gazebo.launch.py rviz:=false < /dev/null > "$W/gz_terminal.log" 2>&1 &
GZ_PID=$!
for i in $(seq 1 90); do
  sleep 2
  if grep -q "Configured and activated gripper_controller" "$W/gz_terminal.log"; then break; fi
done
sleep 3
run() {
  name="$1"; shift
  { echo "ataulah_shah@Ataullah:~/cs113_ws\$ $*"; timeout 40 "$@" 2>&1; } > "$T/$name.txt" < /dev/null
}
run 01_ros2_pkg_prefix ros2 pkg prefix cs113_arm_description
run 02_ros2_control_list_controllers ros2 control list_controllers
run 03_ros2_control_list_hardware_interfaces ros2 control list_hardware_interfaces
run 04_ros2_node_list ros2 node list --no-daemon
run 05_ros2_topic_list ros2 topic list --no-daemon -t
run 06_ros2_action_list ros2 action list --no-daemon -t
run 07_gz_model_list gz model --list
run 08_gz_topic_list gz topic -l
run 09_ros2_topic_echo_joint_states ros2 topic echo /joint_states --once --no-daemon
run 10_ros2_control_list_hardware_components ros2 control list_hardware_components
head -c 400 "$T/02_ros2_control_list_controllers.txt"
ls "$T"
