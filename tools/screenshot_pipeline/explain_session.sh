#!/bin/bash
ln -sfn "/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/ros2_ws" /tmp/cs113_ws
ln -sfn "/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/cs113_explain_tmp" /tmp/cs113_x
source /opt/ros/jazzy/setup.bash
source /tmp/cs113_ws/install/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
unset WAYLAND_DISPLAY
export LIBGL_ALWAYS_SOFTWARE=1
export QT_QPA_PLATFORM=xcb
X=/tmp/cs113_x
OUT=$X/out
mkdir -p "$OUT"
log() { echo "$(date +%H:%M:%S) $*"; }
run() {
  name="$1"; limit="$2"; shift 2
  { echo "\$ $*"; timeout "$limit" bash -c "$*" 2>&1; code=$?; if [ $code -eq 124 ]; then echo "^C"; fi; } < /dev/null > "$OUT/$name.txt"
  log "done $name"
}
# ---------- phase 1: offline ----------
run a01_pkg_prefix 30 "ros2 pkg prefix cs113_arm_description"
run a02_pkg_executables 30 "ros2 pkg executables cs113_arm_description"
run a03_gazebo_show_args 40 "ros2 launch cs113_arm_description gazebo.launch.py --show-args"
run a04_display_show_args 40 "ros2 launch cs113_arm_description display.launch.py --show-args"
run a05_xacro_expand 40 "xacro \$(ros2 pkg prefix --share cs113_arm_description)/urdf/cs113_arm.urdf.xacro sim_mode:=gz > /tmp/cs113_gz.urdf && wc -l /tmp/cs113_gz.urdf && grep -c '<link ' /tmp/cs113_gz.urdf && grep -c '<joint ' /tmp/cs113_gz.urdf && grep -o '<plugin>[^<]*</plugin>' /tmp/cs113_gz.urdf"
run a06_interface_fjt 30 "ros2 interface show control_msgs/action/FollowJointTrajectory | grep -v '^\s*#' | grep -v '^\s*$' | head -70"
run a07_interface_jointstate 30 "ros2 interface show sensor_msgs/msg/JointState | grep -v '^\s*$'"
rm -rf /tmp/cs113_build && mkdir -p /tmp/cs113_build/src && cp -r /tmp/cs113_ws/src/cs113_arm_description /tmp/cs113_build/src/
run a08_colcon_build 300 "cd /tmp/cs113_build && colcon build --symlink-install --event-handlers console_direct- 2>&1 | tail -25"
# ---------- phase 2: RViz2 + joint sliders ----------
Xvfb :95 -screen 0 1920x1080x24 -nolisten tcp < /dev/null > $X/xvfb95.log 2>&1 &
sleep 2
DISPLAY=:95 setsid ros2 launch cs113_arm_description display.launch.py < /dev/null > "$OUT/b01_display_launch.log" 2>&1 &
DPID=$!
for i in $(seq 1 60); do
  sleep 1
  if DISPLAY=:95 python3 $X/xtool.py list 2>/dev/null | grep -q "RViz"; then break; fi
done
sleep 4
DISPLAY=:95 python3 $X/xtool.py list | head -8 > "$OUT/b02_windows.txt"
DISPLAY=:95 python3 $X/xtool.py place "RViz" 0 0 1400 1080
DISPLAY=:95 python3 $X/xtool.py place "Joint State Publisher" 1400 0 520 1080
sleep 12
DISPLAY=:95 python3 $X/xtool.py grab "$OUT/b03_rviz_with_sliders.png"
run b04_display_node_list 30 "ros2 node list --no-daemon"
run b05_display_topic_list 30 "ros2 topic list -t --no-daemon"
kill -INT -$DPID 2>/dev/null; sleep 4; pkill -f rviz2; pkill -f joint_state_publisher; pkill -f robot_state_publisher
# ---------- phase 3: Gazebo ----------
Xvfb :94 -screen 0 1920x1080x24 -nolisten tcp < /dev/null > $X/xvfb94.log 2>&1 &
sleep 2
T0=$(date +%s)
DISPLAY=:94 setsid ros2 launch cs113_arm_description gazebo.launch.py rviz:=false < /dev/null > "$OUT/c00_gazebo_launch.log" 2>&1 &
GPID=$!
for i in $(seq 1 120); do
  sleep 2
  if grep -q "Configured and activated gripper_controller" "$OUT/c00_gazebo_launch.log"; then break; fi
done
log "gazebo ready after $(( $(date +%s) - T0 )) s"
sleep 3
run c01_node_list 30 "ros2 node list --no-daemon"
run c02_node_info_arm_controller 30 "ros2 node info /arm_controller --no-daemon"
run c03_topic_list 30 "ros2 topic list -t --no-daemon"
run c04_topic_info_joint_states 30 "ros2 topic info /joint_states -v --no-daemon"
run c05_topic_hz_joint_states 9 "ros2 topic hz /joint_states"
run c06_echo_joint_names 30 "ros2 topic echo /joint_states --once --no-daemon --field name"
run c07_list_controllers 40 "ros2 service call /controller_manager/list_controllers controller_manager_msgs/srv/ListControllers | tr ',' '\n' | grep -E \"name=|state=|type=\" | grep -vE \"interface|chain\" | head -40"
run c08_list_hardware_interfaces 40 "ros2 service call /controller_manager/list_hardware_interfaces controller_manager_msgs/srv/ListHardwareInterfaces | tr ',' '\n' | grep -E \"name=|is_available|is_claimed\" | head -60"
run c09_param_update_rate 30 "ros2 param get /controller_manager update_rate --no-daemon"
run c10_param_arm_joints 30 "ros2 param get /arm_controller joints --no-daemon"
run c11_send_goal_arm 40 "ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \"{trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint], points: [{positions: [0.6, 0.5, 0.9, 0.6, 0.0], time_from_start: {sec: 3}}]}}\""
sleep 1
run c12_echo_positions_after_goal 30 "ros2 topic echo /joint_states --once --no-daemon --field position"
run c13_tf2_echo_tool 8 "ros2 run tf2_ros tf2_echo world tool0"
DISPLAY=:94 python3 $X/xtool.py fit "Gazebo Sim" 1920 1080
sleep 4
DISPLAY=:94 python3 $X/xtool.py grab "$OUT/c14_gazebo_after_cli_goal.png"
run c15_send_goal_gripper_open 30 "ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \"{trajectory: {joint_names: [left_finger_joint, right_finger_joint], points: [{positions: [0.024, 0.024], time_from_start: {sec: 2}}]}}\""
sleep 1
run c16_echo_after_gripper 30 "ros2 topic echo /joint_states --once --no-daemon --field position"
run c17_arm_demo 120 "ros2 run cs113_arm_description arm_demo.py --ros-args -p use_sim_time:=true"
run c18_gz_model_info 30 "gz model -m cs113_arm | head -90"
run c19_gz_world_stats 20 "gz topic -e -t /world/cs113_world/stats -n 1"
run c20_gz_service_list 20 "gz service -l | head -40"
kill -INT -$GPID 2>/dev/null; sleep 5
pkill -f "gz sim"; pkill -f robot_state_publisher; pkill -f parameter_bridge; pkill -f spawner; pkill Xvfb
rm -rf /tmp/cs113_build
log "all done"
