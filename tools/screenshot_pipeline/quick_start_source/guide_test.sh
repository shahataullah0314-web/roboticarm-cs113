#!/bin/bash
source /opt/ros/jazzy/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
unset WAYLAND_DISPLAY; export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
OUT="/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/cs113_quick_tmp/out"
mkdir -p "$OUT"; rm -rf /tmp/qs_home; mkdir -p /tmp/qs_home
export HOME_TEST=/tmp/qs_home
step() { echo "=== $1"; }
step setup_copy
mkdir -p $HOME_TEST/cs113_ws/src
cp -r "/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/ros2_ws/src/cs113_arm_description" \
  $HOME_TEST/cs113_ws/src/
step setup_build
(cd $HOME_TEST/cs113_ws && colcon build --symlink-install) > "$OUT/build.txt" 2>&1; tail -4 "$OUT/build.txt"
source $HOME_TEST/cs113_ws/install/setup.bash
step check_pkg
ros2 pkg prefix cs113_arm_description
Xvfb :93 -screen 0 1600x900x24 -nolisten tcp < /dev/null > /dev/null 2>&1 &
sleep 2; export DISPLAY=:93
step rviz
setsid ros2 launch cs113_arm_description display.launch.py < /dev/null > "$OUT/rviz.txt" 2>&1 & RPID=$!
sleep 15
timeout 30 ros2 node list --no-daemon < /dev/null
kill -INT -$RPID; sleep 4; pkill -f rviz2; pkill -f joint_state_publisher; pkill -f robot_state_publisher
step gazebo
setsid ros2 launch cs113_arm_description gazebo.launch.py < /dev/null > "$OUT/gazebo.txt" 2>&1 & GPID=$!
for i in $(seq 1 90); do sleep 2; grep -q "Configured and activated arm_controller" "$OUT/gazebo.txt" && break; done
grep -m1 "Configured and activated arm_controller" "$OUT/gazebo.txt"; sleep 4
step nodes
timeout 30 ros2 node list --no-daemon < /dev/null
step pose_home
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {
    joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
    points: [{positions: [0.00, 0.00, 0.00, 0.00, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null > "$OUT/pose_home.txt" 2>&1; tail -3 "$OUT/pose_home.txt"
timeout 20 ros2 topic echo /joint_states --once --no-daemon --field position < /dev/null 2>/dev/null | grep array
step pose_ready
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {
    joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
    points: [{positions: [0.00, 0.35, 1.05, 1.40, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null > "$OUT/pose_ready.txt" 2>&1; tail -3 "$OUT/pose_ready.txt"
timeout 20 ros2 topic echo /joint_states --once --no-daemon --field position < /dev/null 2>/dev/null | grep array
step pose_reach
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {
    joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
    points: [{positions: [0.00, 1.14, 1.34, 0.67, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null > "$OUT/pose_reach.txt" 2>&1; tail -3 "$OUT/pose_reach.txt"
timeout 20 ros2 topic echo /joint_states --once --no-daemon --field position < /dev/null 2>/dev/null | grep array
step pose_left
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {
    joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
    points: [{positions: [1.57, 1.10, 1.35, 0.70, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null > "$OUT/pose_left.txt" 2>&1; tail -3 "$OUT/pose_left.txt"
timeout 20 ros2 topic echo /joint_states --once --no-daemon --field position < /dev/null 2>/dev/null | grep array
step pose_diagonal
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {
    joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
    points: [{positions: [0.60, 0.50, 0.90, 0.60, 0.80], time_from_start: {sec: 3}}]}}" < /dev/null > "$OUT/pose_diagonal.txt" 2>&1; tail -3 "$OUT/pose_diagonal.txt"
timeout 20 ros2 topic echo /joint_states --once --no-daemon --field position < /dev/null 2>/dev/null | grep array
step joints
timeout 20 ros2 topic echo /joint_states --once --no-daemon < /dev/null > "$OUT/joints.txt" 2>&1; head -30 "$OUT/joints.txt"
step tool
timeout 6 ros2 run tf2_ros tf2_echo world tool0 < /dev/null > "$OUT/tool.txt" 2>&1; sed -n "1,8p" "$OUT/tool.txt"
step demo
timeout 120 ros2 run cs113_arm_description arm_demo.py --ros-args -p use_sim_time:=true < /dev/null > "$OUT/demo.txt" 2>&1; tail -3 "$OUT/demo.txt"
step stop_all
kill -INT -$GPID; sleep 5
pkill -f "gz sim"; pkill -f rviz2
sleep 2; pgrep -fa 'gz sim|rviz2' | head -3; echo stopped
pkill Xvfb; rm -rf /tmp/qs_home
echo ALL_DONE
