#!/bin/bash
source /opt/ros/jazzy/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=SHM
unset WAYLAND_DISPLAY; export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
OUT="/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/cs113_quick_tmp/out2"
mkdir -p "$OUT"; rm -rf /tmp/qs_home; mkdir -p /tmp/qs_home; export HOME_TEST=/tmp/qs_home
echo "=== setup_copy"
mkdir -p $HOME_TEST/cs113_ws/src
cd "/mnt/c/Users/Ataulah Shah/Downloads/vieopro/Untitled project/ros2_ws/src"
cp -r cs113_arm_description $HOME_TEST/cs113_ws/src/
ls $HOME_TEST/cs113_ws/src
cd $HOME_TEST/cs113_ws && colcon build --symlink-install > "$OUT/build.txt" 2>&1; tail -2 "$OUT/build.txt"
source $HOME_TEST/cs113_ws/install/setup.bash
Xvfb :92 -screen 0 1600x900x24 -nolisten tcp < /dev/null > /dev/null 2>&1 &
sleep 2; export DISPLAY=:92
setsid ros2 launch cs113_arm_description gazebo.launch.py rviz:=false < /dev/null > "$OUT/gazebo.txt" 2>&1 & GPID=$!
for i in $(seq 1 90); do sleep 2; grep -q "Configured and activated arm_controller" "$OUT/gazebo.txt" && break; done; sleep 4
echo "=== pose_home (newlines)"
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [0.00, 0.00, 0.00, 0.00, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null 2>&1 | tail -1
echo "=== pose_ready (newlines)"
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [0.00, 0.35, 1.05, 1.40, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null 2>&1 | tail -1
echo "=== pose_reach (newlines)"
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [0.00, 1.14, 1.34, 0.67, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null 2>&1 | tail -1
echo "=== pose_left (newlines)"
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [1.57, 1.10, 1.35, 0.70, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null 2>&1 | tail -1
echo "=== pose_diagonal (newlines)"
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [0.60, 0.50, 0.90, 0.60, 0.80], time_from_start: {sec: 3}}]}}" < /dev/null 2>&1 | tail -1
echo "=== pose_home (joined with spaces)"
timeout 40 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{   trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],   points: [{positions: [0.00, 0.00, 0.00, 0.00, 0.00], time_from_start: {sec: 3}}]}}" < /dev/null 2>&1 | tail -1
timeout 20 ros2 topic echo /joint_states --once --no-daemon --field position < /dev/null 2>/dev/null | grep array
kill -INT -$GPID; sleep 5; pkill -f "gz sim"; pkill -f rviz2; pkill Xvfb; rm -rf /tmp/qs_home; echo ALL_DONE
