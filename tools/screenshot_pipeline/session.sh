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
OUT=/tmp/cs113_work/sim_shots
mkdir -p "$OUT"
log() { echo "$(date +%H:%M:%S) $*"; }
start_xvfb() {
  Xvfb "$1" -screen 0 1920x1080x24 -nolisten tcp < /dev/null > "$W/xvfb_$2.log" 2>&1 &
  for i in $(seq 1 30); do
    sleep 0.5
    if DISPLAY="$1" xdpyinfo >/dev/null 2>&1; then return 0; fi
  done
  log "Xvfb $1 failed"; return 1
}
cleanup() {
  log "cleanup"
  kill -INT -$GZ_PID -$RVIZ_PID 2>/dev/null
  sleep 4
  pkill -f "gz sim"; pkill -f rviz2; pkill -f robot_state_publisher; pkill -f parameter_bridge; pkill -f spawner
  sleep 1
  pkill Xvfb
}
GZ_PID=0; RVIZ_PID=0
trap cleanup EXIT
start_xvfb :99 99 || exit 1
start_xvfb :98 98 || exit 1
T0=$(date +%s)
DISPLAY=:99 setsid ros2 launch cs113_arm_description gazebo.launch.py rviz:=false < /dev/null > "$W/gz_session.log" 2>&1 &
GZ_PID=$!
for i in $(seq 1 120); do
  sleep 1
  if DISPLAY=:99 python3 $W/xtool.py list 2>/dev/null | grep -q "Gazebo Sim"; then log "gazebo window after $i s"; break; fi
done
DISPLAY=:99 python3 $W/xtool.py fit "Gazebo Sim" 1920 1080
ACTIVE=0
for i in $(seq 1 120); do
  sleep 2
  if grep -q "Configured and activated gripper_controller" "$W/gz_session.log"; then ACTIVE=1; break; fi
  if grep -q "process has died" "$W/gz_session.log"; then log "a launch process died"; grep "process has died" "$W/gz_session.log" | head -3; fi
done
log "controllers active=$ACTIVE after $(( $(date +%s) - T0 )) s"
DISPLAY=:99 python3 $W/xtool.py fit "Gazebo Sim" 1920 1080
DISPLAY=:98 setsid ros2 run rviz2 rviz2 -d $W/cs113_screens.rviz --ros-args -p use_sim_time:=true < /dev/null > "$W/rviz_session.log" 2>&1 &
RVIZ_PID=$!
for i in $(seq 1 60); do
  sleep 1
  if DISPLAY=:98 python3 $W/xtool.py list 2>/dev/null | grep -q "RViz"; then log "rviz window after $i s"; break; fi
done
DISPLAY=:98 python3 $W/xtool.py fit "RViz" 1920 1080
sleep 6
DISPLAY=:99 python3 $W/xtool.py fit "Gazebo Sim" 1920 1080
DISPLAY=:99 python3 $W/xtool.py list | head -4
if [ "$ACTIVE" = "1" ]; then
  timeout 1500 python3 $W/driver.py "$OUT"
  log "driver exit $?"
else
  DISPLAY=:99 python3 $W/xtool.py grab "$OUT/diagnostic_gazebo.png"
  tail -40 "$W/gz_session.log"
fi
log "total $(( $(date +%s) - T0 )) s"
