# CS-113 • Gazebo Harmonic and RViz2

ROS 2 Jazzy • Ubuntu 24.04 • motor appearance update

![Native Gazebo and RViz2 captures](doc/urdf_preview.png)

## Start here

The archive contains the `src` directory of a colcon workspace. Extract the entire
archive to a new workspace whose path contains no spaces, for example `~/cs113_ws`.
Start in that workspace, not inside the package. With ROS 2 Jazzy, colcon, xacro,
RViz2, ros_gz, gz_ros2_control and the ROS 2 controller packages installed:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select cs113_arm_description
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch cs113_arm_description gazebo.launch.py rviz:=true
```

To use RViz2 with joint sliders instead of Gazebo, start a separate display-only
session with `ros2 launch cs113_arm_description display.launch.py`. Do not start
both joint publishers on the same ROS graph. The Gazebo world by itself contains
the ground and the cube. The robot is spawned separately by the launch file.

If spawning waits on the description, first check `gz model --list` in a terminal
with the same workspace and environment sourced. Only if the world is running
and `cs113_arm` is absent, use the explicit description path:

```bash
share=$(ros2 pkg prefix --share cs113_arm_description)
robot_xml=$(xacro "$share/urdf/cs113_arm.urdf.xacro" sim_mode:=gz)
ros2 run ros_gz_sim create -world cs113_world -name cs113_arm -allow_renaming=false -string "$robot_xml"
```

## Visual and physical models

* Seven installed motors use four textured COLLADA visual assets. They share
  `meshes/visual/CS113_Actuator_labels.png`. Keep the image beside the meshes.
* The two 180-degree MG996R visuals use the visible external surfaces of the
  SOLIDWORKS servo, including the mounting ears, spline, leads and side labels.
  These are display geometry, not a watertight collision surface.
* The waist PG5, both shoulder PG19 drives, elbow PG19 and the short wrist motor
  retain the fitted project's stepper geometry. The dark stators, silver caps
  and nameplates match the CAD appearance. These are not manufacturer STEP files.
* Seven additional self-colored COLLADA meshes preserve the structural paint on
  links that also carry motors. Their triangles are taken from the unchanged
  SOLIDWORKS exports. This avoids RViz2 replacing a child material with the first
  color assigned to a link. The two finger instances retain the painted STL.
* The full-detail closed STL proxies remain available for offline solid sweeps.
  All 16 collision elements, joint origins, limits, inertias and controller
  settings are unchanged. Motor appearance is independent of the physical model.
* The CAD-side generator requires the separate source CAD project to regenerate
  geometry. Normal ROS use needs only this workspace. Keep the pre-exported
  actuator DAE assets and label image when regenerating the model description.

## Test status

The model was inspected in Gazebo Sim 8.15 and RViz2 on ROS 2 Jazzy. Xacro
expansion was checked for none, gz, mock and classic. Legacy and mock modes
were not tested live. No physical hardware is required or validated.

This is a visual revision. An earlier unloaded simulation test measured a zero
opening when 50 mm was commanded. The gripper issue has not been fixed or retested
by this update. The pick-and-place program is an example, not a validated grasp.
The effort and speed inputs are nominal limits, not proof of real performance.

## Asset provenance

* [Community MG996R geometry](https://github.com/uunaign/Electronic-component-library/blob/main/Actuators/Servos/MG996R/MG996R.stp)
* [TowerPro product photo used for the servo label](https://towerpro.com.tw/wp-content/uploads/2014/08/MG996R-3b.jpg)
* [STEPPERONLINE logo used with the project part numbers](https://www.omc-stepperonline.com/image/cache/catalog/logo-stepperonline-576px-576x100.png)

Trademarks belong to their respective owners. Check third-party asset terms before redistribution.

## Joint reference

Frames follow REP-103 (x forward, y left, z up); the zero pose is the arm straight up.

| Joint | Type | Parent → child | Origin in parent | Axis | Limits | Effort | Velocity | Actuator (real part) |
|---|---|---|---|---|---|---|---|---|
| `waist_joint` | revolute | base_link → turret_link | z 0.080 m | z | −180…180° | 1.68 N·m | 6.07 rad/s | StepperOnline 17HS15-1684S-PG5 (NEMA17 + 5.18:1) |
| `shoulder_joint` | revolute | turret_link → upper_arm_link | z 0.160 m (L1) | y | −30…110° | 6.0 N·m | 1.64 rad/s | 2 × StepperOnline 17HS19-1684S-PG19 (NEMA17 + 19.19:1), one per cheek |
| `elbow_joint` | revolute | upper_arm_link → forearm_link | z 0.1907 m (L2) | y | −10…90° | 3.0 N·m | 1.64 rad/s | StepperOnline 17HS19-1684S-PG19 |
| `wrist_pitch_joint` | revolute | forearm_link → wrist_link | z 0.1404 m (L3) | y | −90…90° | 1.08 N·m | 7.48 rad/s | TowerPro MG996R @ 6 V |
| `wrist_roll_joint` | revolute | wrist_link → gripper_base_link | z 0.048 m | z | −180…180° | 0.16 N·m | 31.4 rad/s | StepperOnline 17HS08-1004S pancake, direct |
| `left_finger_joint` | prismatic | gripper_base_link → left_finger_link | 0 | +y | 0…25 mm | 53.9 N | 0.075 m/s | MG996R + Ø20 mm pinion (m1, z20) on two racks |
| `right_finger_joint` | prismatic | gripper_base_link → right_finger_link | 0, yaw 180° | +y | 0…25 mm | 53.9 N | 0.075 m/s | (same servo) |
| `tool0_joint` | fixed | gripper_base_link → tool0 | z 0.052 m | – | – | – | – | – |
