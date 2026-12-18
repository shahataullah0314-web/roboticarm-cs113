# CS-113 Robotic Arm — SOLIDWORKS redesign + ROS 2 (Gazebo Harmonic & RViz2)

A 5-DOF educational robot arm with a two-finger parallel gripper, redesigned in **SOLIDWORKS 2023** around real
catalogue actuators (StepperOnline NEMA17 planetary gear motors, a NEMA17 pancake stepper and TowerPro MG996R
servos) and turned into a **ROS 2 Jazzy** description package that runs in **RViz2** and **Gazebo Harmonic** with
**ros2_control**.

![CS-113 arm assembly](media/06_Portfolio_Selects/CS113_02_Assembly_Isometric.png)

| Gazebo Harmonic | RViz2 with joint sliders |
|---|---|
| ![Gazebo](media/02_Gazebo_Harmonic/01_Gallery_5_Poses_x_12_Views/CS113_Gazebo_02_ready_view01.png) | ![RViz2](media/03_RViz2/CS113_RViz2_display_launch_with_joint_sliders.png) |

## Highlights

- **CAD**: 12 unique parts, 16 instances, 43 mates, driven by named dimensions (`cad/design_parameters.json`).
  STEP files of every part and of the assembly are included.
- **Real actuators**: 17HS15-1684S-PG5 (waist), 2 x 17HS19-1684S-PG19 (shoulder), 17HS19-1684S-PG19 (elbow),
  17HS08-1004S (wrist roll), MG996R (wrist pitch and gripper). URDF effort and velocity limits come from their datasheets.
- **ROS 2 package** `cs113_arm_description`: URDF/Xacro (RViz-only, mock hardware, Gazebo Harmonic, Gazebo Classic),
  textured meshes, ros2_control with `joint_state_broadcaster` and two `JointTrajectoryController`s, a Gazebo world
  and a Python pick-and-place demo.
- **Verified**: forward kinematics from `tf2_echo` matches a hand calculation to the millimetre; 8,580 + 456 sampled
  poses showed no link-to-link collision; all five arm joints reach commanded poses in Gazebo.
- **Documentation**: a beginner quick-start guide, a full technical guide with real terminal output, dimensioned drawings
  and over 1,000 screenshots.

## Quick start (Ubuntu 24.04, ROS 2 Jazzy)

```bash
sudo apt install -y ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-ros-gz ros-jazzy-gz-ros2-control
mkdir -p ~/cs113_ws/src
cp -r ros2_ws/src/cs113_arm_description ~/cs113_ws/src/      # run inside this repository
cd ~/cs113_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash

ros2 launch cs113_arm_description display.launch.py           # RViz2 + joint sliders
ros2 launch cs113_arm_description gazebo.launch.py            # Gazebo + controllers + RViz2
ros2 run cs113_arm_description arm_demo.py --ros-args -p use_sim_time:=true   # pick-and-place demo
```

Move the arm from a second terminal (five angles in radians: waist, shoulder, elbow, wrist pitch, wrist roll):

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [0.00, 0.35, 1.05, 1.40, 0.00], time_from_start: {sec: 3}}]}}"
```

> **Windows / WSL2 users:** if the robot never spawns in Gazebo or nodes cannot see each other, run
> `export FASTDDS_BUILTIN_TRANSPORTS=SHM` in every terminal (UDP discovery does not work with WSL mirrored networking),
> and keep the workspace in a path **without spaces**. See the quick-start guide for step-by-step instructions.

## Documentation

| Document | What it covers |
|---|---|
| [`docs/CS113_ROS2_Quick_Start_Guide.pdf`](docs/CS113_ROS2_Quick_Start_Guide.pdf) | 10 pages for ROS 2 beginners: setup, RViz2, Gazebo, ready-made pose commands, demo, troubleshooting |
| [`docs/CS113_ROS2_Technical_Guide.pdf`](docs/CS113_ROS2_Technical_Guide.pdf) | 48 pages: architecture, kinematics, units and scales, dimensioned drawings, every file and command with real output |
| [`docs/CS113_Robotic_Arm_Complete_Report.pdf`](docs/CS113_Robotic_Arm_Complete_Report.pdf) | 72-page illustrated report: design review, parts, actuators, Gazebo/RViz2 galleries, code |
| [`docs/DESIGN_REVIEW.md`](docs/DESIGN_REVIEW.md) | Problems in the original design, fixes, actuator torque/speed, stability, motion verification |
| [`ros2_ws/src/cs113_arm_description/README.md`](ros2_ws/src/cs113_arm_description/README.md) | Package details, joint reference, asset provenance |

## Robot at a glance

| Joint | Type / axis | Limits | Actuator | Effort | Velocity |
|---|---|---|---|---|---|
| waist | revolute, z | -180 .. 180 deg | 17HS15-1684S-PG5 (NEMA17 + 5.18:1) | 1.68 N·m | 6.07 rad/s |
| shoulder | revolute, y | -30 .. 110 deg | 2 x 17HS19-1684S-PG19 (NEMA17 + 19.19:1) | 6.0 N·m | 1.64 rad/s |
| elbow | revolute, y | -10 .. 90 deg | 17HS19-1684S-PG19 | 3.0 N·m | 1.64 rad/s |
| wrist pitch | revolute, y | -90 .. 90 deg | TowerPro MG996R | 1.08 N·m | 7.48 rad/s |
| wrist roll | revolute, z | -180 .. 180 deg | 17HS08-1004S pancake | 0.16 N·m | 31.4 rad/s |
| fingers (2) | prismatic, y | 0 .. 25 mm each | MG996R + rack and pinion | 53.9 N | 0.075 m/s |

Link lengths L1 / L2 / L3 = 160 / 190.7 / 140.4 mm, tool 100 mm, reach 431 mm from the shoulder axis,
tool height 671 mm at the zero pose, total mass 5.27 kg, recommended payload up to 0.2 kg.

## Repository layout

```
cad/
  solidworks/            SOLIDWORKS 2023 parts and CS113_Arm_Assembly.SLDASM
  step/                  STEP export of every part and the assembly
  design_parameters.json kinematics, limits, colours (single source for CAD and URDF)
  build_scripts/         SOLIDWORKS API helper scripts, reports, STL exports (mm)
  _superseded/           earlier placeholder actuator parts (kept for history)
ros2_ws/src/cs113_arm_description/   ROS 2 package (URDF/Xacro, meshes, launch, config, worlds, rviz, demo)
docs/                    PDF guides, design review, images, portfolio case study
tools/                   package validation, collision sweep, screenshot/guide pipeline
media/                   1,000+ PNG renders and screenshots (CAD views, Gazebo, RViz2, code, dimensioned drawings)
```

## Status and known issues

- Tested on Ubuntu 24.04 (WSL2) with ROS 2 Jazzy and Gazebo Sim 8.15. Gazebo Classic and mock-hardware modes were
  checked by Xacro expansion only.
- **Gripper:** in Gazebo the finger joints stay at 0 mm although the gripper controller reports success, so the
  pick-and-place demo does not actually lift the cube yet. Likely causes are described in the technical guide.
- This is a design concept checked for geometry, kinematics, interference, torque and stability. No physical
  hardware has been built or tested; effort and speed limits are nominal catalogue values.

## License

- **Software** (ROS 2 package code, launch files, scripts, tools): [BSD 3-Clause](LICENSE).
- **CAD models, drawings, documentation and media** created for this project: [CC BY 4.0](LICENSE-CC-BY-4.0.md).
- **Third-party material** (the community MG996R servo geometry, product names, logos and the label texture) is
  **not** covered by these licenses. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Credits

Redesign, CAD, ROS 2 package and simulation: **Ataullah Shah**. Based on the CS-113 Robotic Arm progress report and
the original team design from the Mechatronics Department, UET Peshawar.
