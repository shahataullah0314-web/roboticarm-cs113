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
  poses showed no link-to-link collision; all five arm joints reach commanded poses in Gazebo; the gripper opens and
  closes on command and the pick-and-place demo lifts the 40 mm cube and sets it down 1 mm from its target.
- **Conveyor colour sorting**: a camera reads the colour of boxes on a conveyor and the arm puts the blue, red and
  black ones into bins that stand on their own conveyors. 93 boxes sorted in simulation tests with no misread colour,
  missed grasp or box outside its bin.
- **Documentation**: a beginner quick-start guide, a full technical guide with real terminal output, dimensioned drawings
  and over 1,000 screenshots.

## Quick start (Ubuntu 24.04, ROS 2 Jazzy)

New to ROS 2, or setting up a new computer (including Windows with WSL)? Follow
[`docs/CS113_ROS2_Quick_Start_Guide.pdf`](docs/CS113_ROS2_Quick_Start_Guide.pdf). With ROS 2 Jazzy already installed:

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui
cd ~ && git clone --depth 1 --filter=blob:none --sparse https://github.com/shahataullah0314-web/roboticarm-cs113.git
cd ~/roboticarm-cs113 && git sparse-checkout set ros2_ws cad docs tools
cd ~/roboticarm-cs113/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

### Short commands: `cs113`

One-time: `echo "alias cs113='$HOME/roboticarm-cs113/cs113.sh'" >> ~/.bashrc && source ~/.bashrc`

```bash
cs113 gz_sim                        # terminal 1: Gazebo + RViz2
cs113 setup_point_loc_p 0.26 0 0    # terminal 2: pick point (x forward, y left, z = 0, metres)
cs113 setup_point_loc_d 0 0.26 0    # drop point
cs113 ad_bx bin1                    # optional: open tray (inner 14 x 14 cm) on the drop point
cs113 demo                          # put the cube on the pick point, fetch it, drop it (into the tray)
cs113 ad_obj obj1 0.20 -0.15        # extra 4 x 4 x 4 cm object; cs113 obj_sz 1 2 1 resizes it (cm)
cs113 gz_belt                       # terminal 1: the conveyor scene (instead of gz_sim)
cs113 sort                          # terminal 2: sort boxes by colour until Ctrl+C (cs113 sort 20: stop after 20)
cs113 fast                          # RViz2 + joint sliders without Gazebo, 10 fps (cs113 rviz: 30 fps)
cs113 help                          # all commands
```

For the demo, keep each point 0.24 to 0.31 m from the base: one axis up to ±0.31, equal diagonal up to ±0.219.
The point commands accept 0.22 to 0.32 m, but the demo checks every arm pose and refuses unreachable motion
before moving. Objects must fit the gripper: smallest side ≤ 4 cm, largest ≤ 8 cm, height ≤ 6 cm.
Command guide: [`docs/CS113_My_Commands.pdf`](docs/CS113_My_Commands.pdf)
(slides: [`docs/CS113_My_Commands.pptx`](docs/CS113_My_Commands.pptx)).

### Conveyor colour sorting

![Conveyor colour sorting in Gazebo](docs/CS113_Belt_Sorting.gif)

```bash
cs113 gz_belt                       # terminal 1: arm, four conveyors, three coloured bins, camera
cs113 sort                          # terminal 2: starts the boxes and the arm; Ctrl+C stops
cs113 sort 20 --full 8 --mix 0.5    # 20 boxes, 8 per bin, half of the boxes blue/red/black
cs113 sort --help                   # all settings: speed, distance between boxes, colour mix, boxes per bin
```

- Boxes appear by themselves on the front conveyor in random colours. A camera above it reads each colour.
- Blue, red and black boxes are stopped at the arm and placed in the bin of that colour (blue left, red back, black right).
- Every other colour is ignored: it falls off the end and disappears 2 s later.
- A full bin (4 boxes, or `--full 1` to `8`) is driven to the end of its own conveyor, falls off and disappears 2 s
  later; the same conveyor then brings a new empty bin.

The scene is [`cs113_belt.sdf`](cs113_belt.sdf) and the program is [`cs113_sort.py`](cs113_sort.py). Run one scene at a
time: stop `cs113 gz_sim` before `cs113 gz_belt`.

### Long commands (same package)

```bash
ros2 launch cs113_arm_description display.launch.py           # RViz2 + joint sliders
ros2 launch cs113_arm_description gazebo.launch.py            # Gazebo + controllers + RViz2
ros2 run cs113_arm_description arm_demo.py --ros-args -p use_sim_time:=true   # pick-and-place demo (second terminal)

ros2 run cs113_arm_description cube_task.py where            # where is the cube? (prints the pick command)
ros2 run cs113_arm_description cube_task.py pick             # pick it up where it is (or: pick X Y)
ros2 run cs113_arm_description cube_task.py place 0.0 0.26   # drop it at any X Y 0.22–0.30 m from the robot
ros2 run cs113_arm_description cube_task.py home             # arm straight up
```

`cube_task.py` reads the live cube position from Gazebo, so you can drag the cube to a new spot and pick it from
there; `place` prints the measured landing spot (`Dropped here: cube at x = 0.000 m, y = 0.260 m`).

Add `gui:=false` to run Gazebo without its window. The demo reports every step, stops with exit code 1 when a goal
fails, and confirms the grasp from the measured finger positions (`cube grasped: pads stopped at 40.0 mm`).

Move the arm from a second terminal (five angles in radians: waist, shoulder, elbow, wrist pitch, wrist roll):

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [waist_joint, shoulder_joint, elbow_joint, wrist_pitch_joint, wrist_roll_joint],
  points: [{positions: [0.00, 0.35, 1.05, 1.40, 0.00], time_from_start: {sec: 3}}]}}"
```

Open the gripper (`0.0` closes it):

```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{
  trajectory: {joint_names: [left_finger_joint, right_finger_joint],
  points: [{positions: [0.024, 0.024], time_from_start: {sec: 2}}]}}"
```

> **Windows / WSL2 users:** if the robot never spawns in Gazebo or nodes cannot see each other, run
> `export FASTDDS_BUILTIN_TRANSPORTS=SHM` in every terminal (UDP discovery does not work with WSL mirrored networking),
> and keep the workspace in a path **without spaces**. See the quick-start guide for step-by-step instructions.

## Documentation

| Document | What it covers |
|---|---|
| [`docs/CS113_My_Commands.pdf`](docs/CS113_My_Commands.pdf) | 4 pages: every short `cs113` command, pick/drop points and their limits, trays and objects, tested examples, conveyor colour sorting, first-time setup (slides: [`docs/CS113_My_Commands.pptx`](docs/CS113_My_Commands.pptx)) |
| [`docs/CS113_ROS2_Quick_Start_Guide.pdf`](docs/CS113_ROS2_Quick_Start_Guide.pdf) | 13 pages for beginners on a new computer: install Ubuntu (WSL on Windows), ROS 2 Jazzy and Gazebo, download and build this project, then RViz2, Gazebo, poses, gripper, demo, troubleshooting |
| [`docs/CS113_ROS2_Technical_Guide.pdf`](docs/CS113_ROS2_Technical_Guide.pdf) | 50 pages: architecture, kinematics, units and scales, dimensioned drawings, every file and command with real output |
| [`docs/CS113_Robotic_Arm_Complete_Report.pdf`](docs/CS113_Robotic_Arm_Complete_Report.pdf) | 74-page illustrated report: design review, parts, actuators, Gazebo/RViz2 galleries, gripper test, code |
| [`docs/GRIPPER_FIX_VERIFICATION.md`](docs/GRIPPER_FIX_VERIFICATION.md) | Why the fingers did not move in Gazebo, the fix, and the measured before/after tests |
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
| fingers (2) | prismatic, y | 0 .. 25 mm each (Gazebo stops -1 .. 26 mm) | MG996R + rack and pinion | 53.9 N | 0.075 m/s |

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
cs113.sh                 short commands; cs113_custom.py, cs113_objects.py, cs113_sort.py and cs113_belt.sdf belong to it
docs/                    PDF guides, design review, images, portfolio case study
tools/                   package validation, collision sweep, Gazebo gripper test, screenshot/guide pipeline
media/                   1,000+ PNG renders and screenshots (CAD views, Gazebo, RViz2, code, dimensioned drawings)
```

## Status and known issues

- Tested on Ubuntu 24.04 (WSL2) with ROS 2 Jazzy and Gazebo Sim 8.15: RViz2 display, Gazebo with and without its
  window, mock hardware and the pick-and-place demo. Gazebo Classic (not available on Jazzy) was checked by Xacro
  expansion only.
- Conveyor colour sorting was tested on 1 Jan 2027 with the same setup, with and without the Gazebo window. It is a
  simulation demo: the belts are driven by Gazebo's TrackController, and a bin that fell off is emptied and put back on
  its conveyor as the new one.
- **Gripper, fixed 18 Dec 2026:** earlier versions left the fingers at 0 mm in Gazebo while the controller reported
  success. The fingers rested on their 0 mm joint limit, which Gazebo's DART engine holds. The finger joints now
  have 1 mm of simulated over-travel, and every joint has a goal tolerance. See
  [`docs/GRIPPER_FIX_VERIFICATION.md`](docs/GRIPPER_FIX_VERIFICATION.md) for the measurements, and run
  `tools/gazebo_gripper_test.py` to repeat them.
- RViz2 and mock hardware also work from a workspace path containing spaces; for Gazebo use a path without spaces.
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
