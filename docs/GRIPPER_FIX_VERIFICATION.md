# Gripper fix: cause, fix and measurements (18 Dec 2026)

Environment: Ubuntu 24.04 (WSL2), ROS 2 Jazzy, Gazebo Sim 8.15 (DART physics), gz_ros2_control 1.2.20,
joint_trajectory_controller 4.42.

## Symptom

In Gazebo both finger joints stayed at 0.000 m while `gripper_controller` reported `SUCCEEDED`, so the
pick-and-place demo never lifted the cube.

![Before the fix: 50 mm commanded, 0 mm measured](CS113_gripper_opening_test.png)

## Cause (measured)

1. **Fingers resting on their joint limit.** Both finger joints start at exactly 0 m, which is also their lower
   limit; one even started at -7.8e-17 m, a rounding error past it. gz_ros2_control turns a position command into
   a joint velocity command. While a joint sits on or past its limit, Gazebo's DART engine applies the
   joint-limit constraint instead of that velocity command, so the finger never leaves the limit. A finger that
   is closed exactly onto 0 mm during a run gets pinned the same way.
2. **No goal tolerances.** `config/controllers.yaml` had none, so JointTrajectoryController reported success
   whether or not the joints arrived.

## Fix

* In the `gz` and `classic` simulation modes the finger joint limits are -0.001 to 0.026 m, 1 mm beyond the
  0 to 25 mm travel (`FINGER_SIM_OVERTRAVEL_MM` in `tools/generate_from_cad.py`). The controllers, the
  ros2_control interfaces and the RViz2/mock description still use exactly 0 to 0.025 m. The real gripper is
  unchanged.
* Goal tolerances in `config/controllers.yaml`: 0.02 rad for the arm joints and 0.005 m per finger. The finger
  tolerance still lets an object stop the pads short of the target.
* `scripts/arm_demo.py` closes to 0.017 m per finger on the 40 mm cube (3 mm squeeze). It checks the measured pad
  gap and stops with exit code 1 on any rejected or failed goal.
* The finger damping (1 N·s/m) and friction (0.1 N) are unchanged; they were not the cause.

## Measurements

Same test for every variant: four gripper cycles 25 → 0 → 25 → 0 mm at the home pose, then the 13-step
pick-and-place. The cube position comes from `gz model -m target_cube -p`.

| Variant | Finger cycles (left / right) | Cube lifted | Cube placed |
|---|---|---|---|
| Original package | never moved (0 / 0 mm), action reported success | no | no |
| Finger damping and friction removed | right finger moved, left stayed at 0 mm | – | – |
| Higher velocity limit, no finger collision, or heavier fingers | never moved | – | – |
| External patch: damping 0.01 / friction 0.001, finger box collision, `position_proportional_gain` 0.5, 1 mm gripper tolerance | never moved; every open returned -5 | no | no (arm blocked 8.5° at the grasp pose) |
| **1 mm limit margin only** (original damping and friction) | 25/25, 0/0, 25/25, 0/0 mm, result 0 | yes, z = 0.108 m | yes, (-0.001, 0.260) m |
| **Final package** (margin + goal tolerances + new demo) | 25/25, 0/0, 25/25, 0/0 mm, result 0 | yes, z = 0.108 m | yes, (-0.001, 0.260) m |

Notes on the external patch:

* Its gain setting does take effect (read back as 0.5 from the `gz_ros_control` node).
* Its goal tolerance makes the failure visible.
* The fingers still never moved, because the limit pinning was not addressed.
* A 1 mm gripper tolerance would also fail every grasp: the 40 mm cube stops the pads 20 mm short of a 0 mm
  command.
* Collision between palm and fingers is not involved. Links of one model do not collide in Gazebo unless
  `self_collide` is enabled, and removing the finger collision entirely did not make the fingers move.

Final demo run (headless Gazebo, `arm_demo.py`): all 13 steps succeeded, `cube grasped: pads stopped at 40.0 mm`.
The cube moved from (0.260, 0.000, 0.020) m to (-0.001, 0.260, 0.020) m. The same run with the Gazebo window and
RViz2 open, mock hardware, and a workspace path containing a space (RViz2 and mock) also passed.

![After the fix: commanded and measured jaw gap during one open/close cycle](CS113_gripper_opening_test_after_fix.png)

The measured gap trails the command by at most 2.3 mm while moving (the position loop of gz_ros2_control) and settles at 50.0 mm and 0.0 mm.

![After the fix: the cube held between the pads and lifted](CS113_gripper_grasp_verified.png)

## Reproduce

```bash
ros2 launch cs113_arm_description gazebo.launch.py gui:=false rviz:=false
# second terminal, same workspace sourced:
python3 tools/gazebo_gripper_test.py --out gripper_test_report.json
```

The test prints one JSON line per step and writes a report with `cycles_pass`, `cube_lifted` and `cube_placed`.
Run it on a fresh simulation, because the pick-and-place part expects the cube at its start position.
