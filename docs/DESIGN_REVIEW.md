# CS-113 Robotic Arm – Design Review and Redesign

Redesigned in SOLIDWORKS 2023 (files open in your version). Every part was rebuilt from scratch with driving dimensions;
the original files in the zip were used only as reference. The motors and servos are now modelled after the real
catalogue parts (StepperOnline NEMA17 gear motors and pancake stepper, TowerPro MG996R), and the simulation uses
their real torque and speed.

| Original (from the zip) | Redesign in SOLIDWORKS (real actuators) |
|---|---|
| ![original](original_design.jpg) | ![redesign](cad_assembly_real_motors.png) |

## 1. Problems found in the original design

| # | Problem | Evidence (measured in SOLIDWORKS) | Fix in the redesign |
|---|---|---|---|
| 1 | Gripper files unusable | `end effector`, `joint`, `supp`, `tri`, `gripper.SLDASM` last saved in SOLIDWORKS **2026**, cannot open in 2023; `Part5.SLDPRT` is empty | New gripper (palm, fingers, servo) built in 2023 |
| 2 | CAD and MATLAB model disagree | CAD link lengths 148 / 219.4 / 153.5 mm vs report 160 / 190.7 / 140.4 mm | Link lengths set exactly to the report values (L1 = 160, L2 = 190.7, L3 = 140.4 mm); tool length 100 mm (Simulink gripper ≈ 0.1002 m) |
| 3 | Shoulder interference | Upper arm 70 mm wide in a housing slot of 75.2 − 2×3.2 = 68.8 mm → 1.2 mm overlap | Upper arm 50 mm in a 52 mm yoke (1 mm each side); forearm 36 mm in a 38 mm fork; wrist 20 mm in a 26 mm fork |
| 4 | Axes do not intersect | Shoulder axis 3 mm from the waist axis; arm mid-plane 3.4 mm off centre | All axes intersect / are coplanar by construction (clean kinematics for IK) |
| 5 | Holes not concentric with link ends | Elbow holes 0.69 mm (upper arm) and 0.55 mm (forearm) off the end arcs | Holes driven by the same dimension as the arcs; equations tie them to L2/L3 |
| 6 | No real waist joint | 227 mm housing slides directly on the base plate, no bearing or shaft | Ø150 slewing/lazy-susan ring, turntable disc, hub on the waist gearbox shaft |
| 7 | Tipping risk | 360° waist placed 51.5 mm from the edge of a 286.5 × 176.7 mm plate, reach ≈ 0.43 m | Square 260 × 260 base, waist centred; stability factor ≈ 2.9 unbolted (arm horizontal + 0.2 kg) |
| 8 | Shoulder sweep blocked | Upper arm swings inside a closed box housing | Open yoke turret; shoulder clears the turret up to ±136° |
| 9 | No materials | Masses read ≈ 0.0002 kg → inertias useless for Gazebo | Materials assigned (ABS links, 6061 base, steel ring, catalogue-mass actuators) |
| 10 | No drive train | No motor mounts, shafts or bearings | Real catalogue actuators (section 5): NEMA17 planetary gear motors at waist, shoulder (two) and elbow, MG996R at wrist pitch and gripper, 17HS08 pancake stepper at wrist roll; Ø22 bores take the gearbox pilots, 4 × M3 on PCD 28 |
| 11 | Shoulder under-powered with one NEMA17 gear motor | Static torque, arm horizontal: 2.83 N·m empty, 3.67 N·m with 0.2 kg — a NEMA17 planetary gearbox may carry 3 N·m continuously | Dual shoulder drive: second 17HS19-1684S-PG19 on the left cheek (mirror-patterned M3 holes), 6 N·m total; also centres the turret's centre of mass |

## 2. Kinematics and limits

| Joint | Axis | Origin | Limits | Source |
|---|---|---|---|---|
| waist | z | 80 mm above ground | ±180° | report: full 360° |
| shoulder | y | L1 = 160 mm | −30…+110° | team Simulink (140° span = paper table) |
| elbow | y | L2 = 190.7 mm | −10…+90° | team Simulink (100° span = paper table) |
| wrist pitch | y | L3 = 140.4 mm | ±90° | paper: 180° tilt |
| wrist roll | z | 48 mm | ±180° | paper: 360° rotation |
| fingers | ±y | – | 0…25 mm each (0–50 mm opening) | redesign |

Reach from the shoulder axis: 190.7 + 140.4 + 100 = 431 mm. Height at the zero pose: 671 mm (tool point).

## 3. Actuators: real torque and speed

The original project files name no motors (only DRV8825, TMC2209 and TB6600 stepper-driver datasheets), so the
"real" force and motion are those of the catalogue parts below. The same numbers are the URDF effort/velocity limits
(`CAD_Redesign/design_parameters.json` → `joint_actuation`), so Gazebo can only do what the motors can.

| Joint | Actuator | Output torque | Output speed |
|---|---|---|---|
| waist | StepperOnline 17HS15-1684S-PG5: NEMA17 40 mm (0.36 N·m) + 5.18:1 planetary, 90 % | 1.68 N·m | 6.07 rad/s |
| shoulder | 2 × StepperOnline 17HS19-1684S-PG19: NEMA17 48 mm (0.52 N·m) + 19.19:1, 80 % | 2 × 3.0 = 6.0 N·m (gearbox-limited) | 1.64 rad/s |
| elbow | 1 × 17HS19-1684S-PG19 | 3.0 N·m (gearbox-limited) | 1.64 rad/s |
| wrist pitch | TowerPro MG996R @ 6 V | 1.08 N·m (11 kgf·cm stall) | 7.48 rad/s (0.14 s/60°) |
| wrist roll | StepperOnline 17HS08-1004S pancake, direct drive | 0.16 N·m | 31.4 rad/s |
| gripper | MG996R + m1 z20 pinion (r = 10 mm) on two racks | 53.9 N per finger | 0.075 m/s per finger |

Stepper output torque $\tau = \min(\tau_{hold}\,i\,\eta,\ \tau_{gearbox})$: for the PG19,
$0.52 \times 19.19 \times 0.80 = 7.98$ N·m exceeds the gearbox's 3 N·m continuous rating (5 N·m momentary), so 3 N·m
per motor is used. Speeds assume 300 rpm at the motor (24 V supply, microstepping driver, ≈ 80 % of holding torque):
$\omega = 300 \cdot 2\pi / 60 / i$. Finger force $F = \tau / (2r)$; 25 mm of stroke needs 143° of servo travel.

## 4. Masses, required torque, stability

Link masses (kg): base 2.520 (fixed), turret 1.464, upper arm 0.801, forearm 0.160, wrist 0.182, gripper 0.121,
fingers 2 × 0.011 → moving mass 2.751 kg, total 5.271 kg.

Worst-case static gravity torque over the whole joint range ($\tau = g\sum m_i r_i$, sampled):

| Joint | Empty | 0.05 kg (demo cube) | 0.2 kg | Available | Margin at 0.2 kg |
|---|---|---|---|---|---|
| shoulder | 2.83 N·m | 3.04 N·m | 3.67 N·m | 6.0 N·m | 1.6 |
| elbow | 0.72 N·m | 0.84 N·m | 1.19 N·m | 3.0 N·m | 2.5 |
| wrist pitch | 0.15 N·m | 0.20 N·m | 0.35 N·m | 1.08 N·m (stall) | 3.1 |

Recommended payload: up to 0.2 kg. With a single shoulder gear motor the arm could not hold itself horizontal with the
demo cube (3.04 N·m > 3 N·m), which is why the shoulder is driven from both sides.

Tipping (arm horizontal over a base edge, 0.2 kg payload): restoring 0.517 kg·m vs overturning 0.181 kg·m → factor ≈ 2.9
without bolts and without electronics weight in the base (≈ 6 towards a corner).

## 5. Motion verification

- SOLIDWORKS: 16 components, 43 mates, 0 mate errors; interference detection in the saved pose = 0.
  The new actuators sit exactly where the interfaces put them (placement difference to the old envelopes: 0.000 mm).
- Mesh sweep with the new motor meshes (`_tools/collision_sweep.py`, 1 mm voxels, penetration > ≈ 2 mm flagged):
  8,580 arm poses (shoulder × elbow × wrist pitch, fingers open/closed, waist 0°/45°) + 456 wrist pitch × roll × finger poses:
  **0 contacts between the arm links**. Positive controls (wrist 150°, elbow 170°) are detected, so the check is real.
- First contact beyond the limits: wrist ±105°, elbow +163° / −118°, shoulder ±136°.
- In 327 of the sampled poses the hand reaches down onto the robot's own base/turret, and in 588 below the table
  surface; these need the shoulder past ~70–80° with the elbow strongly bent (a workspace limit, like for any arm).
- Demo pick-and-place (`scripts/arm_demo.py`): every segment checked along its path — no contact, lowest point 13.5 mm
  above the floor, peak joint speed 44 % of the real motor limits.

## 6. Purchased parts

| Qty | Part | Where |
|---|---|---|
| 1 | StepperOnline 17HS15-1684S-PG5 (NEMA17 40 mm + 5.18:1 planetary, Ø8 shaft, 460 g) | waist, hangs under the base top plate |
| 3 | StepperOnline 17HS19-1684S-PG19 (NEMA17 48 mm + 19.19:1 planetary, Ø8 shaft, 560 g) | shoulder left + right, elbow |
| 1 | StepperOnline 17HS08-1004S (NEMA17 pancake 20 mm, Ø5 shaft, 140 g) | wrist roll, in the wrist cup (cable slot in the cup wall) |
| 2 | TowerPro MG996R (55 g) | wrist pitch (on the forearm pad), gripper (behind the palm) |
| 1 | Ø150 slewing / lazy-susan turntable bearing | waist |
| 1 | m1 20-tooth pinion + 2 racks | gripper |
| 5 | Stepper drivers (TMC2209 / DRV8825 / TB6600 as in the zip), 24 V supply; 6 V ≥ 5 A supply for the servos | base enclosure |

Parts changed for the real actuators: turret left cheek got the mirrored 4 × Ø3.4 gearbox holes, forearm servo pad
raised to 7.8 mm (MG996R ear height), wrist cup floor at 28 mm (20 mm pancake keeps its flange on the 48 mm roll plane)
plus a 16 × 9 mm cable slot, palm shaft bore deepened to 17.5 mm (20 mm pancake shaft).

## 7. Assumptions and limits

- The stepper models were drawn natively in SOLIDWORKS from the manufacturers' published dimensions (frame, lengths,
  pilot, shaft, mounting holes, connector) and given their catalogue mass; the MG996R servo geometry is based on a
  community STEP model (see THIRD_PARTY_NOTICES.md in the repository). Internal gears are not modelled.
- Motor speed for the limits is an assumed operating point (300 rpm, 24 V); torque falls at higher speed.
- Shaft-to-link torque transfer (D-flat / clamp hub) and the gripper rack-and-pinion are concept-level.
- Printed links are modelled as solid ABS (no PLA in the SOLIDWORKS library; PLA ≈ +20 % mass, infill reduces it).
- SOLIDWORKS revolute joints are left free so they can be dragged; the joint limits live in the URDF/ros2_control.
- The ROS package was validated offline (xacro in all modes, URDF parse, forward kinematics, inertias, limits = actuator
  data, file syntax) and run in ROS 2 Jazzy with Gazebo Sim 8.15 (WSL2): the gripper opens and closes on command and
  the pick-and-place demo lifts the 40 mm cube and sets it down 1 mm from its target. In Gazebo the finger joint stops
  sit 1 mm beyond the 0–25 mm travel, because the physics engine pins a position-controlled joint that rests on its limit.
- This is a design concept checked for geometry, kinematics, interference, torque and stability — not a
  production-ready or load-tested design.
