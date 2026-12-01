# Hardware reference: R1-7a + Dex1-1 + wrist camera

English | [中文](hardware.zh.md)

Measured data on the link, the gripper, camera calibration, coordinates and reachability. All of it was measured on the author's one unit: use it as a starting point, and measure again on different hardware.
The flow is in [workflow.md](workflow.md), operation in [runbook.md](runbook.md).

## Equipment

| Part | Model / notes |
|---|---|
| Arm | R1-7a, seven joints, connected to the computer over a serial port (USB to RS485), official [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) |
| Gripper | Dex1-1, two parallel fingers, jaw opening 0~80 mm; its motor is on the arm bus (ID 7) |
| Wrist camera | A USB RGB camera above the gripper (JR0002), used at 640×480 MJPEG |
| Scene / overhead cameras (optional) | Two USB cameras (1280×720), used only for recording and exporting a film; they take no part in perception or judgement. `auto:scene` / `auto:top` only pick cameras whose V4L name contains "UGREEN" (`src/dashboard/cam_pub.py`); for other cameras start `cam_pub` with an explicit `--source mjpeg:<device>` |
| Tabletop | White tabletop; the arm base is clamped to the front edge of the tabletop, and the items are 15~35 cm in front of the base |

## Link

| Part | How to start | Notes |
|---|---|---|
| Arm + gripper | `scripts/start_arm.sh` / `scripts/stop_arm.sh [--release]` | `slow_move -i`, the only process that touches the serial port; commands go through the FIFO `state/arm.cmd`, feedback is written in place to `state/arm.json`. Without `--release` the controller exits without sending mode 0, but once it is gone the motor command watchdog times out and the motors fall back to mode 0: stopping the controller in any way ends with torque off shortly after, so only stop it in the folded rest pose or with the arm supported |
| Wrist camera | `scripts/start_all.sh` (`dashboard.cam_pub --name wrist --source mjpeg:<device>`) | Frames are written in place to `frames/wrist.jpg` (with a frame-trailer checksum; read with `dashboard.frame_io.read_frame`) |
| Dashboard | `scripts/start_all.sh` (`dashboard.server --mode real`) | Only reads the state file and the frames |

Two hard rules:

1. **Do not rename files in the control loop / a high-frequency path.** On some machines a rename can occasionally suspend the calling process for tens of seconds (it depends on the file monitoring configured on the system). The `slow_move` loop was stuck at exactly that point, on the rename that wrote the state file; the motor watchdog timed out and the whole arm lost torque (4 times on the morning of 2026-11-20).
   Now the state file is overwritten in place with `pwrite` by a separate thread (leading and trailing sequence numbers `n` / `n2` guard against torn reads), and camera frames are also written in place + a CRC frame trailer.
2. **Only one process may use the serial port.** Two processes reading one tty at the same time steal bytes from each other: packets with CRC errors, FOC handshake failures. To probe other motor IDs use the SDK's `bin/probe_ids`; stop `slow_move` first.

## The controller slow_move

Obtained by applying `patches/r1-7a_sdk.patch` to the official SDK (how to build it: see [development.md](development.md#controller-c)).

- 50 Hz position loop. `slow_move` itself starts with kp 25 / kd 1.5; `RealArm` sets kp 60 / kd 4.5 when a Python client connects (`link.py`). At kp 25, static friction of about 1 Nm held J2 at an error of 0.04~0.05 rad; at kd 1.5, a joint turning at constant speed has a velocity ripple whose frequency is proportional to the speed
  (about 101 Hz per rad/s, an audible abnormal noise); raising it to 4.5 suppresses about 40% of it, and going higher gains very little.
- Commands (written to the FIFO, one per line): `j <q1..q7> [tau1..tau7]` all seven joints start and stop together (gravity feedforward can be attached); `tb / tp / tg` upload a whole trajectory, which the controller plays back as a spline;
  `v <speed>`, `k <kp>`, `kd <kd>`; `g <position|off>`, `go <zero offset>`, `gk`, `gv`, `gl`, `gc` for the gripper; `teach on|off` for teaching; `trace on` logs tracking data at 50 Hz; `r` / `q` release and exit / hold position and exit (after `q` the motors still fall back to mode 0 once their command watchdog times out).
- The state file `state/arm.json`: for each joint `q / dq / tau / mode / timeout / err / temp / temp_w / volt`; for the gripper `q / tau / on / cmd / target / zero / zeroed`.
- On the Python side, `RealArm` in `src/r1task/real/link.py`: `move(q)` (all joints start and stop together + gravity feedforward + an adaptive correction), `follow(path)` (`plan_timing` does the time parameterisation, then the whole path is uploaded:
  velocity limits, acceleration limits, slowing down ahead of corners, at rest at both ends), `shot()`, the gripper interface, temperature guarding (refuses to move when a drive is ≥ 72°C).

## Gripper

- It is simply **motor ID 7** on the arm bus (RS485 passed straight through the flange port), found with `probe_ids`; there are no devices at 8..14.
- Readings: **5.40 closed, 15.80 fully open** (measured by creeping to a stall at both ends at low torque), corresponding to a jaw opening of 0 .. 80 mm, treated as linear, with a positioning error of about 1 mm.
- **The zero changes after the motor is power-cycled** (2026-11-30: the two ends became −6.98 / 3.40; the travel of 10.38 did not change). So the two numbers above are readings "after homing":
  every time the controller comes up, `pipeline.ensure_arm` first calls `RealArm.home_gripper()`: open fully to a stall (fast first, then slow, about 4 s), define that point as 15.80,
  and hand the offset to `slow_move` with the `go` command; after that, `q` / `cmd` / `target` in the state file and the target of the `g` command are all post-homing numbers (the dashboard, recording and teaching need no change).
  `gripper.zeroed = false` in the state means it has not been homed since this start; `RealArm.grip()` / `.gap` home it first by themselves when they see this.
  What it looks like without homing: the program tells it to open to 15.5 and close to 4.9, it sits against the open limit without moving, every item reports 「抓空」 (Empty grasp), and the fingers stay open in the wrist photos.
- The commanded position leads the measured one by at most `gl`, and the stall torque is capped at kp × the lead. Python: `RealArm.grip(gap)` / `grasp()` / `squeeze(force)` / `open()` / `gap`.
- Grip force (in units of the motor reading): running friction with no load is 0.06, and starting needs 0.15~0.2. **Use around 0.5 for soft tubes** (1.2 pinched a crease into the facial cleanser); the value for each item is in `config/workflow.json` (currently 0.5~0.6).
- For flat things, make the opening direction of the fingers perpendicular to the flat face: gripping a flat crimped tail across its width twists it by about 90°.
- The grasp point must land on the **middle of the finger pad** (TCP); when the target is at the front edge of the fingertip, it is squeezed out as soon as the fingers close.
- For things whose head is wider than their neck (a pump-head bottle), after releasing, retreat horizontally first and then lift; otherwise the fingers scoop it up and carry it away.

## Wrist camera calibration

`config/wrist_camera.json`: intrinsics, distortion, mounting-pose correction. Obtained by scan self-calibration (`scripts/py -m r1task.real.scan <dir>` takes a set, then `-m r1task.real.calibrate <dir>`):
17 views = three heights × three bearings + 8 views that turn only the wrist / only the base. The wrist-only views are the key to separating focal length from pitch.
`r1task.real.scan` needs the controller already started (`scripts/start_arm.sh`) and ends at the folded rest pose with torque still on: park or run `scripts/stop_arm.sh --release` afterwards.

The result on the author's unit: **f = 316 px, k1 = −0.019, mounting pitch correction 1.8°**, median reprojection 2.0 px. With the same camera model and the same bracket you can use it directly at first;
do one look without acting ([runbook.md § Run](runbook.md#3-run)) to see whether localisation is right, and calibrate again if it is far off.

`config/wrist_fingers_open.png` is the fixed region that the open gripper occupies in the wrist image (cut out during perception). No tool regenerates it: it is a hand-made 640×480 mask of the open fingers, where every non-black pixel counts as finger (`belief._fingers`). Redraw it after changing the gripper or the camera position.

The calibration of the scene camera to the arm coordinate frame is in `config/scene_camera.json` (`r1task.real.scene_cam`); it is used only for overlays in recordings and for after-the-fact analysis, and the flow does not depend on it.

## Coordinates and measured quantities

- base_link: the items are on the −x side, the right of the wrist image is +y, z points up. The joint angles q in the code are the SDK's q.
- URDF `assets/r1_7a_dex1/r1_7a_dex1.urdf`: the R1-7a model shipped with the SDK + Dex1-1 + wrist camera, corrected to the SDK's joint conventions (J4 about −x with limits [0, π], J6 ±0.785).
- **Tabletop z = −0.022** (measured by a light fingertip touch, `motion.probe_down`; stored as `table_z` in `config/scene.json`).
- Gripper outline (in the dex1_base_link frame): fingertip x = 0.143, TCP = middle of the finger pad x = 0.110, finger height ±0.02, camera above the finger roots at z 0.03..0.065.
- End-effector load: gravity feedforward is computed from the URDF masses (`gravity.py`); whatever is in the hand is added through `payload`.

## Reachability (decides the grasp)

The range of pitch-down angles the TCP can reach in the planar arm configuration (J3 = J5 = J7 = 0) (degrees, positive = downward):

| TCP height z | Radius 0.24 | 0.32 | 0.40 |
|---|---|---|---|
| 0.00 (2 cm above the tabletop) | 37..87 | 33..85 | 27..78 |
| 0.06 | 23..81 | 27..78 | 20..71 |
| 0.10 | 13..71 | 16..71 | 16..64 |
| 0.20 | −11..47 | −1..51 | 2..51 |

- Close to the tabletop a horizontal side grasp is not possible, only tilted downward by ≥ 30°.
- When gripping a standing item at a slant, **the grasp point must be within about 3 cm below the top face of the item**: the part above the grasp point sticks out toward the palm / camera, and if it is left long it pushes against the camera.
- A top grasp (pitch-down angle of 80° or more) is feasible only at TCP height ≤ 0.03 and radius ≤ 0.36; it is used for lying toothbrushes / toothpaste.
- Right in front of the base (radius < 0.2) and close to the tabletop there are almost no feasible solutions: the approach and the lift often cannot be solved.
- **To stand a lying item up, only the end away from the base can go on top**: the tool can only point outward (pitch-down angle 0~89°). An item lying with its head toward the arm ends up upside down if stood up directly.
- In the planar arm configuration, an item gripped rigidly is still tilted 25~40° when it is put down. To place it truly vertical, switch to the arm configuration with the elbow to the side (J3 ≈ 90°, J5 ≈ −80°, skill `upright`).

## Temperature and voltage

- In FOC, even when "holding still", the elbow joint keeps putting out 4~6 Nm: holding continuously for over three hours brought it to 68°C, and bus undervoltage appeared in the same period (2026-11-20).
- The folded rest pose (`link.REST_Q`, J2 / J4 against their lower limits) is the only pose that does not fall when torque is dropped. When idle for more than a minute or two, return here and drop torque on the whole arm with `RealArm.park()`;
  `real.live` does this automatically when the arm has been powered and still for 3 minutes, unless a run or trial process exists or some process holds the arm lock; it only works while `real.live` is running (started by `scripts/start_all.sh`). To use it again: `scripts/start_arm.sh` (the handshake takes about 10 s).
- Every item starts with `pipeline.ensure_arm`, which refuses when a drive is ≥ 60°C: a new run does not start, and a run that reaches 60°C between items stops with 「工作流中断：电机 […]°C，太热，歇一会儿再来」, folds the arm and drops torque.
  The in-run rest (`settings.rest_temp_c`, then torque off for `settings.rest_seconds`) only happens if `rest_temp_c` is set below 60; with the shipped 62 it never triggers. At ≥ 72°C `RealArm` refuses to move.
- Poses that reach far (radius > 0.36) and are close to the tabletop take the most effort; stay in them as little as possible.

## Fault recovery

| Symptom | Meaning | What to do |
|---|---|---|
| A joint has `mode = 0`, `timeout = 1`, and the controller prints 「中止：关节 N mode=0」 (Abort: joint N mode=0) and exits | Motor watchdog timeout (the control loop was stalled, or packets were lost on the bus); the whole arm drops out of FOC | Make sure the arm is supported → `scripts/stop_arm.sh --release` → `scripts/start_arm.sh`. First find out why the computer stalled (memory, disk, another process holding the serial port) |
| `err 8` | Bus undervoltage; it latches on several motors at once (including the gripper) | Do not rush to retry: stop `slow_move` and look at voltage and temperature with `bin/probe_ids`; clear the gripper fault with the `gc` command (`RealArm.gripper_state()` clears it once automatically) |
| Sporadic `CRC Error` in the log | Bytes lost on the serial port | An occasional one is harmless; a string of them means the computer is stalled or another process is reading the serial port |
| After starting, the gripper reading is not within 5.4~15.8 | The zero changed after a power cycle | Normal: `ensure_arm` homes it. A manual `home_gripper()` is needed only when you bypass it and use `RealArm` directly |

Run recovery / drop-torque commands on their own; do not chain them with `;` after steps that may fail: the later step still runs when the earlier one has failed.
