# Lessons from the real robot

English | [中文](lessons.zh.md)

Read this before you change perception, grasping, placing or verification, or when you investigate a failure. It says what was already tried and why things are done the way they are.
The content comes from every attempt on the real robot from 2026-11-19 to 2026-11-30. It is organised by topic, not by date. For the current flow see [workflow.md](workflow.md),
for each skill see [skills.md](skills.md), for hardware data see [hardware.md](hardware.md), for troubleshooting see [runbook.md](runbook.md), for how to verify a change see [development.md](development.md).

Pattern: symptom (date, numbers) → cause → what the code does now (function / parameter). `skills.x` means `x` in `src/r1task/real/skills.py`;
the same holds for `belief`, `tidy_run`, `judge`, `link`, `pipeline`, `motion` and `vlm`; `graph` is `src/r1task/agent/graph.py`.
Labels such as ep64 identify recorded runs. The recordings and photos are not shipped with the repository. "Not run on the real robot" or "offline" marks a conclusion that the log only verified offline.

Full-run results (5 items) over time: 2026-11-22 0/5 (actually 1/5) and 2/5 → 2026-11-23 actually 2/5 → 2026-11-25 ep46, ep62 and ep64 all 4/5, ep66 2/5, ep67 3/5 →
2026-11-26 ep68 4/5, ep69 **5/5** (first complete run, 11.5 minutes), ep70, ep72/73, ep74 and ep75 all actually 5/5 (in ep70 and ep75 the re-check look misjudged one item each, so the program recorded 4/5).
The arithmetic on 2026-11-22: a single action succeeded about 40% of the time, so five in a row succeeded less than 2% of the time. The diagnosis then: the whole chain was open loop (look once → plan → execute blind), position error was 1–2 cm,
and an empty cup or a tube standing on its cap tolerates neither 1 cm of error nor any side force; each action had succeeded only once or twice before it was chained into a full run. Every later change serves three goals: see correctly, plan the whole path before moving, re-check with evidence after acting.

## 1. Hardware and control link

| Symptom | Cause | What the code does now |
|---|---|---|
| 2026-11-20 morning: the whole arm lost torque 4 times | On this PC a rename occasionally suspended the calling process for tens of seconds. The 100 Hz loop of `slow_move` blocked on writing the state file and the motor watchdog timed out | No rename on high-rate paths: a separate thread overwrites the state file in place with `pwrite` (leading and trailing sequence numbers `n` / `n2` guard against torn reads); camera frames are written in place with a CRC trailer |
| CRC error packets on the serial port | Two processes used the serial port at once | Only `slow_move` touches the serial port. Probe motor IDs with `bin/probe_ids` after stopping `slow_move` |
| 2026-11-30: mid-run "joint feedback not updated for N s", a series of `CRC Error` in `state/arm.log` | The PC stalled: other programs had used all its memory, the control loop stopped and the whole arm dropped out of FOC | Before a run `free -g` must show > 10 G available; run no other heavy work on this PC during a run |
| 2026-11-30: every item reported "empty grasp"; the wrist photos showed both fingers open all the time | The gripper motor loses its zero after a power cycle: the end readings changed from 5.40 / 15.80 to −6.98 / 3.40; the travel of 10.38 did not change | Each time the controller starts, `pipeline.ensure_arm` first calls `RealArm.home_gripper()`: open to the stall (about 4 s) and define that as 15.80. `gripper.zeroed = false` in the state means not homed yet |
| 2026-11-20 12:40: joint 3 reported err 0x8 (undervoltage) while lifting, the whole arm lost torque and lay on the tabletop; again on 2026-11-22 15:40 | Motors 2, 3, 4, 6 and 7 all latched 0x8, so the whole bus dipped (voltage at rest 30.0–30.5 V). Both times came after more than ten minutes of continuous work with the elbow above 55°C. **Whether the supply cannot deliver the load or it is thermal protection was never determined** | Temperature and voltage go into the state file; clearing faults includes the gripper; see section 12 |
| 2026-11-20: elbow driver 68°C, winding 63°C, the others 35–49°C | "Parked in the folded pose" still means FOC: the elbow kept producing 4–6 Nm from 9:46 to 12:40. Five minutes without torque brought it down to 59°C | `RealArm.park()` releases the whole arm in the folded pose; after 3 minutes powered and idle the arm is retracted and released automatically |
| It heats faster while working: one round of about 5 minutes took it from 38°C to 57–63°C; on 2026-11-24 the arm was not retracted after looking and reached 67°C after 50 minutes powered | Heating is not limited to standing still; it rises faster during work. Release and rest for a few minutes after a round | Start only below 60°C (`pipeline.ensure_arm`); `settings.rest_temp_c` 62°C makes it rest by itself; 72°C refuses motion (`link.TEMP_STOP`) |
| 2026-11-20: the first line of a recovery script failed and exited, the following `stop_arm.sh --release` still ran, and the arm was released while extended | Release was chained with `;` after a step that can fail | Run recovery and release commands on their own, never chained to steps that can fail |
| 2026-11-22: no image after the camera was moved to another USB port | The device number did not change; the publisher process had exited | Always start cameras by `/dev/v4l/by-id/...` |
| 2026-11-23: the item was in the cup but the program recorded a failure | During the retreat J2 position error 0.06 exceeded the limit and raised an exception, with the correction saturated at the ±3 Nm cap. The in-position check gives false alarms when the arm is far out and the correction saturates | "Not in position" is handled as an action failure, not a program exception. After it occurs the gravity-compensation correction is reset to zero and not carried to the next item |
| 2026-11-25 20:56: "not in position" twice while going to grasp (J2 off by 0.07 rad, correction 3 Nm) | This time it was real: the hand was blocked by the cup (section 7) | Treat "not in position" first as a contact; check the photos and the recording |
| 2026-11-24 to 25: jerky motion and noise | Three causes: ① Python sent streamed commands at 25 Hz and each landed in an arbitrary control cycle: J1 commanded-velocity jitter 0.028 rad/s, commanded-acceleration peak 25.6 rad/s²; ② the position loop was under-damped (kp 60, kd 1.5); ③ a fixed 0.6 s wait after every move | ① The whole path is time-parameterised in `link.plan_timing` (acceleration ≤ 0.6 rad/s², slow down before corners, 0.2 s moving average) and sent once to `slow_move`, which replays it with a cubic spline: jitter 0.0037, acceleration peak ≤ 2.8; ② kd set to 4.5 (`link.KD`): velocity jitter 0.063 → 0.037; kp 40 gave no benefit (tracking error 0.05 → 0.085); ③ wait 0.3 s. Speed `settings.speed` 0.30 |

Grip force and jaw opening:

- 2026-11-20, first pick and place: grip force 1.2 (kp 3 × lead 0.4) creased the facial cleanser tube; two fingers across the flat crimped end twisted it by about 90°. Use about 0.35 for soft tubes; for flat things the fingers must close perpendicular to the flat face.
- 2026-11-20: the empty-grasp threshold of 6 mm took a held tube for "dropped" (jaw opening 5 mm), and the arm did the re-check look with the item in its fingers. A crimped tube end squeezes down to 2–5 mm → threshold changed to 1.2 mm.
- 2026-11-25: facial cleanser at grip force 0.4 dropped twice on the way → back to 0.5. The configuration allows grip force 0.2–0.9 (`workflow.validate`).
- After closing, a jaw opening outside the `gap_mm` range means wrong item or skewed grasp: open and back off.

## 2. What this arm can and cannot reach

The measured reachability table is in [hardware.md](hardware.md). The limits that decide how to grasp and place:

| Limit | Numbers | Consequence |
|---|---|---|
| No horizontal side grasp near the tabletop | Only pitched down ≥ 30° | Standing items are grasped at a slant; the grasp point must be within about 3 cm below the top face, otherwise the part above it hits the camera |
| Top grasp (pitch 80° or more) | Only feasible at TCP height ≤ 0.03 and radius ≤ 0.36 | Lying toothbrushes and toothpaste use a top grasp |
| Close to the base | At r < 0.2 near the tabletop there are almost no feasible solutions; approach and lift often fail to solve | When the end of the hand wash to be grasped is < 16 cm from the base, move the whole item outward first. In the opposite case, too far away, use `pull_closer`; on 2026-11-25 14:29 one "pull closer" dragged the facial cleanser crosswise in front of the base, which was even harder to grasp |
| The tool can only point outward (pitch 0–89°); J6 has only ±45° | — | A lying item can only be stood up with the end far from the base on top; an item with its head toward the arm ends up upside down (2026-11-20) |
| Tilt of a rigidly held item = gripper pitch at placement + (90 − grasp pitch) | Near the tabletop the gripper pitch is at least 20°; above the cup rim the flattest pitch is 12° at TCP height 16 cm, 6° at 19 cm, −4° at 25 cm | In the normal arm configuration a rigidly held item cannot be placed vertical: a toothbrush is tilted at least 23–26° at release, the facial cleanser never gets below 33° |
| The lower the grasp point, the less the tool can level | Grasp point at 10 cm: minimum pitch 20–25°; 12 cm: about 20°; 14.5 cm: about 12–15° | Grasp as close to the upper end as possible |
| Angle at which the item falls by itself | Hand wash about 20°, facial cleanser about 18° | Touching down at 26–30° and then "righting" it already exceeds this (computed 2026-11-23) |
| Flip the gripper 180° (wrist roll) so the cap points down | Near the home position (28–34 cm from the base, grasp point height 11 cm) only solutions with the arm folded far over exist | Not usable |
| Place sideways from the side (yaw 80°) | Kinematically cannot lower | Not usable |

Planning in segments gets stuck halfway: on 2026-11-20 a 10 cm descent did not solve on site (planning had checked only 6 cm); on 2026-11-22 `plan_side_grasp` chose the pitch only at the grasp position (18°)
and could not lower at the target. **Plan the whole path of any action (including lowering and the retreat after release) before moving**; `move_standing` searches grasp / lift / translate / lower together with one pitch (35° passed).
Replay of ep72–75 on the evening of 2026-11-26: in two runs the final lowering segment of the hand wash did not solve, so it was released without lowering at all → the lowering depth is verified at planning time; in execution, if the lowest point cannot be reached, lower less.

## 3. Perception

### 3.1 What the wrist camera can and cannot see

| Symptom | Cause | What the code does now |
|---|---|---|
| 2026-11-20: everything laid down close to the base (r 0.15–0.30); the far-looking scan views did not see it | Near items sit at the bottom edge of the image, behind the gripper | Three looks at the start (left, centre, right); if not everything is found, two more looks down at the area in front of the base (skill `scan`) |
| 2026-11-24: with the toothpaste centre < 20 cm from the base, all three scan poses saw only half of it and it was taken for the facial cleanser | The inner end is cut off by the fingers and the lower image edge | The far end is trusted; the inner end is derived from the real length (`_fix_length`). Of two names at the same position, keep the longer one |
| 2026-11-25 10:02: hand wash lying close to the base (centre 15 cm from the base); all three looks saw only a part and it was judged "standing" | Same | An item seen only in part and not judged lying gets one close look from directly above |
| 2026-11-26 ep74: the first grasp of the hand wash was blocked: the fingers landed on the bottle body (body 8 cm wide, jaw opening 7.8 cm) | The position was estimated from half the item | A toothbrush or the hand wash that was `cut` in the opening scan gets a separate look before acting (about 12 s) |
| 2026-11-22: the hand wash was stood upside down and fell | With the arm stopped low straight ahead, the gripper hid the inner half; the mask kept one piece and the "far end" was wrong | Then: turn the whole arm out past the front-left corner for the re-check look (`VIEW_Q`), and confirm with dark-blue pixels that the pump head is at the far end. Now: if it is unclear which end is the head, do not act; return "not seen: cannot tell which end is the cap" |
| 2026-11-24, 6th toothpaste trial: the cup fell, and during insertion the wrist camera did not see the cup at all | The lens was blocked by the toothpaste in the hand and faced the cardboard box: insertion is blind | Locate with a close look before placing (`locate_cup`); the insertion itself relies on geometry. A side camera is used only while learning to correct the motion; the flow does not depend on it |
| 2026-11-25: the re-check look could not judge a standing facial cleanser in the wrist top-down view | From above, a standing tube and a lying tube look the same | See 3.3 and section 8 |

### 3.2 Locating the cups

- 2026-11-24: **the main cause of inaccurate placing is cup location, not release height.** Estimating from a few pixels of the bottom edge, the pink cup differed by 6.9 cm between views (handle, self-occlusion of the body); the 1st trial knocked the pink cup over.
  Fitting the whole outline (`belief.fit_cup`: projected rim circle + bottom circle compared with the mask by IoU) reduced this to 1.4 cm; one more close look from above the rim before placing (`refine_cup`) moved it about another 1 cm each time. After the close look, three of three succeeded.
- Cup dimensions are set from the real objects (maximum IoU over six views): green cup rim radius 3.4 cm / bottom 2.0 / height 8.0; pink cup 4.2 / 3.0 / 9.5.
- 2026-11-22: the green cup was located from the footprint circle of the third-person view, which is 1.2 cm off in y from the wrist map; the cream toothbrush pressed on the rim and the cup fell. Cup positions come from the wrist camera only.
- The outline changes once items are in the cup: with toothpaste and a toothbrush in the pink cup only a crescent of pink is visible, the outline overlap was 0.33 and the cup counted as not seen. Adding occluded pixels inside the convex hull to the mask before fitting → 0.45–0.73, with confidence still only a little over 40%.
- 2026-11-24 19:58: with the cup not recognised, an old position with confidence 0.3 was reused (the cup had been moved meanwhile); cup and toothpaste were knocked askew. Now: confidence < 0.6 means do not insert;
  the exception: if it differs by < 2.5 cm from earlier close looks in this run, use their average (added after 2026-11-25 22:15, when one look at the pink cup had 58% confidence and the black toothbrush was not attempted for that reason).
- The close-look cup position is consistently 1.1–1.3 cm further out than the far look (2026-11-25), which put the toothpaste too far forward → the grasp point aim changed from 1 cm outside the cup centre to 0.5 cm inside.

### 3.3 Standing or lying: a single top-down image cannot tell

- 2026-11-25 ep64: one wasted grasp each for hand wash and facial cleanser, the hand closing in mid-air. The cause was not depth: lying items were taken for standing ones and the "slanted grasp of the upper part, translate to the home position" branch ran.
  Of three looks, one (pan −0.5) always called a lying bottle standing; the reverse also happened. In another run that day, three views (two lying, one standing) were fused into "standing 60%" and the hand wash was not moved.
- Having the multimodal model look directly does not help (see the offline experiment in 3.4): seen from above, a bottle lying with its head outward looks exactly like a standing one.
- What the code does now (`belief.decide_pose`): project the outline onto the tabletop as if it lay on it, and compare the position of the "outward end" between views. Replayed on a recording: a lying facial cleanser differed by 0.4 cm between two looks, a standing one by 7.6 cm.
  Thresholds: < 2.5 cm lying, > 4.5 cm standing, in between = undecided, look again from another position. Standing is accepted only within 7 cm of the home position; further away counts as lying.
- 2026-11-25 ep67 used the new rule and the hand wash was stood up at the first attempt; in the 22:15 run all five items were recognised as lying at the start and there were no wasted grasps.

### 3.4 Why "segmentation + colour rules" was replaced by "the multimodal model points directly"

The segmentation pipeline (SAM3 masks + classification by colour) kept failing in the same kind of place:

| Date | Problem in the segmentation pipeline |
|---|---|
| 2026-11-20 | The mask end points did not include the white cap, so the grasp point computed as "3 cm from the crimped end" landed mid-tube (about 7 cm, believed to be 11 cm). Once lying, the three white items were confused with each other and had to be classified by colour |
| 2026-11-24 | A black toothbrush showing only its handle needed a different prompt to be recognised; another toothbrush outside the workspace had to be filtered by position |
| 2026-11-25 | The dark-blue threshold also caught the droplet pattern on the facial cleanser tube, head and tail were swapped and two trials did not act (a navy threshold b>r+80 and b>g+60 left only the round mark) |
| 2026-11-25 | With the spout outward, "upper end = outermost point of the pump head" was 2–3 cm too far, the grasp point landed on the pump head and it slipped as soon as it was lifted |
| 2026-11-25 | Stacked items were removed as duplicates; the black toothbrush under the toothpaste was "not seen"; the cream toothbrush already in the cup counted as "not found" in every scan, costing 25 s of extra looks each time |

Offline experiment on the evening of 2026-11-25: send the wrist image directly to the multimodal model and ask, for each item, "visible or not / pose / pixels of both ends / what this end is"; project the pixels onto the tabletop with the existing camera calibration.

- Recognition: everything visible in the three looks was identified correctly; a plant, a square bottle with a gold pump and a purple bag were not taken for targets. It also returned the cream toothbrush that the segmentation pipeline missed in the first look.
- Far-end position: compared with the segmentation pipeline (11 samples) the median difference was 0.6 cm, the maximum 2.4 cm (hand wash; the two define "head" differently: pump tip vs neck). Between views of the same item: toothpaste 0.6 cm, black toothbrush < 1 cm.
- Which end is the cap / crimped end / brush head: given for all, and correct on manual check.
- Standing / lying: **still wrong at times.** It called the lying hand wash and facial cleanser standing, and called a cup lying when only half of it showed.
- Time: 13–15 s per image (about 15 s for three in parallel); segmentation + recognition took 8–10 s.

Conclusion: localisation can be handed to the multimodal model, and the accuracy is enough to grasp (a toothbrush needs < 1 cm, which is just met). Standing / lying cannot rest on a single image with any model; it needs several views plus geometric rules.
Deployed on 2026-11-26 (`src/r1task/real/vlm.py`, `settings.segment = vlm`); ep69 that day was the first 5/5 full run. Cup centres need 1 cm accuracy: by design the model gives a coarse position and a colour outline fit (`cup_colour_mask`) refines it.
When the model returns no result, that look falls back to the segmentation pipeline.

## 4. Grasping lying items

| Symptom | Cause | What the code does now |
|---|---|---|
| 2026-11-20: the target was at the front edge of the fingertips and was squeezed out on closing; the hand wash rolled off the cardboard box | The grasp point was not at the middle of the finger pads | Aim the grasp point at the TCP (middle of the finger pads) |
| 2026-11-22: grasping the end of the black toothbrush handle (thin, flat on the tabletop) | — | Fingertips probe the tabletop first, rise 3 mm, then close (`touch_first`; `touch` in the configuration) |
| 2026-11-22: the black toothbrush was grasped at the thin neck below the brush head and slipped out on lifting | The grasp point was on the thin neck | Grasp the handle |
| 2026-11-24 21:59: cream toothbrush grasped 2–3 cm from the end, on the soft bristles; dropped on lifting | It lay with the brush head outward | Grasp point moved to 7.5 cm (on the handle); the next two trials succeeded (2/3 in total) |
| 2026-11-25 09:35: the hand wash slipped out as soon as it was lifted and the arm carried out the remaining motion empty-handed | The grasp point was on the pump head (see 3.4) | The upper end is defined by the neck and the grasp is on the screw cap; the jaw opening is checked after rotating upright, and an empty jaw stops the action |
| 2026-11-20: `probe_down` triggered early with an item in the hand | The bottle bottom touched the cardboard box first | A trigger height clearly above the expected one means stop and look, not "tabletop reached" |
| 2026-11-22: too close to the base (r 0.2) the item could not be rotated in place | Reachability | Then: rotate while moving outward. On 2026-11-24 that motion swept the lower end of the toothbrush into the cup (section 7); now rotating upright prefers in place or backward |
| 2026-11-22: cream toothbrush lying crosswise in front of the base (r 0.17, 70–80° from radial) could not be grasped | The tool has to be turned sideways to grasp it | `Planner.reach` gained solutions that turn the tool sideways with J5 / J7 |
| 2026-11-25 ep64: the far end touched the cup and grasping in place would hit the cup | The hand cannot come down | Move the grasp point back: black toothbrush `from_top` gained 5 / 7 / 8.5 cm; if that fails, `relocate` to a free spot (section 9) |

**The pose of an item in the hand must be measured, not inferred.** Both large reworks came from this (sections 5 and 6):

| Item | Grasped where | In the hand | Evidence |
|---|---|---|---|
| Toothpaste | Tail end, grip force 0.5, 150 g | **Hangs**: rotates about the line between the finger pads; the lower end is roughly below the grasp point | 2026-11-24 18:30 |
| Toothbrush | Middle of the handle | **Rigidly held**, stays tilted about 35° after rotating upright | 2026-11-24 20:27 and 20:53, side recording |
| Toothbrush | 2–3 cm from the end, grip force relaxed to 0.22 + light shake | About 30° after rotating upright, approaching vertical during lowering | 2026-11-24 21:34 |
| Cream toothbrush | 7.5 cm from the end | Hangs straight to vertical after lifting | 2026-11-24 22:06 |
| Hand wash | Neck below the pump head (round screw cap) | **Hangs** to vertical | 2026-11-24 22:37 |
| Facial cleanser | Crimped end | **Rigidly held**, cap end sticking out and up at about 45°; stepping the grip force from 0.5 down to 0.2 with a light shake does not rotate it | 2026-11-25, two side recordings + 14:10 |

Why the facial cleanser does not rotate: the crimped end is a wide flattened edge, and two fingers on a flat face are a "face grip"; the finger pads dent the tube and the contact area is large. The toothpaste is held on a narrow section and the hand wash on a round screw cap.
The other side of this was seen as early as 2026-11-20: a ribbed bottle cap held with force 0.5 lifts the bottle like a cantilever; "let gravity straighten it" does not hold for a rigid grip.
In the configuration `hang` = 1 means it hangs and 0 means rigidly held; `hang_force` is the grip force to relax to after rotating upright.

## 5. Putting things into a cup (`skills.plan_into_cup` / `into_cup`)

The diagnosis for toothpaste into the pink cup changed three times; the two "root causes" in the middle were wrong or only half right:

| When | Conclusion at the time | Result |
|---|---|---|
| 2026-11-22 | Inserted at 20°, it hit the far rim on release and tipped the empty cup; "lower to the bottom, then pull back to right it" dragged the cup over → changed to **vertical placement**: lower vertically until it no longer solves (lower end 7 cm below the rim), release with a 3–4 cm drop, retreat the fingers 3.5 cm horizontally, then rise | Success, the cup stayed up |
| 2026-11-24, 6th trial | Hypothesis (unconfirmed): after release the toothpaste falls toward the base and takes the cup with it → carry the grasp point 2.5 cm further out before release (`lean`) | 7th trial failed; `lean` was removed |
| 2026-11-24, after the 7th trial | Replaying the log: "tool pitch" had been used as "item tilt" all along. The tool is pitched 70–80° at the grasp and the item sits another 10–20° off in the hand; the old plan assumed 3° of tilt, while a rigid-grip calculation gives 18–23° with the lower end 4–6 cm off the cup centre toward the base (rim radius 4.2 cm). Rewritten for "rigidly held": the lower end descends vertically above the cup centre | 8th trial failed: the grasp point went 4 cm further out and the whole toothpaste passed over the cup onto the cardboard box |
| 2026-11-24 18:30, after the 8th trial | **The previous row was only half right**: the toothpaste hangs between the fingers. Looking back over 8 trials: with the grasp point stopped 2.6 cm outside the cup centre, 4 succeeded; at 5.9 cm outside (with `lean`) and with the rigid model it passed over or pressed on the far rim. All of it fits "hanging" | `hang` = 1: the grasp point descends vertically above the cup centre. Trials 9, 10 and 11 succeeded in a row, 7/11 in total |

Lessons: a few successes do not prove the model (the first 4 successes had the grasp point in the right place by chance); every skill needs a geometric check that can be replayed offline (where is the lower end).
The pitch problem was in fact noticed on 2026-11-23, but the fix was mixed with other changes, withdrawn as a whole after a failure, and never verified alone.

Toothbrush into the cup (evening of 2026-11-24, black toothbrush from 0 to 1/8):

| Symptom | Cause | What the code does now |
|---|---|---|
| 19:47: the "rotate while moving outward" segment swept the lower end into the cup | The path was checked only for joint solutions, not for the held item hitting the cup | `hits_cup` check (three segments: rot / lift / carry); lift until the lower end is above the rim before translating |
| 20:27: the lower end entered the cup, the gripper kept going down into the cup mouth and pushed the cup over | Lowering depth was computed from the item's lower end only (to 1.2 cm above the cup bottom); the lower half of the toothbrush, 12 cm ≈ the cup height | Lowest fingertip point ≥ rim + 1.5 cm; a grasp is usable only if the lower end goes ≥ 4 cm below the rim |
| 20:53: rigidly held, tilted about 35°; after release the heavy top tipped over the rim onto the cardboard box | The plan itself said "tilt 31° at release, 5 cm into the cup, plan score 0.3, expected success 13%" and was executed anyway | Gate `settings.min_plan_score` (0.5): plan score = 1 − tilt at release/45° − (0.2 more if less than 6 cm into the cup) |
| Grasped mid-handle it stays tilted whatever is tuned | Hard constraint (section 2): rigid grip + grasp pitch at most 75° ⇒ 15° off relative to the gripper; the grasp point is only a few centimetres above the rim ⇒ at least 23–26° of tilt | Change the method, not the parameters: grasp the end, relax the grip force to 0.22 after rotating upright and shake lightly so it hangs, then insert as a hanging item (offline: 10 cm into the cup, fingertips 2.7–3.8 cm from the rim) |
| 21:19: the collision check rejected every path | An 18.5 cm toothbrush lying radially between the cup (31 cm from the base) and the base necessarily has its tail against the cup (grasp point 4 cm from the cup centre) | If it cannot be inserted, move it to the side first (rule then: far end ≥ 10 cm from the cup centre); now `_stage_spot` + `relocate` |
| 2026-11-22: placed into the green cup with the brush head up, it tipped out and lay across the rim | With the brush head up the centre of mass is high | Rule then: "grasp the handle, handle up". On 2026-11-24 21:34 the brush-head end was grasped (it lay with the head outward) and inserted hanging; the head ended up on top and it succeeded. Which end is up depends on which end faces outward |

When the cup already holds something (2026-11-26): in the recording the lower half of the black toothbrush rubbed down along the toothpaste and was pushed askew; after release it leaned more than 40° toward the base.
Change: the landing point shifts 1.5 cm toward the base (plus the fixed 0.5 cm in the planner: 2 cm from the cup centre, previously 1.7), and the lower end stops 5.5 cm above the tabletop before release (3.5 cm for an empty cup).
Carry: when a straight line fails (bearings tens of degrees apart), retract to 20 cm from the base, rotate only J1 to the cup's bearing, then go straight to above the rim.
The expected success rate is displayed only and never blocks an action: on 2026-11-24 a trial with 9% expected success succeeded. What is displayed now is the real success rate of the item over its last 12 trials (add-one smoothing).

## 6. Standing things up

### 6.1 The routes tried

| Method | Date | Result | Why dropped / kept |
|---|---|---|---|
| Top grasp → rotate in the air to pitch 25° → release without touching the tabletop | 2026-11-20 | Fell from 1.5 cm height at 25° of tilt | Grasp point misjudged (3.4); probe down until the tabletop is really touched (`probe_down(max_down=0.10)`) |
| Touch the tabletop → grip force down to 0.3 → move the grasp point back by L·sin(remaining angle) to right it → retreat 4 cm along the tool axis, then rise 8 cm (`skills.stand_up`) | 2026-11-20 to 22 | Facial cleanser 1/6, hand wash 2/3 | The tool levels only to 12–25° and the item is still tilted by that angle; from behind and above, the camera cannot see a tilt in this direction |
| Grasp near the upper end, search the pitch from small to large, no righting, release slowly | 2026-11-23 | Hand wash stood (grasp point 4.5 cm from the pump top, pitch 18°); facial cleanser at 22° is above its critical angle, not tried | The right idea: item vertical = tool level |
| Hand wash lowered straight as a hanging item (`stand_at`) | From 2026-11-25 | 3/5 in single-skill practice (2026-11-25); current method | See 6.2 |
| Facial cleanser grasped at the crimped end to let it hang | 2026-11-25 | 0/3 | It does not hang (section 4) |
| Facial cleanser touches down tilted → grip force relaxed to 0.12 and rotated upright along an arc about the foot point (`stand_tilt`) | 2026-11-25 | Stood for the first time on the 4th trial (touched down at 37°), then 1/9; 2/12 after the position swap | 0.3 clamps and bends the tube; 0.12 is close to the gripper's own friction and lets it rotate. But the tilt never gets below 33°, and is 36–41° with cardboard-box avoidance. Fallback only |
| Lever it up against the cardboard box (`tilt_up`) | 2026-11-25 | One attempt needed an 8 cm push and failed; two more did not stand | Used only when the push is ≤ 3 cm; parameters on the real robot were never worked out |
| Facial cleanser placed vertically after a switch of arm configuration (`upright`) | From 2026-11-26 | Used in ep69, the first 5/5 | Current method, see 6.3 |

### 6.2 Hand wash: hangs in the fingers

- 2026-11-24 22:37: placed at the edge of the cardboard box, it fell toward the green cup. Side recording: the hand wash hung vertical in the fingers, while the plan assumed "rigidly held, tilted 28°" and put the grasp point 6 cm outside the landing point. The same mistake as with the toothpaste.
- Now (`hang` = 1): the landing point is directly below the grasp point; lower straight to 3 mm above the tabletop and release, with no touch probe and no righting. The grasp point is pulled back by `lead` (section 10).
- When the end that should be up faces the arm, it is not turned round: grasp that end and lift, and it hangs into the right orientation by itself; if that end is < 16 cm from the base and cannot be grasped, move the whole item outward first.
- The landing point is defined relative to the neighbouring cup, not in absolute coordinates (2026-11-25); the target position now comes from `_row_home` (section 10).

### 6.3 Facial cleanser: rigidly held, needs the switch of arm configuration

- Conclusion for the normal arm configuration (2026-11-25 14:29, after an offline sweep over start poses and landing points): with top grasp + righting after touchdown the tilt never gets below 33°; this route succeeded once in 9 trials, and that once scraped the cardboard box. Repeating it unchanged is pointless.
- Now (skill `upright`): switch to the arm configuration with the elbow to the side, item within ≤ 3° of vertical, align vertically, then lower straight down. Only when no plan exists (a standing neighbour blocks the hand) does it fall back to `stand_tilt`.
- Hence **the facial cleanser goes before the hand wash**: its place lies between the hand wash and the pink cup with about 5 cm on each side; with the hand wash already standing, the hand for the vertical placement does not fit.
- The lower end sits 1.3 cm to the left of the grasp point (four runs: +0.8 / +1.7 / +0.8 / +1.8) → lateral compensation `side`; when this brings the hand too close to the pink cup, the landing point moves along the row by 0.5 / 1 / 1.5 cm.
- Head and tail: on 2026-11-25 this was decided from the dark-blue round mark on the crimped end; lying with the cap outward is refused outright (not attempted in ep67 on 2026-11-25 for this reason).

## 7. Collision and side effects on other items

| Symptom | Cause | What the code does now |
|---|---|---|
| 2026-11-25 20:56 (ep63, stopped): going to grasp the black toothbrush, the wrist camera pushed into the pink cup | Brush head 4 cm from the pink cup, grasp point 8.3 cm from the cup centre; descending at pitch 80° the camera housing (3–7 cm above the fingertips, 6.5 cm further out) pressed on the cup wall. Planning checked the held item only, not the hand itself | `skills.hand_hits`: two fingers + palm + camera housing against the cylinders of the cups and standing items (a cup with contents counts as 23 cm high, radius 6.8 cm); pre-grasp / descent / lift / rotation must all pass. Margins: cup rim radius + 1.5 cm, standing item radius + 2 cm |
| 2026-11-25 22:15: the brush head of the black toothbrush sat between facial cleanser and pink cup (5 cm on each side); every grasp collided | The palm is 8 cm wide | `relocate` to a free spot first |
| 2026-11-25: the gripper nearly hit the cardboard box while lowering the facial cleanser (landing point 2.9 cm from the box) | Placed tilted, the grasp point is 6 cm outside the foot point, plus 3 cm of fingertip | `plan_stand_at(box=)`: gripper points lower than the box top (estimated 7.5 cm) may not cross the box edge; the landing point is pulled back 3 / 5 / 7 cm. Cost: at 7 cm the tilt is 41° and it does not stand |
| 2026-11-24: the hand wash landed too far out, exactly at the edge of the cardboard box | The landing point did not know where the box was | `belief.box_limit` takes the box edge on the tabletop; a landing point less than 3 cm from it is pulled back (`keep_off_box`), by planar distance (radial distance pulled back 2 cm too much) |
| 2026-11-23: the hand wash stood, but it was set down against the green cup and knocked the cup over | The landing point for standing did not avoid neighbours | Collision check around the foot point; large motions pass `skills.sweep_ok` (hand ≥ 5 cm above the tabletop, arm ≥ 9 cm; 4 / 6 cm in the final lowering segment) |
| 2026-11-26: a white block and a green basket were newly placed behind the row | The program did not know | Positions hard-coded in `skills.BLOCKS`; re-measure if they move. Walls: side wall y ≥ −0.245, back wall x ≥ −0.58, 3 cm kept in front of the block |
| 2026-11-23: at the end the cardboard box and both cups were 2–3 cm off from the start | Unknown whether the arm or a person moved them; the flow had no check | Two close looks at the cup before every insertion (`locate_cup`); in the re-check look the model also reports whether anything else was knocked over |
| 2026-11-25 ep64: the black toothbrush "was clearly there but nothing happened" | The new collision check was right, but the fallback (move to a fixed candidate spot) was unverified and the grasp failed there as well | A candidate spot must be one "from which the whole path really plans" (`_stage_spot`); when there is no plan, say which step blocks (`skills.WHY`) |

Detecting side effects by "comparing the scans before and after" is unreliable; on 2026-11-24 and 25 it gave four kinds of false alarm: the outline changed with toothpaste in the cup (position confidence 34%, reported "pink cup moved"); the cup hidden by the toothpaste and not recognised;
a green cup in the image corner that was never seen clearly; the toothpaste in the cup not recognised afterwards. Restrictions added one by one: count only confidence ≥ 60%; use as evidence only what had confidence ≥ 60% before the action; items inserted in a cup are not evidence, and something must really be seen lying.

`skills.plan_push` / `push` (the closed gripper as one finger, pushing flat along the tabletop) is attached only as the last step when "it cannot be grasped and there is nowhere to move it". Offline, in two situations, it was not adopted because the push would press on neighbours; it was never run on the real robot.

## 8. Judging whether a step succeeded (`judge.verify`)

Lesson of 2026-11-22: in an automatic flow, errors in "seeing" are harder to notice than errors in "doing"; every criterion counts only after it has been checked against photos. In the three runs up to 2026-11-23, the verification result disagreed with reality three times.

| Misjudgement | Cause | What the code does now |
|---|---|---|
| 2026-11-22: the toothpaste was in the cup but the re-check look said "still lying" | An item in a cup still projects onto the tabletop as a long strip | Check whether one of its ends is inside the rim circle (`belief.in_cup_evidence`) |
| 2026-11-24: "standing cup + leaning toothpaste" was read by the model as a fallen cup (2 of 3 times) | Oblique wide-angle wrist image | The prompt states that a fall needs hard evidence; after the change the 5th trial was judged correctly (75%) |
| 2026-11-26 ep70: the black toothbrush leaned on the rim of the pink cup and was judged "lying across the rim"; actually 5/5, recorded 4/5 | From above, a leaning toothbrush looks horizontal | When pixel evidence contradicts the image verdict and the verdict's confidence is < 90%, the evidence wins. Re-judged on that image: success (confidence 75–80%) |
| 2026-11-26 ep75: the standing facial cleanser was judged lying; actually 5/5, recorded 4/5 | A standing tube seen from above looks like a lying one; the multimodal model said "lying" 4 times out of 4 | `belief.stand_check`: after placing, look once from each of two positions and compare where the upper end projects onto the tabletop. Verified offline on recordings: standing differs by 10.7 cm, lying by 0.6 cm. Thresholds: > 4.5 cm standing, < 2.5 cm lying |
| 2026-11-23: the re-check look did not recognise the standing hand wash, reported "did not stand" and retried | The third-person pipeline of that time could not recognise a standing hand wash | One look at the foot point; standing is accepted only within 7 cm of the home position |

Order of authority: pixel / geometric evidence (marked `strong`) → the multimodal model's image verdict → the human → geometric decision.

- `strong` evidence exists, contradicts the image verdict, and the verdict's confidence is < 90% → the evidence wins, without asking.
- The image verdict is unsure (unsure, or confidence < `settings.judge_conf` 0.7) → a dashboard prompt asks the operator and waits 20 seconds; with no answer, the geometric decision applies.
  2026-11-25 ep46, black toothbrush: the model was unsure at 60%, nobody answered within 20 s, geometry decided success, and a side image later confirmed it was in the cup.
- Model API error → geometric decision. Every judgement is logged together with the geometric decision, so the two can be compared afterwards.

## 9. Retry and ordering rules

| Symptom | Cause | Rule now |
|---|---|---|
| 2026-11-25 13:04: a run ended 0/5 and left the tabletop in disorder | A bug in `look_at` raised after every item, and the program went on to grasp again from old memory | **A program exception stops the full run** (`graph.recover_options`); after the fix, a "move the view only, touch nothing" self-check ran before the next run |
| 2026-11-25 ep46: after the facial cleanser failed it should have been retried, but the full run stopped | "Stop on error" matched the word for "exception" anywhere in the model's text (the text said "no obvious exception") | Only a `why` that starts with the literal prefix 「异常：」 ("exception:") counts; "not in position" is excluded |
| 2026-11-26 ep75: the retry went to the old position | Position memory was not cleared | A failed item is removed from position memory; it must be looked at again before a retry |
| 2026-11-25 22:15: the black toothbrush was given up after two non-attempts. The operator's requirement: it is on the memory map, so iterate and retry | One uncertain look or one failed plan led to a skip | When it cannot be inserted, up to two rounds of workaround (`relocate` to re-lay it / push aside → look again → re-plan); "not seen / no plan" is deferred to the end (once per item), and the last item is retried in place up to the 3rd attempt |
| 2026-11-25 16:46: the black toothbrush under the toothpaste was "not seen" | It was covered | Toothpaste goes before the black toothbrush; a covered item is deferred to the end until the tabletop clears |
| 2026-11-25 ep66: 2/5 | Hand wash standing / lying misjudged → the free spot was occupied → toothpaste and black toothbrush could not be moved | One misjudgement drags down the following items; standing / lying uses parallax (3.3) |
| 2026-11-24: the start check "cup within 2.5 cm of the home position" wasted one trial | A person cannot place it that accurately | Relaxed to 6 cm |

- An action that failed (empty grasp, dropped, did not stand, not in position) → look again and retry, up to `retries` (1). Cup fell / item upside down → give up; a person has to handle it.
- Default order: toothpaste → black toothbrush → cream toothbrush → facial cleanser → hand wash. The toothpaste often lies on top of a toothbrush; for facial cleanser before hand wash see 6.3.
- No fresh exploration for every item (2026-11-25): one scan at the start (`tidy_run.FAST`), then position memory, and after each item one look at the target (`belief.look_at`);
  a new scan only when the item is not in memory. ep46 took 11 min 18 s for the full run. A single scan went from about 90 s to about 61 s.

## 10. Precision

Landing compensation is a fixed value measured from replays, not an in-hand pose estimate:

| Item | Measured | Compensation |
|---|---|---|
| Hand wash | 2026-11-26 daytime: +2.5 cm (too far) without compensation, −4.4 cm with the grasp point pulled back 4 cm → `lead` 1.5 cm. Evening replay of four runs: with normal lowering the lower end is 0.7–1.3 cm ahead of the grasp point | `lead` 1.0 cm |
| Facial cleanser | +1.0 cm without compensation, −0.7 cm with 2.5 cm pulled back; replay of four runs: lower end 1.4–2.3 cm ahead of the grasp point, to the left by +0.8 / +1.7 / +0.8 / +1.8 | `lead` 1.8 cm, `side` 1.3 cm |

- **Measure one quantity with one method throughout.** On 2026-11-25 two wrist measurements put the hand wash landing 4.0 cm and 2.6 cm off, in the same direction, which looked like a systematic offset.
  On 2026-11-26 the method behind "4 cm too far" was found to be wrong: half the bottle thickness had been added and the target point was also wrong. Pulling back 4 cm on that basis landed 4.4 cm too near.
  One method is used now: the tabletop end that the multimodal model points at in the re-check look → projected onto the tabletop.
- Two more causes of an uneven row (2026-11-26): release without lowering (grasp point 16.4 cm above the tabletop instead of the normal 12.1, landing 2–3 cm too far);
  the target carried the front-back difference from memory (facial cleanser 1.1 cm behind the pink cup), and the pink cup position came from a close look after items were inserted (drift ±0.7 cm).
  Now `_row_home`: front-back (x) taken from the pink cup, left-right (y) = pink cup + the spacing between the two in the memory map; the pink cup position is the first close look of this run (empty cup, most accurate).
- The footprint circle from the third-person view is 1.2 cm off in y for the green cup (already measured on 2026-11-20; it cost one fallen cup on 2026-11-22). Do not mix positions from different sources.
- The front face of the cardboard box was measured at x = −0.36 (10 views, ±1 cm); the map once drew it at −0.34, where it seemed to overlap the home positions of hand wash and facial cleanser. Not a calibration problem; the drawing was wrong.

## 11. Working method

- **One change per trial.** On the evening of 2026-11-25 several things were changed between runs and went into a full run without separate verification: one new check (collision) also blocked what had worked before, and that evening went ep64 4/5, 22:15 4/5, ep66 2/5, ep67 3/5, worse with every change.
  On 2026-11-23 one fix (tilting the tool up) was mixed with other changes, withdrawn as a whole after a failure and never verified alone; the problem was not found again until 2026-11-24.
- **Replay offline first, then go to the real robot.** Testing one bug at a time on the real robot is too slow, and every failure needs a person to reset the scene. Feed the scan / recording of the failed run to the changed code:
  the collision check for 2026-11-25 20:56, standing / lying parallax, `stand_check` and the landing compensation were all verified this way first. For the tools see [development.md](development.md).
- **A few successes do not prove the model.** The first 4 toothpaste successes were luck; when the plan itself computes "expected success 13%", do not act (`min_plan_score`).
- **Look at the in-hand pose once with a side camera.** On 2026-11-24, with the third-person camera moved to the side, the insertion was seen clearly for the first time: the angle of the item in the hand, the height of the lower end, the gripper relative to the rim. It serves learning only; the flow does not depend on it.
- **Check criteria against photos.** The pixel-evidence rule from ep70 and `stand_check` from ep75 were adopted only after they passed an offline re-judgement on the image / recording of the failure.
- **A program exception stops the run**; do not continue with a bug (section 9). Small errors such as JSON serialisation also lose results: on 2026-11-24 writing `np.bool_` to JSON raised twice, and one result was not recorded.
- **The layout is a variable too.** On 2026-11-24 the toothbrush was requested "directly in front of the cup"; its tail then necessarily touched the cup and every path was rejected. The requested layout caused this, not the planner.

## 12. What is still open

1. **Facial cleanser lying with the cap outward cannot be done.** The code for `turn_lying` (turn it round) exists but is not verified on the real robot; it is refused with an explanation, and the item must be laid with the crimped end outward.
2. **Grasping the black toothbrush under the toothpaste is unreliable** (7/9): the position is estimated through the toothpaste. "A separate look before acting" was added; samples are still few.
3. **Landing precision is about 1–2 cm**: the pose in the hand differs a little every time; there is only fixed compensation (`lead` / `side`) and no in-hand pose estimate.
4. **The green cup stands about 1.5 cm behind the pink cup**: the cups are glued down and the program cannot change that; for an even row a person has to move the green cup.
5. **Unknown objects are not in the obstacle list** (plant, square bottle, tissues): they are avoided by not placing anything on that side. The position of the block at the back is hard-coded in `skills.BLOCKS`.
6. **The scan pose is not far from the toothpaste in the cup**: fingertips 23 cm above the tabletop in the scan pose, top of the toothpaste in the cup at about 20 cm.
7. **Each image waits 12–15 s for the model**: a considerable part of a run of about 12 minutes is waiting.
8. **The cause of the bus undervoltage is not determined** (once each on 2026-11-20 and 2026-11-22): the supply not delivering the load (reaching far + lifting, J2 about 8 Nm and J4 about 6 Nm at the same time) or protection after heating.
9. **Written but never run or never made to work on the real robot**: `push`, `turn_lying`, the parameters of `tilt_up` (push distance, relaxed grip force).
10. **Several changes from the evening of 2026-11-26** (lowering depth verified at planning time, `_row_home`, `side`, `lead` 1.0 cm, `stand_check`, a second look when only half the hand wash was seen) are recorded in the log as "verified offline only"; they are in the current flow, and later results on the real robot are under "evidence" for each skill in [skills.md](skills.md).
11. **Verified on one tabletop with one set of props only.**
