# Base actions

English | [中文](actions.zh.md)

A tidy run chains a few base actions: **explore → locate → measure → grasp → place → nudge / push → park**.
Every action plans first and executes second: the plan only computes and returns nothing if any segment has no solution; execution takes wrist photos at the key points and is re-checked afterwards.

All pictures below are from the 5/5 run of 2026-11-30: scene camera on top, the wrist photo from the same moment below.

## Overview

| Action | What it does | Code | On the robot |
|---|---|---|---|
| Explore | Raise the arm, open the gripper, take one look-down photo left, centre and right; look down in front of the base if something is missing | `belief.look` | ✅ |
| Locate | Look once at one spot; before a placement, two close looks above the cup mouth, fused with earlier results | `belief.look_at`, `belief.locate_cup` | ✅ |
| Measure | Touch the tabletop with the fingertips; read the jaw opening after closing; judge the result from pixel evidence and two-view parallax | `motion.probe_down`, `RealArm.gap`, `belief.in_cup_evidence`, `belief.stand_check` | ✅ |
| Grasp | Top grasp of a lying item near its far end; thin items touch the table first; back off if the jaw opening is out of range | first half of `skills.into_cup` / `stand_up` | ✅ |
| Place | Into a cup; stood up hanging in the fingers; switch arm configuration and place upright | `into_cup`, `stand_up`, `place_vertical` | ✅ |
| Nudge | Grip and pull closer; carry to a free spot and lay down again; move a standing item home; move an empty cup | `pull_closer`, `relocate`, `move_standing`, `move_cup` | 🔶 |
| Push | Gripper closed as one finger, sliding along the tabletop to push an item aside | `plan_push` → `push` | ⬜ offline only |
| Park | Fold and drop torque on the whole arm | `pipeline.park`, `tools.park()` | ✅ |

✅ verified on the robot · 🔶 done on the robot, few samples · ⬜ offline only. Preconditions, parameters and failure reasons of each skill: [skills.md](skills.md).

## Explore and locate

![Explore, locate, re-check](img/seq_perceive.jpg)

- **Explore** (1–3): at the scan poses the TCP is 25 cm above the tabletop and the base turns ±0.5 rad. The three images go to the multimodal model in parallel; it points at both ends of each item, its pose and which end is which, and at the cup mouths. Pixels are projected onto the tabletop with the camera calibration and the views are cross-checked. One scan takes about 50–60 s.
![The model points at each item in the three scan views](img/perception_pointing.jpg)

- **Locate** (4): before putting an item into a cup, the open gripper moves above the cup mouth and takes two close looks at different pitches. The mouth centre pointed at by the model is checked against a colour contour fit and fused with this run's earlier close looks; if they disagree, confidence drops, and below the threshold the arm does not act.
- **Position memory**: after the opening scan each item is taken from memory; an item seen only in part gets one more look before acting (about 12 s).
- **Re-check** (5, 6): one look at the target after every step, see "Measure".

## Measure

| Quantity | How | Threshold |
|---|---|---|
| Tabletop height | `probe_down`: step straight down until the joint torques deviate from the gravity model | 0.8–1.0 Nm (about 5 N at the fingertips) |
| Is it held, and is it the right item? | Jaw opening after closing | < 1.2 mm = empty grasp; outside the item's `gap_mm` range = wrong item or held askew |
| Is it in the cup? | In the re-check look, one end lies inside the cup-mouth ellipse | Inside = in the cup (a point on the tabletop cannot project inside the mouth) |
| Is it standing? | Two looks from different poses; compare where the top end projects onto the tabletop | > 4.5 cm apart = standing, < 2.5 cm = lying |
| How far off did it land? | Replay a recording and compare the grasp point at release with the foot point seen afterwards (`scripts/offline/landing.py`) | Goes into `lead` / `side` in `config/workflow.json` |

A top-down image cannot tell a standing bottle from one lying head-outward, so standing versus lying is decided by parallax, not by appearance.

## Grasp and place: into a cup

![Eight steps of putting an item into a cup](img/seq_into_cup.jpg)

Toothpaste and the two toothbrushes. The whole path (approach, lift, turn vertical, carry, lower, retreat) is planned at once and collision-checked before the arm moves:

1. **Approach**: open the gripper to 78 mm, go above the grasp point, then straight down. Thin items such as toothbrushes: touch the tabletop with the fingertips, then lift 3 mm.
2. **Grasp**: near the far end (further back automatically when the item lies against a cup). Read the jaw opening; if it is wrong, open and back off.
3. **Lift**: gravity compensation includes the held item; check the jaw opening again and stop if it dropped.
4. **Turn vertical**: turn it upright, relax the grip to `hang_force` and jiggle up and down so it hangs plumb.
5. **Carry**: to above the cup mouth; if a straight carry is not possible, retract and turn only the base.
6. **Lower**: along the vertical line above the cup centre; stop higher if the cup already holds something.
7. **Release**: open slowly.
8. **Retreat**: rise, then re-check.

## Place: stand it back up

Hand wash (hangs in the fingers): grip the pump end, lift and turn vertical, move above the foot point, lower straight down, release slowly, back off 4 cm along the tool so the fingers clear it, then rise 8 cm (a direct joint-space retreat would sweep the fingertips through the item just placed).

![Hand wash stood back up](img/seq_stand_at.jpg)

Facial cleanser (does not turn in the fingers): in the normal arm configuration it would still be tilted when it touches down, so the arm switches to an elbow-to-the-side configuration, the item is within 3° of vertical, aligned above the foot point and lowered straight down.

![Facial cleanser placed upright](img/seq_upright.jpg)

The foot point is corrected by `lead` / `side` (how far ahead of / beside the grasp point the bottom lands), and the row is aligned to the neighbouring cup (`align_to` in `config/scene.json`).

## Nudge and push

When no placement path exists (the item lies against a cup, or is too far), the run tries these in order, looking again and re-planning after each:

| Option | Action | When |
|---|---|---|
| Grasp further back | Grip further from the far end | The far end is against a cup and the hand cannot get down |
| Pull closer (`pull_closer`) | Grip a reachable part, lift 4 cm, translate, lay flat | Too far for a good grasp angle |
| Relocate (`relocate`) | Grip the middle, carry to a free spot, lay it down pointing radially outward | Any grasp in place would hit something |
| Push (`push`) | Gripper closed, fingertips on the tabletop, slow slide (0.12 rad/s) | Cannot be gripped and there is no free spot |
| Move standing (`move_standing`) | Angled grasp near the top → lift → translate → touch down | Already standing but > 3 cm from home |

## Lower layers

| Layer | Interface | Purpose |
|---|---|---|
| Arm `link.RealArm` | `move(q)`, `follow(path)` | All joints start and stop together; a whole path is time-parameterised (speed and acceleration limits, slowing at corners) and uploaded at once |
| | `grip(opening)`, `grasp(force)`, `squeeze(force)`, `open()`, `gap`, `home_gripper()` | Gripper: go to an opening or stall, close until it holds, change the force while holding, home |
| | `shot(path)`, `park()` | Wrist photo with joint angles; drop torque in the folded pose |
| Planning `motion.Planner` | `reach`, `solve`, `line`, `tcp` | Inverse kinematics, straight TCP lines, forward kinematics |
| | `skills.hand_hits`, `skills.sweep_ok` | Collision checks of the hand (fingers, palm, camera housing) and the held item against cups, standing items, walls and the tabletop |

## Calling them

Whole items (moves the arm; read [runbook.md](runbook.md) first):

```python
from r1task.agent import tools
tools.observe()                  # explore + locate: scan, update the position memory and the dashboard
tools.tidy_item("toothpaste")    # one item: locate → plan → grasp → place → re-check
tools.park()                     # fold and drop torque
```

Plan only, no motion (runs offline; more examples in `tests/test_offline.py`):

```python
from r1task.real import skills
from r1task.real.motion import Planner

P = Planner()
plan = skills.plan_into_cup(P, bottom_xy=[-0.116, 0.028], top_xy=[-0.195, 0.168], length=0.20,
                            cup_xy=[-0.309, 0.054], cup_rim_z=0.096, from_top=(0.03, 0.045, 0.06), grasp_z=0.019)
print(None if plan is None else plan["into_cup_m"], skills.WHY)    # None = not feasible; WHY says which step failed
```

Run it with `scripts/py` (it sets the interpreter and import path). The same tools are offered to external agents over MCP: `scripts/py -m r1task.agent mcp`.
