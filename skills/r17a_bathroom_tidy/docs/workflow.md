# Workflow: one tidying run from start to finish

English | [中文](workflow.zh.md)

This document explains every step that happens after 「开始整理」 (Start tidying) is pressed: who decides, on what basis, what the thresholds are, and what happens after a failure.
Layers and processes are in [architecture.md](architecture.md), the details of each skill in [skills.md](skills.md), and how to operate the system in [runbook.md](runbook.md).

Code entry points: `scripts/py -m r1task.agent run` → `src/r1task/agent/graph.py` (full run) → `r1task.agent.tools.tidy_item` → `r1task.real.tidy_run.do_item` (one item).

## 0. Overview

```
prepare ─► choose ─► act ─► review ──────┬─ done ───────────────────► choose
   │          │                          ├─ retry ──────────────────► act
   │          └─ all attempted ─► finish ├─ defer to the end ───────► choose
   │                                     └─ give up / program error ► choose / finish
   └ read the workflow · configure · scan at the start
```

Default order (`order` in `config/workflow.json`): **toothpaste → black toothbrush → cream toothbrush → facial cleanser → hand wash**.

| Why this order | |
|---|---|
| Toothpaste before the black toothbrush | The toothpaste often lies on top of the toothbrush; once the toothpaste is in the cup it sits on the outer side, and the toothbrush's drop point is shifted toward the near side |
| Facial cleanser before the hand wash | The facial cleanser's position is squeezed between the hand wash and the pink cup, with about 5 cm on each side; if the hand wash is stood up first, the hand that places the facial cleanser vertically cannot reach in |

The order is decided by rules (`settings.agent.reason = rule`). When it is set to `llm`, the model looks at the world model to pick the next item and to decide what to do after a failure, but it can only choose among the options the rules allow.

## 1. prepare: preparation

1. The dashboard opens a recording (`settings.auto_record`; if a person is already recording manually, it does not interfere). This comes first, before the controller is started.
2. Read `config/workflow.json` and validate it (`workflow.validate`; exits immediately if invalid); push the parameters into the modules (`tidy_run.configure`).
3. Take the arm lock `state/arm.lock`; start the controller if it is not running (about 13 s); do not start when a motor is ≥ 60°C; once the controller is up, open the gripper fully and zero it once (about 4 s, see [hardware.md § Gripper](hardware.md)). This step (`pipeline.ensure_arm`) runs again at the start of every item, so the 60°C check also applies between items (§4).
4. **Scan at the start** (skill `scan`): three looks, left, centre and right; if not everything is found, two more looks down at the area right in front of the base. After that every item uses the position memory directly, with no further full sweep (`tidy_run.FAST`).
5. Write the world model and the plan; the memory map and the step bar on the dashboard start updating.

What the scan gives for each item: `pose` (lying / standing), `xy`, and for lying items also `top` (the far end) / `bottom` / `length` / `cut` (one end not fully in frame) / `head_out` (whether the end that should point up is the far end).
For the two cups: `xy`, `conf`, and the differences between the views.

## 2. act: one item (`tidy_run.do_item`)

### 2.1 The opening shared by all items

| Step | Rule |
|---|---|
| Get the position | Use the position memory; scan again only when the item is not in the memory (it failed last time and it is unknown where it fell) |
| Seen only in part | A toothbrush or the hand wash that was `cut` in the opening sweep → one more look of its own before acting (about 12 s). It was most likely under something else, and what was on top may have been taken away by now |
| Near end not fully in frame | The far end is trusted; the near end is derived from the real length of the item (`_fix_length`) |
| Already fine | Standing and < 3 cm from the home position → counted as done straight away |
| Not found | Returns 「没看到」 (not seen) |

### 2.2 Items that go into a cup (toothpaste, the two toothbrushes)

```
close look to locate the cup ──► plan the whole put-in path ──► execute into_cup ──► re-check look
     │                                     │ no solution
     │                                     ▼
     │        change approach (at most two times): carry to a free spot and lay down again → nudge aside → look again → plan again
     └ confidence < 0.6 and the difference from this run's earlier close looks ≥ 2.5 cm → do not act
```

1. **Cup localisation** (`locate_cup`): two close looks every time before a placement (putting the previous item in may have moved the cup), fused with the earlier close looks of this run.
2. **Drop point**: the cup centre; when there is already something in the cup → shifted 1.5 cm toward the base side, and the item is released when its lower end is 5.5 cm above the tabletop (3.5 cm for an empty cup), so it is not pressed down against what is already inside.
3. **Planning** (`plan_into_cup`): try the grasp points in the order of `from_top` and the pitch-down angles 80/75/70°; each candidate must satisfy:
   - while reaching for the grasp / lifting / turning vertical, the hand never enters an obstacle cylinder (`hand_hits`); the item in the hand does not sweep a cup;
   - the lowest point of the fingertips is ≥ 1.5 cm above the cup mouth; the item is released only when its lower end is ≥ 4 cm inside the cup mouth.
   - When the item touches a cup, a grasp point further back is chosen naturally (for the black toothbrush it moves back to 7 cm from the brush head); during the lift the gripper is levelled as it rises.
4. **No plan found** (at most two times):
   - `_stage_spot` looks for a free spot within −65°~+15° in front of the base: laid radially pointing outward, far enough from standing items, and **the whole path really can be planned from there** → `relocate` carries it over;
   - no free spot → `_push_aside` looks for a direction in which its far end can be nudged aside by 7 cm → `push`;
   - neither → returns 「规划不出来：<卡在哪一步>」 (no plan found: <the step where it got stuck>).
5. **Gate**: plan score = 1 − tilt at release/45° − (a further 0.2 off when it goes < 6 cm into the cup); below `settings.min_plan_score` it does not act (default 0.5; the key is not in the shipped config, add it to change it).
6. **Expected success rate** (display only, does not affect decisions): the actual success rate of this item over its last 12 attempts (add-one smoothing), adjusted by ±10% according to whether this score is higher or lower than usual.
7. **Execute** `into_cup`; a jaw opening outside the `gap_mm` range after gripping = wrong item gripped / gripped askew; release and retreat.
8. **Re-check look**: one look at the cup → pixel evidence (whether one end is inside the cup-mouth ring) + judging from the image, see §3.

### 2.3 Items that stand on the tabletop (facial cleanser, hand wash)

**Target position** (`_row_home`): front-back (x) is taken from the pink cup; left-right (y) = pink cup + the spacing between the two in the memory map. The pink cup position used is the one from the first close look of this run (the cup was still empty then, so it is the most accurate).

**Which way the end that should point up is facing** (`head_out`) decides which path is taken:

| Situation | What is done |
|---|---|
| Far end (the facial cleanser's crimped tail at the far end / the hand wash's pump head at the far end) | Stand it directly at the home position (below) |
| Toward the arm, and it hangs down between the fingers (hand wash) | No turning around: grip that end directly and lift; it hangs into the right orientation by itself. That end is < 16 cm from the base and cannot be gripped → first move the whole item outward |
| Toward the arm, gripped rigidly and does not hang (facial cleanser with the cap at the far end) | **Cannot be done at present**; returns 「规划不出来：洗面奶盖子朝外躺着…」 (no plan found: the facial cleanser is lying with its cap at the far end…). The reason starts with 「规划不出来：」, so the item is deferred to the end and retried there: it is refused on every attempt (same result unless a person turned it and it is seen again). Ask the user to turn it tail-out before the run. See Known limitations |
| Cannot tell | Does not act; returns 「没看到：分不清洗面奶哪头是盖子，没有动手」 (not seen: cannot tell which end of the facial cleanser is the cap, did not act) |

**Standing it at the home position**:

- Hand wash (`hang = 1`) → skill `stand_at`: after lifting and turning vertical it hangs plumb between the fingers; translate to above the foot point and lower it straight down. The grasp point is pulled back by `lead` (its lower end lands about 1 cm in front of the grasp point).
- Facial cleanser (`upright = true`) → skill `upright`: switch to the arm configuration with the elbow to the side; the item is ≤ 3° from vertical; align it vertically, then lower it straight down.
  - When the sideways compensation brings the hand too close to the pink cup, the drop point moves aside along the row by 0.5 / 1 / 1.5 cm (front-back position unchanged);
  - no plan found (a standing item next to it blocks the hand) → fall back to `stand_tilt` (touch the tabletop tilted 25~40°, then straighten; unreliable).
- Too far away for a good grasp angle to reach it → `pull_closer` pulls it closer once, then try again.

**Re-check look**: the facial cleanser uses two-view parallax (`stand_check`); for the hand wash, one look at the foot point. See §3.

## 3. Re-check look: did this step succeed (`judge.verify`)

Three sources, in order of trust:

| Source | Used for | How it judges |
|---|---|---|
| **Pixel / geometric evidence** (marked `strong`) | Cup placement: whether one end is inside the cup-mouth ellipse (`in_cup_evidence`)<br>Standing: the difference between the positions where the top end projects onto the tabletop in two views (`stand_check`, > 4.5 cm standing, < 2.5 cm lying) | When there is evidence, it is given to the model together with the image |
| **Judging from the image** (the multimodal model) | Every step | Returns done / failed / unsure + confidence; it also reports whether anything else was knocked over |
| **A person** (dashboard pop-up) | The model is unsure (unsure, or confidence < `judge_conf` 0.7) | Waits `judge_ask` seconds (20); if nobody answers, the geometric verdict is used |

Ruling:

1. There is `strong` evidence, it contradicts the image conclusion, and the image confidence is < 90% → **the evidence decides**, no person is asked.
2. Otherwise, if the image judgement is confident → follow the image judgement.
3. Otherwise ask a person; nobody answers → use the geometric verdict.
4. The model API fails → use the geometric verdict.

Every judgement is logged together with the geometric verdict in `state/tidy/judge.jsonl`, so it can be compared afterwards who judged correctly.

Why evidence is needed: the wrist camera shoots from above, so **a standing soft tube looks the same as a lying one, and a toothbrush leaning on the cup rim looks as if it were lying across the cup**.
On 2026-11-26 each of these two misjudgements occurred, and each caused a tidying run that had actually succeeded to be recorded as a failure.

## 4. After a failure

The `review` node chooses by the rules below (`graph.recover_options`, covered by unit tests):

| Result for this item | Other items still to do | Already the last item |
|---|---|---|
| The motion did not succeed: 「抓空」 (empty grasp), 「掉了」 (dropped), 「没立住」 (did not stay standing), 「没到位」 (did not reach the target)… | Retry (look again), up to `retries` (1) times | Same as left |
| 「没看到」 (not seen) / 「规划不出来」 (no plan found) | **Defer to the end** (each item is deferred only once): wait for the others to be put away and the tabletop to be cleared. An item already deferred once that fails this way again while other items are still queued is given up (no retry on the spot) | Retry on the spot, up to the 3rd attempt at most |
| `why` contains 「杯子」 (as in 「杯子倒了」, cup knocked over), 「没立着」 (not standing) or 「倒立」 (upside down), and neither 「没看到」 nor 「规划不出来」 | Give up (a person has to deal with it) | Give up |
| **Program exception inside one item** (`why` starts with 「异常：」 (exception:), except 「没到位」) | **The full run stops**: the log says 「程序出错，整轮停止」 (program error, the whole run stops), then the run ends normally with 「整理结束」 and parks | The full run stops |

- 「没到位」 means the hand was blocked by something (it could not follow the commands); it is handled as a motion failure. After it occurs, the gravity-compensation correction is reset to zero and is not carried over to the next item.
- After an action failure (a failed verification, or an exception) the item is cleared from the position memory: it must be looked at again before a retry, and may not be grasped again at the old position. After 「规划不出来」 and after a cup-confidence failure (「没看到：…定位把握不够…」) the remembered pose is kept and reused; only a half-seen toothbrush or hand wash gets a fresh look (§2.1).
- 「工作流中断：…」 (workflow aborted: …) is a different ending: an error outside an item (controller lost, joint feedback stale, arm busy, motors too hot, a perception error during prepare). The run process parks the arm only if the controller is still running (it never restarts a dead controller: the arm may be lying on the table), then exits non-zero. A run that reaches 60°C between items ends this way, with 「工作流中断：电机 […]°C，太热，歇一会儿再来」, and folds the arm and drops torque.
- The reason for stopping the full run: carrying a bug forward only makes the tabletop messier and messier (this happened on 2026-11-25).

## 5. finish: wrapping up

Retract to the folded rest pose and drop torque → the recording stops, the result of each item is written into the recording notes, and the result is marked 「成功 / 部分成功 / 失败」 (success / partial success / failure) → the world model writes 「整理结束：n / 5 件完成」 (Tidying finished: n / 5 done).
A person clicking 「做完这件就停」 (Stop after this item) on the dashboard = writing `state/agent.stop`; when the `choose` node sees it, it goes straight to `finish` (the arm does not stop in mid-air). The stop is checked only when the next item is chosen, so a pending retry of the current item still runs first.

## 6. Thresholds at a glance

| Threshold | Value | Where | When below / exceeded |
|---|---|---|---|
| Cup localisation confidence | 0.6 | `tidy_run.do_item` | Nothing is put in (unless the difference from this run's earlier close looks is < 2.5 cm) |
| Plan score | `settings.min_plan_score`, default 0.5 (not in the shipped config; add the key to change it) | Same as above | Does not act |
| Depth into the cup | ≥ 4 cm | `skills.plan_into_cup` | This grasp is rejected |
| Fingertips above the cup mouth | ≥ 1.5 cm | Same as above | This grasp is rejected |
| Hand to a cup / a standing item | Cup-mouth radius + 1.5 cm; radius of the standing item + 2 cm | `tidy_run._avoid`, `skills.hand_hits` | This grasp is rejected |
| Clearance above the tabletop in large moves | Hand ≥ 5 cm, arm (link centres) ≥ 9 cm; final lowering segment 4 / 6 cm | `skills.sweep_ok` | This path is rejected |
| Walls and the block behind the items | Side wall y ≥ −0.245, back wall x ≥ −0.58, 3 cm kept clear in front of the block | `skills.WALL_*`, `BLOCKS` | This path is rejected |
| Standing / lying parallax | < 2.5 cm lying, > 4.5 cm standing | `belief.decide_pose`, `stand_check` | In between = undecided |
| A standing item is only at its home position | 7 cm | `belief.decide_pose` | Anything further away counts as lying |
| Image judgement confidence | `settings.judge_conf` 0.7 | `judge.verify` | Ask a person |
| Grip force | 0.2~0.9 | `workflow.validate` | The configuration cannot be saved |
| Motor temperature | Every item starts with `ensure_arm`, which refuses at ≥ 60°C. The in-run rest (`settings.rest_temp_c`, then torque off for `settings.rest_seconds`) only happens if `rest_temp_c` is set below 60; with the shipped 62 it never triggers. 72°C: `RealArm` refuses to move | `pipeline.ensure_arm`, `tidy_run._cool`, `link.TEMP_STOP` | At 60°C the run does not start, or stops between items with 「工作流中断：电机 […]°C，太热，歇一会儿再来」, folds the arm and drops torque |
| Joint speed | `settings.speed` 0.3 rad/s (0.1~0.4) | `link.plan_timing` | — |

## 7. What each step leaves behind

| When | Written to | Content |
|---|---|---|
| Every judgement / motion | `logs/agent.jsonl` (the dashboard thinking chain) | Phase explore / inspect / reason / execute / verify + one sentence + confidence |
| After every attempt | `state/tidy/log.jsonl` | Item, skill, success or not, reason, who judged, score |
| Every re-check look | `state/tidy/judge.jsonl` + `state/tidy/judge/*.jpg` | Image conclusion, geometric verdict, final ruling |
| Key positions of a skill | `state/skill/*.jpg` | Wrist camera photos (grasped or not, before and after setting down) |
| Full run | `state/rec/<id>/` | Three camera streams + joints + world model; can be replayed and exported as a film |

## Known limitations

Ordered by their effect on the success rate:

1. **The facial cleanser cannot be done when it lies with its cap at the far end**. The `turn_lying` (turn around) code exists but has not been verified on the real robot; for now it is refused on every attempt, with an explanation (the reason starts with 「规划不出来：」, so it is deferred to the end and refused again there). Ask the user to turn it tail-out before the run: when laying the items out, the crimped tail must be at the far end.
2. **Grasping the black toothbrush is unreliable when the toothpaste lies on it** (7/9): its position is estimated through the toothpaste. "One more look of its own before acting" has been added; there are still few samples.
3. **Drop-point accuracy is about 1~2 cm**: the pose of the item in the hand is not exactly the same every time; a fixed compensation (`lead` / `side`) is used now, and there is no in-hand pose estimation.
4. **The green cup sits about 1.5 cm further back than the pink cup**: the cups are glued down and the program cannot change that; for the whole row to line up, a person has to move the green cup.
5. **Unknown objects are not in the obstacle list** (potted plant, square bottle, tissues): they are avoided by not placing anything on that side. The position of the block behind the items is in `blocks` in `config/scene.json`; if it is moved it has to be measured again.
6. **The scan pose is not far from the toothpaste in the cup**: at the scan pose the fingertips are 23 cm above the tabletop, and the top of the toothpaste in the cup is at about 20 cm.
7. **Each image waits 12~15 s for the model**: a considerable part of a run of about 12 minutes is spent waiting.
8. **The pass threshold of the single-subtask trials has not been recalibrated**: the scores of the single-subtask trials (`scripts/trial.sh`) are stored in `state/trials/`; all verification after 2026-11-26 was done as full runs.
9. **Verified on one tabletop and one set of props only**.
10. **The thinking chain, the failure reasons and the dashboard UI are in Chinese**: the `why` a skill returns is a Chinese sentence, and the retry rules and failure classes match on the characters in it (see [skills.md § Failure classes](skills.md)).
