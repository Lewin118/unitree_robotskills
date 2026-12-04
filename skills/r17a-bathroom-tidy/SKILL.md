---
name: r17a-bathroom-tidy
description: Tidy a bathroom counter on a real R1-7a arm with a Dex1-1 gripper and one wrist RGB camera. Toothpaste and two toothbrushes go into their cups; the facial cleanser and the hand wash are stood upright back in their row. A multimodal model points at the items in the wrist image and judges each step; planning, collision checks and motion are code in src/. Use it to check the setup, start the services, run and supervise a tidy run or a single item, diagnose failures, tune the workflow and report results.
metadata:
  version: "1.0.0"
  language: en
---

# R1-7a bathroom counter tidy (real robot)

English | [中文](SKILL.zh.md)

Safety boundary of this skill: [safety.md](safety.md).

All numbers here were measured on one robot, one tabletop and one set of items. They are starting points, not laws. Setup (controller, Python environment, model access, calibration and scene data) is in the [README](README.md).

Read these when the situation applies:

- Before the first run on a site, or when something does not start: [docs/runbook.md](docs/runbook.md). The dashboard page: [docs/dashboard.md](docs/dashboard.md).
- To know what a run does at each step and why it retried, deferred or gave up: [docs/workflow.md](docs/workflow.md).
- Before changing a parameter or a skill, and to see how far each skill is verified: [docs/skills.md](docs/skills.md); the base actions step by step: [docs/actions.md](docs/actions.md).
- Before changing perception, grasping, placing or verification, or when investigating a failure: [docs/lessons.md](docs/lessons.md). Most ideas that look obvious have been tried.
- Gripper readings, calibration, reachability, fault recovery: [docs/hardware.md](docs/hardware.md).

Run every command from the skill directory. `scripts/py` runs Python with the right interpreter, import path and working directory. The dashboard, the thinking chain and the failure reasons (`why`) are in Chinese; the code matches on those strings, so quote them as they are.

## Rules

- **A person is on site with the hardware emergency stop within reach, and no hand is in the workspace, before anything moves.** Ask if you do not know. The dashboard stop only takes effect after the current item.
- **Never release torque unless the arm is in the folded rest pose.** Use `tools.park()`, which folds first. Stopping the controller in any way ends with torque off shortly after: `scripts/stop_arm.sh` without `--release` exits without sending mode 0, but once the controller is gone the motor command watchdog times out and the motors fall back to mode 0. So only stop it, with or without `--release`, in the folded rest pose or with the arm supported. On an anomaly, leave the arm holding its pose and report.
- **Only `slow_move` touches the serial port.** Do not start a second program on it, and stop `slow_move` before using any SDK tool.
- **One motion task at a time.** Motion tools share the lock `state/arm.lock`; 「机械臂正被占用」 (the arm is in use) means wait or find the earlier process, not force.
- **Do not leave the arm powered and idle.** Holding a pose heats the elbow (67°C after about 50 minutes). Park when you are done or waiting for the user.
- **Do not restart the dashboard while a run is recording**; the recording lives in that process.
- **Do not answer the dashboard's 「需要你确认」 (needs your confirmation) prompt yourself.** It is for the person looking at the table. Unanswered, it falls back to the geometric verdict after 20 s.
- **Run recovery and torque commands on their own**, never chained after a step that may fail.
- **If a skill's plan returns nothing, the action is not feasible from here.** Do not loosen a threshold to force it; read the reason and change the situation (see "When an item fails").
- **A run can stop early in two ways. In both, find the cause before starting again; do not loop on retries.**
  - An exception inside one item: its `why` starts with 「异常：」 (exception:), the log says 「程序出错，整轮停止」 (program error, the whole run stops), and the run still ends normally with 「整理结束」 (tidying finished) and parks.
  - 「工作流中断：…」 (workflow aborted: …): an error outside an item (controller lost, joint feedback stale, arm busy, motors too hot, a perception error during prepare). The run process parks the arm only if the controller is still running (it never restarts a dead controller: the arm may be lying on the table), then exits non-zero.
  - The traceback is in `state/agent_run.log` for a run started from the dashboard, and on the terminal for a foreground run.
- **If every item fails the same way, suspect hardware and readings first** (gripper zero, camera, controller log, PC load), not perception or planning.

## Procedure

1. **Offline check.** `scripts/check.sh` must end with `✓ all checks passed`. It needs no hardware and no model access.
2. **Start the services.** `scripts/start_all.sh`, then confirm:
   - `frames/wrist.jpg` is being rewritten (required); `scene.jpg` and `top.jpg` are optional and only affect the recording;
   - the dashboard answers at `http://127.0.0.1:8099/`;
   - the model credentials are set in the environment the dashboard was started from (a run started from the dashboard inherits them).
3. **Pre-run checks** (table in [docs/runbook.md](docs/runbook.md)). First run `scripts/py scripts/preflight.py`. It is read-only and prints ok / WARN / FAIL per line: Python packages, shipped data, workflow validity, controller binary, serial port, ffmpeg, wrist camera frames, dashboard and its model credentials, another active run or trial, arm state and temperature, host memory. Exit code 1 means at least one FAIL; fix it before going on. `--model` adds one real model call. Then do the visual checks it cannot do. Look at `frames/wrist.jpg` and, if present, `frames/scene.jpg`:
   - both cups stand upright at their places;
   - the facial cleanser lies with its crimped tail at the far end (cap towards the base); if not, ask the user to turn it, because the run refuses it on every attempt otherwise;
   - nobody is reaching into the workspace.
4. **Start the run.** It takes about 12 minutes, so start it detached and poll:
   ```bash
   curl -s -X POST "http://127.0.0.1:8099/api/agent/run"                        # all items in workflow order
   curl -s -X POST "http://127.0.0.1:8099/api/agent/run?items=brush_black,cleanser"   # only these
   ```
   The same run in the foreground: `scripts/py -m r1task.agent run [items…]`; it prints to the terminal and does not write `state/agent_run.log`. The run starts the controller if needed (about 13 s), homes the gripper by opening it fully (about 4 s; anything in the fingers drops), scans, then works through the items.
5. **Watch it.** Poll every 30–60 s:
   - `logs/agent.jsonl`: one JSON object per line (`t`, `stage`, `kind`, `text`); the last lines say what it is doing and why;
   - `state/tidy/log.jsonl`: one line per attempt (`item`, `ok`, `why`, `skill`, `by`);
   - `state/skill/*.jpg`: wrist photos at the key points of the current skill (`_1at` before closing, `_2closed` after);
   - `state/agent_run.log`: output of the run process, only for a run started from the dashboard (`/api/agent/run`); a foreground run prints to the terminal. A traceback here is an exception: the run stops, unless it was 「没到位」 (did not reach the target), which is retried.
   Tell the user what is happening in plain words. Do not intervene while a skill is executing.
6. **Stop early if needed.** `curl -s -X POST http://127.0.0.1:8099/api/agent/stop` stops after the current item and parks. The stop is checked when the next item is chosen, so a pending retry of the current item still runs first. For anything urgent the person on site uses the emergency stop.
7. **Finish.** The run folds the arm and drops torque itself and writes 「整理结束：n / 5 件完成」 (tidying finished: n of 5 done). If it ended abnormally and the controller is still alive, park: `scripts/py -c "from r1task.agent import tools; tools.park()"`. Confirm with `pgrep -x slow_move` (no output = torque off).
8. **Check the result yourself.** Read `frames/scene.jpg` (or the last wrist looks in `state/tidy/`) and compare with what the log claims. The 2026-11-26 runs include two where all five items were placed and the log said otherwise.

## One item, or looking only

| Goal | Command |
| --- | --- |
| Look without manipulating (the arm rises and looks left, centre, right), then park | `scripts/py -c "from r1task.agent import tools; print(tools.observe()); tools.park()"` |
| Tidy only some items | add the item ids to the run: `toothpaste`, `brush_black`, `brush_cream`, `cleanser`, `handwash` |
| Practise one subtask with its start-condition check and score keeping | `scripts/trial.sh <subtask> [times]`; list with `scripts/py -m r1task.core list` |
| Check a subtask's start conditions only. This moves the arm: it starts the controller, homes the gripper, scans (model calls), then folds and drops torque | `scripts/py -m r1task.core check <subtask>` |
| Drive tool by tool from an agent host | MCP server: `scripts/py -m r1task.agent mcp` (tools `observe`, `tidy_item`, `run_workflow`, `park`, …) |

The order matters: toothpaste before the black toothbrush (it often lies on top of it, and both share the pink cup), and the facial cleanser before the hand wash (the cleanser's place is between the hand wash and the pink cup, with about 5 cm on each side; once the hand wash stands there the hand no longer fits).

## When an item fails

The run already applies these rules ([docs/workflow.md](docs/workflow.md)); they are listed so you can explain what happened and decide what to ask the user.

| `why` contains | Meaning | What the run does | What you do |
| --- | --- | --- | --- |
| 「抓空」 (empty grasp), 「掉了」 (dropped), 「没立住」 (did not stay standing), 「没到位」 (did not reach the target) | The action was tried and did not work | Looks again and retries once | If it fails twice, look at `state/skill/` photos before proposing a change |
| 「没看到」 (not seen) | The item is covered, at the base, or out of the scan range | Defers it to the end, once. If it fails again while other items are still queued, gives up (no retry on the spot). As the last item it retries on the spot, up to the 3rd attempt | Check `state/tidy/wl_*.jpg`; ask the user to uncover it if it is truly hidden |
| 「规划不出来：…」 (no plan found: …) | No collision-free path; the text after the colon says which stage | Tries a grasp further back, then carrying it to a free spot, then pushing it aside; then defers, by the same rule as 「没看到」 | 「去夹时手会碰到杯子」 = too close to a cup with no free spot: ask the user to move it 5 cm away |
| 「洗面奶盖子朝外躺着」 (cleanser lying with its cap at the far end) | Unsupported orientation | Refused on every attempt. The reason starts with 「规划不出来：」, so it is deferred to the end and retried there, with the same result unless a person turned it and it is seen again | Ask the user to turn it tail-out before the run |
| 「杯子倒了」 (cup knocked over), 「没立着」 (not standing), 「倒立」 (upside down) | Needs a person | Gives up on the item | Ask the user to reset it |
| starts with 「异常：」 (exception:), except 「没到位」 | Program error inside one item | Stops the whole run: logs 「程序出错，整轮停止」, then ends normally with 「整理结束」 and parks | Read the traceback; do not restart until the cause is known |
| every item 「抓空」 and the fingers stay open in the photos | Gripper zero is wrong | — | Check `gripper.zeroed` and `gripper.q` in `state/arm.json` (open ≈ 15.5); see [docs/hardware.md](docs/hardware.md#gripper) |
| 「关节反馈已 N s 没更新」 (joint feedback stale for N s) | The controller exited | Stops with 「工作流中断：…」; the run process exits non-zero | `tail state/arm.log`; a burst of `CRC Error` lines points to a stalled PC (`journalctl -k \| grep -i oom`) |

If the same item has failed twice with the same symptom, stop and look for a different cause instead of trying a third variant.

## Changing parameters

- Parameters are in `config/workflow.json` (per item: `from_top`, `grasp_z`, `force`, `lead`, `side`, `lower`, …; global: `speed`, `retries`, `judge_conf`, …). The meaning of each is in [docs/skills.md](docs/skills.md). Change them there, not the defaults in code; saving validates the safe ranges and keeps the previous version under `state/workflow_history/`.
- Site and prop geometry (tabletop height, walls, cup and item dimensions, the item descriptions given to the model) is in `config/scene.json`; re-measure it when the counter, the cups or the items change, and validate with `scripts/py -m r1task.real.scene`.
- **One change per trial.** Verify it on a single item (`scripts/trial.sh`) before a full run. On 2026-11-25 consecutive runs in one evening got worse each time because several things changed between runs.
- **Measure before compensating, and use one method for the same quantity.** For landing offsets use `scripts/offline/landing.py` on recordings.
- Placement that is 1–2 cm off is within the known precision; do not chase it with larger offsets.

## Changing code

Follow [docs/development.md](docs/development.md). In short: reproduce offline from a recording (`scripts/offline/`), add a regression test for the position that failed, pass `scripts/check.sh`, verify on the robot with a look-only pass, then one item, then a full run. A new skill has a `plan_*` function that only computes and an execution function that only follows the plan, is registered in the catalog as `untested`, and is promoted only after it has worked on the robot.

## Reporting

Report per run: the recording id (`state/rec/<id>/`, result and notes in `meta.json`), the item count confirmed on the image out of five, and for each item the skill used, the number of attempts and the `why` of each failure quoted as logged. Add the total time, any prompt the person answered, and anything that touched or moved another item. Count an item as placed only if you saw it in the final image. If the scope was reduced (fewer items, an item reset by hand), say so and do not change the denominator.
