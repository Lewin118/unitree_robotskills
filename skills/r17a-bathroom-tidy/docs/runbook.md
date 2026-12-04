# Runbook (real robot)

English | [中文](runbook.zh.md)

For the person who is about to run this system: how to start it, what to check before a run, how to run, how to record and export a film, how to stop, and where to look first when something goes wrong.
The principles are in [architecture.md](architecture.md) and [workflow.md](workflow.md). Run all commands from the skill directory.

> **Safety**: a software stop is not an emergency stop. While it runs, stay next to the emergency stop / power switch; keep your hands out of the workspace. Read the [Safety](../../../README.md#safety) section of the repository README first.
> The arm heats up in FOC even when it is not moving (2026-11-25: about 50 minutes powered, the elbow joint reached 67°C). Drop torque when it is not in use.
> Drop torque only in the folded rest pose: in any other pose the arm falls when torque is dropped.

## 1. Start the services

How to use the dashboard page itself, with screenshots: [dashboard.md](dashboard.md).

```bash
scripts/start_all.sh        # leaves what is already running alone; run it again after the machine reboots
```

| What is started | Check |
|---|---|
| Wrist / scene / overhead camera publishers (`cam_pub`) | `ls -l frames/`: the timestamps of the three jpg files keep advancing |
| Dashboard `http://127.0.0.1:8099/` | All views are moving, 「在线」 (Online) at the top right |
| Live tracking (`real.live`) | The default perception (`segment = vlm`) does not depend on the segmentation service; the segmentation service is started only when SAM3 is installed |

Only the wrist camera is required. The scene and overhead cameras are used only for recording; a run works without them.
If the wrist camera was absent when `scripts/start_all.sh` ran, no publisher was started for it: plug it in and run `scripts/start_all.sh` again (a publisher that is already running reconnects by itself).

The arm controller `slow_move` is not started here: it is brought up on demand when a task starts, and drops torque and exits when the task ends. To start and stop it by hand: `scripts/start_arm.sh`, `scripts/stop_arm.sh [--release]`.

Environment variables (they can go in `.env` in the skill directory; template `.env.example`):

| Variable | Default | Purpose |
|---|---|---|
| `ANTHROPIC_API_KEY`, or `ANTHROPIC_AUTH_TOKEN` + `ANTHROPIC_BASE_URL` | — | Judging from the image / the multimodal model pointing directly. **Perception cannot run without it** |
| `R1_VLM_MODEL` | `claude-opus-5-5` | The multimodal model used for perception |
| `R1_JUDGE_MODEL` | `settings.judge_model` in `config/workflow.json` (not set in the shipped file), then `R1_VLM_MODEL`, then `claude-opus-5-5` | The model for the per-step verdict only (`judge.verify`) |
| `R1_AGENT_MODEL` | `claude-opus-5-5` (deepseek backend: `deepseek-chat`, endpoint `DEEPSEEK_BASE_URL`) | The chat model behind 「微调」 (Tune) and `settings.agent.reason = llm`. `config/dsh/claude-model.cordis.yml` names its model itself |
| `DEEPSEEK_API_KEY` | — | Needed only when `settings.agent.backend = deepseek` or when DSH is used |
| `R1_PY` | `.venv/bin/python`, otherwise `python3` | Interpreter |
| `R1_SDK_DIR` | `./r1-7a_sdk` | The patched SDK (it contains `bin/slow_move`) |
| `R1_ARM_PORT` | `/dev/r1arm` (if present), otherwise `/dev/ttyUSB0` | Arm serial port; `scripts/find_arm_port.sh <serial>` finds it by the serial number of the USB adapter |
| `R1_WRIST_CAM` | The by-id path of JR0002 | Wrist camera device |
| `R1_PORT` | `8099` | Dashboard port |
| `R1_HOST` | `127.0.0.1` | Dashboard listen address (same as `--host`). `0.0.0.0` makes it reachable from the LAN; its POST endpoints start runs and edit the workflow without authentication, so use that only on a trusted network |
| `R1_URDF` | `assets/r1_7a_dex1/r1_7a_dex1.urdf` | URDF for the planner only; the dashboard always draws the shipped URDF and meshes |
| `R1_SAM3` | Started if the `sam3` package is installed | `1` forces the segmentation service on, `0` keeps it off |

Tasks started from the dashboard inherit the environment variables of the dashboard process: after changing the address or key of the model API, restart the dashboard for the change to take effect.

## 2. Before a run (every run)

First run `scripts/py scripts/preflight.py`. It is read-only and prints ok / WARN / FAIL per line (packages, shipped data, workflow, controller binary, serial port, ffmpeg, wrist camera frames, dashboard, model credentials, another active task, arm state and temperature, host memory); exit code 1 on any FAIL; `--model` adds one real model call. The table below still applies: it cannot see the tabletop.

| Check | How to check | What happens if it is not met |
|---|---|---|
| The wrist camera is online | The dashboard view / the timestamp of `frames/wrist.jpg` | The run cannot start. Without the scene / overhead cameras only the recording is missing |
| Prop placement | Both cups are **standing** in their own positions; the facial cleanser has its **crimped tail pointing outward** (cap toward the arm); everything is about 15~28 cm in front of the arm and preferably ≥ 5 cm from the cups | A facial cleanser with its cap pointing outward is rejected on every attempt; an item touching a cup can be done, but slowly |
| The white block behind the items has not been moved | Its position is in `blocks` in `config/scene.json` | If it has been moved, measure it again; otherwise the collision check is inaccurate |
| Motor temperature < 60°C | The URDF card on the dashboard / `state/arm.json` | The run does not start; a run that reaches 60°C between items stops, folds the arm and drops torque |
| No other task is running | The Agent bar on the dashboard shows 「待命」 (Idle) | 「机械臂正被占用」 (The arm is in use) |
| The dashboard is not restarted while recording | — | The recording is broken into two parts (this happened on 2026-11-26) |
| The computer has enough memory (`free -g` shows > 10 G available) and no other heavy job is running | — | The control loop stalls, the motor watchdog times out, and the whole arm drops out of FOC (this happened on 2026-11-30) |

## 3. Run

| To do | How |
|---|---|
| A full run | 「开始整理」 (Start tidying) on the dashboard, or `scripts/py -m r1task.agent run` |
| Only a few items | `scripts/py -m r1task.agent run brush_black cleanser` |
| Stop midway | 「做完这件就停」 (Stop after this item) on the dashboard (it does not stop in mid-air). **In an emergency use the emergency stop** |
| A single-subtask trial | `scripts/trial.sh <subtask> [count]`; list of subtasks: `scripts/py -m r1task.core list` |
| Look without acting (check perception) | `scripts/py -c "from r1task.agent import tools; print(tools.observe()); tools.park()"` (the arm rises and turns to three directions) |
| Retract and drop torque | `scripts/py -c "from r1task.agent import tools; tools.park()"` |

Every time the controller comes up, the gripper first opens fully by itself to home once (about 4 seconds; anything in the hand will drop), and only then does the scan start.

While it runs, the right column of the dashboard shows:

- The **简化** (Simple) page: which item is being done, which step, how it is being done, the expected success rate, and the result of the previous item.
- The **详细** (Detailed) page: every judgement and action (with its confidence).
- A pop-up 「需要你确认」 (Needs your confirmation): the model is not sure whether this step succeeded. **Go by what you see on site** and click 「成了 / 没成」 (Done / Not done); if you do not click within 20 seconds, the geometric check decides.

A run takes about 12 minutes. When it ends, the arm retracts and drops torque automatically. The dashboard interface and the thinking chain are in Chinese.

## 4. Tune parameters

- 「流程」 (Workflow) on the dashboard → edit the JSON directly → save (it is validated; an invalid file cannot be saved; old versions are in `state/workflow_history/`). It takes effect on the next run.
- 「微调」 (Tune): say one sentence (「洗面奶先不做」 (skip the facial cleanser for now), 「速度再快一点」 (a little faster)), the model proposes a change, and it is written to disk only when you click 「采用」 (Apply).
- The meaning of each parameter: the "Parameters" entry of each skill in [skills.md](skills.md). Safe ranges: `validate` / `RANGES` in `src/r1task/real/workflow.py`.

## 5. Record, replay, export a film

| | |
|---|---|
| Auto-record | A recording is opened automatically every time tidying starts (it can be turned off with 「自动录制」 (Auto-record) in the top bar); it is stored in `state/rec/<date_time>_episode_N_整理/` |
| Replay | Pick one under 「回放 ▾」 (Replay) in the top bar; the progress bar can be reduced with 「收起」 (Collapse) to a small pill at the bottom |
| Rename / mark the result / add a note | The ✎ after each entry in the replay list |
| Delete | The 🗑 after each entry (click twice to confirm); 「批量清理」 (Bulk clean-up) at the top deletes the failed ones / the ones shorter than 20 seconds. **Images and data are deleted together and cannot be recovered** |
| Quick export (two views + speed-up) | 「导出视频」 (Export video) in the replay bar, or `scripts/py scripts/export_video.py <recording id> --speed 2 --idle 6` (needs ffmpeg) |
| Finished film for external use | 「🎬 拍摄」 (Film) in the top bar → `/film`: choose the views, brightness, high-frame-rate recording, export (`node scripts/demo_video.mjs … --style film`; needs node, google-chrome, ffmpeg) |

## 6. Stop

```bash
scripts/py -c "from r1task.agent import tools; tools.park()"   # retract to the folded rest pose + drop torque (normal end of work)
scripts/stop_arm.sh --release                                  # the controller drops torque and exits directly: use only in the folded rest pose
```

`scripts/stop_arm.sh` without `--release` does not keep the arm up either: the controller exits without sending mode 0, but once it is gone the motor command watchdog times out and the motors fall back to mode 0. Stopping the controller in any way ends with torque off shortly after, so only stop it in the folded rest pose or with the arm supported.

When the arm has been powered and still for 3 minutes, the live tracking process (`real.live`) retracts it and drops torque, unless a run or trial process exists or some process holds the arm lock. This only works while `real.live` is running (it is started by `scripts/start_all.sh`).

## 7. Troubleshooting

| Symptom | Most likely | Do first |
|---|---|---|
| The dashboard does not open / the views do not move | The machine was rebooted and the services are not running | `scripts/start_all.sh` |
| No image from the scene and overhead cameras, the log says 「没找到相机」 (Camera not found) | The USB cameras did not enumerate | Replug the USB; the publisher reconnects by itself. If the two feeds are swapped: click 「全景⇄俯视」 (Swap scene/overhead) on the `/film` page |
| No image from the wrist camera | The device that `R1_WRIST_CAM` points to is not there | Replug; `state/cam_wrist.log`. If it was absent when `scripts/start_all.sh` ran, run `scripts/start_all.sh` again |
| 「机械臂正被占用」 (The arm is in use) | The process of the previous run is still there | `pgrep -af "r1task.agent run"`; after confirming, end it, then `tools.park()` |
| 「关节反馈已 N s 没更新」 (Joint feedback has not updated for N s) / the whole arm loses torque | `slow_move` has exited | `tail state/arm.log` (the exit code is at the end); `scripts/start_arm.sh` |
| 「关节反馈已 N s 没更新」 (Joint feedback has not updated for N s) halfway through a run, with a string of `CRC Error` in `state/arm.log` | The computer stalled (2026-11-30: another program used up the memory, kernel OOM) | `journalctl -k \| grep -i oom`, `free -g`; do not run heavy jobs on this computer during a run |
| 「关节 [..] 不在 FOC / 有故障」 (Joints [..] are not in FOC / have a fault) | The motor watchdog timeout has latched | `scripts/stop_arm.sh --release`, then start again; if that still fails, follow the recovery sequence in [hardware.md](hardware.md) |
| Every item reports 「抓空」 (Empty grasp), and the fingers stay open in the wrist photos | The gripper zero is wrong (it changes after the motor is power-cycled) | Look at `gripper.zeroed` and `q` in `state/arm.json` (about 15.5 when open); the normal flow homes automatically every time the controller starts, see [hardware.md § Gripper](hardware.md#gripper) |
| 「没到位：误差 […]」 (Did not reach the target: error […]) | The hand is blocked by something, or gravity compensation is insufficient | Look at the latest photos in `state/skill/` and at the recording; it retries once automatically |
| An item keeps reporting 「没看到」 (Not seen) | It is pressed under something, touching the base, or outside the scan range | Look at `state/tidy/wl_*.jpg` (the raw image of each look); it is moved to the end of the queue and looked for again |
| An item keeps reporting 「规划不出来：…」 (No plan found: …) | The reason is right after the colon | 「去夹时手会碰到杯子」 (The hand would hit a cup when going for the grasp) = too close to a cup and no free spot; 「下探 / 提起的直线走不通」 (The straight line of the descent / lift has no path) = too close to the base or too far |
| The re-check look keeps popping up a dialog | The model is not sure | Click once; afterwards look in `state/tidy/judge.jsonl` at whether the model or the geometric check was right |
| 「大模型看图没拿到结果」 (No result from the multimodal model judging from the image) | Network / quota / environment variables / the model name does not exist on this API | Check `ANTHROPIC_*`, `R1_VLM_MODEL`; when SAM3 is installed that look falls back to the segmentation pipeline, otherwise this run stops |
| 「工作流中断：电机 […]°C，太热，歇一会儿再来」 (Workflow aborted: motors […]°C, too hot, come back after a rest) | A motor was at 60°C or above at the start of the run or between two items; the run folded the arm and dropped torque | Wait for it to cool, then start again |
| A motor overheats and refuses to move (72°C) | Powered continuously for too long | Drop torque and wait for it to cool. The in-run rest (`settings.rest_temp_c`, then torque off for `settings.rest_seconds`) only happens if `rest_temp_c` is set below 60; with the shipped 62 it never triggers |
| Items are placed off-target | See item 3 of [Known limitations in workflow.md](workflow.md#known-limitations) | Adjust `lead` / `side` for that item (measure with the replay tools first; the method is in [development.md](development.md#how-to-verify-a-change)) |

When every item in a full run fails in the same way, check the hardware and the readings first (gripper, camera, controller log), and only then suspect perception and planning.

Where the logs are:

| File | Contents |
|---|---|
| `state/agent_run.log` | Output of the most recent task process started from the dashboard (exception stack traces are here). A foreground `scripts/py -m r1task.agent run` prints to the terminal instead |
| `logs/agent.jsonl` | The thinking chain |
| `state/arm.log` | The controller: every command, the joint angles every second, the exit code |
| `state/cam_*.log` · `state/dashboard.log` | Camera publishers, dashboard |
| `state/tidy/` | The raw image of each look `wl_*.jpg`, the result of each attempt `log.jsonl` (one line per attempt), the re-check looks `judge.jsonl` |
