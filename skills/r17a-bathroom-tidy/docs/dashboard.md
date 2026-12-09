# Dashboard guide

English | [中文](dashboard.zh.md)

The dashboard is a web page: live camera views, the memory map and the arm pose; one button to start tidying; what the robot is thinking and doing at each step; recording, replay and video export. The page is in Chinese by default; add `?lang=en` to the address for English (the pictures here are the English version). Labels are quoted below in Chinese with a translation.

```bash
scripts/start_all.sh          # starts the camera publishers and the dashboard; open http://127.0.0.1:8099/?lang=en
```

![Dashboard overview](img/dashboard.jpg)

## Layout

| Area | Contents |
|---|---|
| ① 第三视角 (scene view) | Scene camera, for watching and recording only; not used for perception |
| ② 腕部相机 (wrist camera) | The camera on the gripper: this is what the robot sees |
| ③ 记忆地图 (memory map) | Top-down sketch: dashed circle = home position, filled = current position, fainter = less certain, dotted arrow = where it will be moved, percentage = confidence of the memory. Two arcs mark the comfortable grasp range and the farthest reach |
| ④ 机械臂姿态 (arm pose) | 3D model following the real arm, with the seven joint angles. 「斜视 / 俯视」 switch the view; drag to rotate, scroll to zoom |
| Right column 「整理助手」 (tidy assistant) | Start / stop, progress of the five items, current step (scan → locate → plan → execute → re-check), thinking chain |

The ☀ button on each camera adjusts brightness and contrast of the display only; the recording keeps the original frames.

## Start a run

<img src="img/agent_panel.jpg" alt="Tidy assistant panel" width="300" align="right">

1. Lay out the items (both cups standing; the facial cleanser with its crimped tail away from the base), step out of the workspace, keep the emergency stop within reach.
2. Press **「开始整理」 (Start tidying)**. The arm powers up and homes the gripper by opening it fully (about 20 s), rises to scan left, centre and right, then works through the items one by one.
3. The right column shows, live:
   - item progress: to do / in progress / done;
   - the current step and its confidence;
   - the thinking chain: the **简化 (Simple)** tab says which item, which step, how, and the predicted success rate; **详细 (Detailed)** lists every judgement and action.
4. To stop early, press **「做完这件就停」 (Stop after this item)**: it stops after the current item, folded and with torque off, never in mid-air. **In an emergency use the hardware emergency stop.**
5. A run takes about 12 minutes. At the end the arm folds and drops torque, and the panel shows 「整理结束：n / 5 件完成」 (finished: n of 5 done).

**When 「需要你确认」 (Needs your confirmation) pops up**, the model is unsure whether the step succeeded. Look at the table and press 「成了」 (Done) or 「没成」 (Not done); with no answer in 20 s the run follows the geometric check.

<br clear="right">

![Detailed thinking chain](img/dashboard_detail.jpg)

## Record, replay, export video

- Every run is **recorded automatically** (toggle 「自动录制」 in the top bar): camera frames, joints, map and thinking chain. 「● 录制」 starts a manual recording at any time.
- **「回放 ▾」 (Replay)** in the top bar lists all recordings with a result tag (success / partial / failed) and notes. Click one to replay it; ✎ renames it, sets the result, adds a note; 🗑 deletes it (click twice); 「批量清理」 (bulk clean-up) removes failed or very short ones.

![Replay list](img/dashboard_replay_list.jpg)

- During replay a bar appears at the top: ▶ play, drag the slider, choose the speed (16× by default). The whole page (four views, map, right column) shows the state at that moment. 「收起 ▴」 collapses the bar to a small pill; 「退出回放」 returns to live.
- **「导出视频」 (Export video)**: both views side by side with captions, one speed while the arm moves and another while it is still (for example 「剪辑 2× · 停顿 6×」); a download link appears when it is done.

![Run finished](img/dashboard_done.jpg)

## Tune parameters: 「流程」 and 「微调」

- **「流程」 (Workflow)** in the top bar opens the workflow: the order, the parameters and the running success rate of each item, and the full JSON below, which can be edited directly. 「保存」 (Save) validates the safe ranges and refuses invalid values; previous versions are kept. The change applies from the next run.

![Workflow editor](img/workflow_editor.jpg)

- **「微调」 (Tune)** in the right column: describe a change in one sentence (for example "skip the facial cleanser", "a bit faster"), press 「生成改动」 (Propose); the model proposes a change, and nothing is written until you press 「采用」 (Apply).

## Film mode: videos for others

**「🎬 拍摄」 (Film)** in the top bar opens `/film`: a dark layout with a large scene view, the wrist view (and the overhead view), a task panel and a task log. The page is live, so use it to set up cameras and lighting.

- Control bar at the top (fades after a few seconds without mouse movement): choose the 「画面」 (views), 「亮度」 (brightness), toggle 「高帧率录制」 (high frame rate recording), 「全景⇄俯视」 swaps the scene and overhead cameras.
- Start the run from the dashboard; afterwards select the recording here, set a target length and press 「导出成片」 (Export film). Pauses are cut and the motion is played back at a matching speed. Needs `node`, `google-chrome` and `ffmpeg`. For an English video, open `/film?lang=en` and render from the command line with `--lang en`: `node scripts/demo_video.mjs <recording> out.mp4 --style film --lang en`.

![Film mode](img/film_mode.jpg)

## Other

- **「架构」 (Architecture)**: one page with the layers and the flow of a run.

![Architecture page](img/architecture_page.jpg)

- **「示教」 (Teach)**: powers the arm into hand-guided mode: push it, let go and it holds. The bar has buttons for the gripper, grip force and key points; demonstrations appear in the replay list marked 「[示教]」. Finish with 「收回并断力」 (fold and drop torque).
- **Task drop-down** (task name, top left): lists the scenario packs in `src/r1task/packs/`.
- **「真机 / 仿真 / 数字孪生」 (real / sim / twin)**: this skill uses 「真机」 only; the other two need an external simulator that is not part of this skill.
- By default only this computer can open the dashboard. To reach it from other computers on the LAN, set `R1_HOST=0.0.0.0` before starting it. The page can start runs and edit the workflow without authentication: do this only on a trusted network.

## Common problems

| Symptom | What to do |
|---|---|
| The page does not open | `scripts/start_all.sh`; if the port is taken, set `R1_PORT` |
| No wrist camera image | Replug the camera and run `scripts/start_all.sh` again |
| 「已经在跑了」 (already running) or 「机械臂正被占用」 (the arm is in use) on start | The previous run has not finished; wait for it, or see the troubleshooting in [runbook.md](runbook.md) |
| The recording lacks the scene or overhead view | That camera is not connected; tidying is not affected, only the recording |
| A recording split into two | The dashboard was restarted while recording; the recorder lives in the dashboard process, so do not restart it during a run |

Full operation and troubleshooting: [runbook.md](runbook.md).
