# Architecture: R1-7a bathroom counter tidying

English | [中文](architecture.zh.md)

In one sentence: **the workflow is data, skills are code, perception is left to the multimodal model, verdicts keep their evidence, and every run can be replayed**.
A person watches, edits and confirms on the dashboard; the agent executes the workflow and writes the results back.

This document covers the layers, the data flow, the processes and the files. The concrete steps and thresholds of one tidying run are in [workflow.md](workflow.md); each skill is in [skills.md](skills.md).

## 1. Layers

```mermaid
flowchart TB
  subgraph Human["Person · dashboard :8099"]
    H1["Watch: scene / wrist / overhead · memory map · URDF · thinking chain (简化 / 详细, Simple / Detailed)"]
    H2["Edit: the workflow (「流程」, Workflow) · one-sentence tuning (「微调」, Tune)"]
    H3["Confirm: when the re-check look is unsure, click 「成了 / 没成」 (Done / Not done)"]
    H4["Record: automatic recording · replay · film mode export"]
  end

  subgraph Core["Generic framework src/r1task/core"]
    C1["Subtask: setup · check · run · guard"]
    C2["trial: single-subtask trial · score · failure classes · pass threshold"]
  end
  subgraph Pack["Scenario pack src/r1task/packs"]
    K1["bathroom: subtasks · start conditions · knock-on checks · composition"]
  end

  subgraph Agent["Orchestration src/r1task/agent"]
    A1["graph: prepare → choose → act → review → finish (LangGraph)"]
    A2["tools: the only way out to the robot's capabilities + the arm lock"]
    A3["record · tune · mcp_server"]
  end

  subgraph Item["Flow for one item src/r1task/real/tidy_run.do_item"]
    I1["Locate (position memory; one more look if needed)"] --> I2["Plan the whole path (through the collision checks)"]
    I2 -->|"「规划不出来」 (no plan found)"| I5["Change approach: grasp point further back → carry to a free spot → nudge aside"]
    I5 --> I2
    I2 --> I3["Execute the skill"] --> I4["Re-check look: evidence + image + ask a person"]
  end

  subgraph Skill["Skills src/r1task/real/skills"]
    S1["into_cup · stand_at · upright · relocate · push …"]
    S2["skill_catalog: catalog · status · failure classes"]
  end
  subgraph Percept["Perception src/r1task/real"]
    P1["belief: three-look scan · multi-view fusion · position memory · cup close look"]
    P2["vlm: the model points directly (pixels of both ends / cup mouth)"]
    P3["judge: judges from the image whether it succeeded"]
  end
  subgraph Body["Robot body"]
    B1["motion.Planner: inverse kinematics · straight lines · outline points"]
    B2["link.RealArm: FIFO commands · state · whole-trajectory upload · gripper · temperature"]
    B3["slow_move (C++): the only one that touches the serial port · 50 Hz · spline playback"]
  end

  subgraph Data["Data"]
    D1[("config/workflow.json")]
    D2[("state/memory: stage1.json home positions · belief.json current state")]
    D3[("state/tidy/log.jsonl · judge.jsonl")]
    D4[("state/rec/ recordings")]
    D5["docs/lessons.md"]
  end

  H2 --> D1 --> A1
  Core --> Pack --> A2
  A1 --> A2 --> Item
  Item --> Skill --> Body
  Item --> Percept --> Body
  Percept <--> D2
  Item --> D3
  A3 --> D4
  A1 -->|"say / World"| H1
  H3 --> I4
  D3 & D4 -.->|"post-run review"| D5 -.->|"change parameters / change skills"| D1
```

| Layer | Directory | Responsibility | What it does not do |
|---|---|---|---|
| Generic framework | `src/r1task/core` | Data structures for subtasks, single-subtask trials, scores, the pass threshold (8 successes in the last 10) | Knows no concrete item |
| Scenario pack | `src/r1task/packs` | How one job is split into subtasks, how start conditions are checked, how knock-on effects are checked after a step | Does not touch the arm directly (goes through `agent.tools`) |
| Orchestration | `src/r1task/agent` | The state graph of a full run, choosing the next item, retry / defer to the end / give up after a failure, recording | Contains no motion detail |
| Item flow | `src/r1task/real/tidy_run.py` | The whole process for one item from locating to the re-check look; decides which skill to use and which approach to switch to after a failure | Does not write concrete trajectories |
| Skills | `src/r1task/real/skills.py` | Plan one complete path and execute it; each skill does one thing only | Does not look at images, does not judge success |
| Perception | `belief.py` `vlm.py` `judge.py` | Where things are, what pose they are in, whether a step succeeded | Does not move the arm (it only requests "go to this pose and take one image") |
| Robot body | `motion.py` `link.py` `slow_move` | Kinematics, trajectories, motors | Does not know the task |

## 2. Three design principles

**① The model looks, code moves.** The multimodal model only answers "at which pixels are the two ends of this item in the image, where is the cup-mouth centre, did this step succeed".
Pixel to tabletop coordinates, inverse kinematics, collisions and grip force are all deterministic code. Every model answer carries a structural constraint (JSON schema); on a timeout the code falls back to rules.

**② Plan the whole thing before moving; verdicts need evidence.**
- A skill is split into `plan_xxx` (computes only) and `xxx` (executes only): if any segment has no solution, nothing moves, and the skill says clearly at which step it got stuck (`skills.WHY`).
- For reaching for the grasp, lifting, turning vertical and switching arm configuration, the hand and the item in the hand are both checked against the cups / standing items / walls / tabletop (`hand_hits`, `sweep_ok`).
- The re-check look does not rely only on "it looks like it": for a cup placement it checks "whether one end is inside the cup-mouth ring" (pixels); for standing it checks "the parallax between two views" (geometry). When the evidence and the image judgement contradict each other, the evidence decides.

**③ Do not force it, and do not give up.** When an item cannot be done, first change approach (grasp point further back → carry to a free spot and lay it down again → nudge aside); if that still fails, defer it to the end and try again once the tabletop has been cleared;
when the program itself fails (an exception), the full run stops instead of carrying a bug forward.

## 3. State graph of one run

```mermaid
stateDiagram-v2
  [*] --> prepare
  prepare --> choose: read the workflow · scan at the start
  choose --> act: items still to do
  choose --> finish: all gone through once / a person clicked stop
  act --> review
  review --> act: retry (same item, look again)
  review --> choose: done / defer to the end / give up
  finish --> [*]: retract · drop torque · write the summary
```

The rules of `review` are in [workflow.md § After a failure](workflow.md). The graph itself is in `src/r1task/agent/graph.py`; `scripts/py -m r1task.agent graph` prints it.

## 4. Processes and the files between them

All processes exchange data **only through files** (overwritten in place, no rename — on some machines a rename can occasionally suspend the process for tens of seconds, see [hardware.md](hardware.md)).

```mermaid
flowchart LR
  SM["slow_move<br/>(C++, serial port)"] -- "state/arm.json (every 100 ms)" --> PY
  PY["task process<br/>r1task.agent run"] -- "state/arm.cmd (FIFO)" --> SM
  CAM["cam_pub × 3<br/>wrist / scene / top"] -- "frames/*.jpg" --> PY
  CAM -- "frames/*.jpg" --> DASH
  PY -- "logs/agent.jsonl · state/world.json · state/agent_graph.json · state/ask.json" --> DASH["dashboard.server :8099"]
  DASH -- "state/ask.json (the person's answer) · state/agent.stop" --> PY
  DASH -- "state/rec/#lt;id#gt;/" --> REC[("recordings")]
  LIVE["real.live<br/>(live tracking)"] -- "state/live.json" --> DASH
```

| Process | How it is started | Notes |
|---|---|---|
| `slow_move` | `scripts/start_arm.sh` (a task starts it on demand) | The **only** process that touches the serial port. 50 Hz position loop; it starts with kp 25 / kd 1.5, and `RealArm` sets kp 60 / kd 4.5 when a Python client connects (`link.py`); commands: `j` all joints start and stop together, `tb/tp/tg` spline playback of a whole trajectory, `g` gripper |
| `cam_pub` | `scripts/start_all.sh` | One per camera; frames are written in place to `frames/<name>.jpg` (with an end-of-frame check) |
| `dashboard.server` | `scripts/start_all.sh` | Standard-library HTTP; only reads files + starts task subprocesses. Recording also lives here (restarting it interrupts a recording) |
| Task process | 「开始整理」 (Start tidying) on the dashboard / `scripts/py -m r1task.agent run` | One process per run; it takes `state/arm.lock`, so only one process is acting at any moment |
| `real.live` | `scripts/start_all.sh` | Tracks the cups by colour while the gripper is open and updates the memory map; after 3 minutes powered and still it retracts and drops torque, unless a run or trial process exists or some process holds the arm lock |
| `seg_server` | `scripts/start_all.sh` (started only when `sam3` is installed) | SAM3 kept resident. Used when `settings.segment = sam3`; by default (`vlm`) it is only the fallback when the multimodal model API fails |

## 5. Data

| File | Content | Shipped with the repository |
|---|---|---|
| `config/workflow.json` | The order, the parameters of each item, global settings; validated on save, old versions are kept in `state/workflow_history/`. The per-item `skill` key is validated but not used for dispatch: which skill runs follows from `inside` in the memory map (in a cup → `into_cup`, else stand) plus the item's `hang` / `upright` parameters | ✓ |
| `config/wrist_camera.json` | Wrist camera intrinsics and mounting pose (self-calibrated from scans) | ✓ |
| `state/memory/stage1.json` | Memory map: the home position of every item, and which item is inserted in which | Built per site ([development.md](development.md#memory-map-built-per-site)); example in `docs/examples/` |
| `state/memory/cup_features.json` | Colour features of the two cups (learned while running) | Runtime |
| `state/memory/belief.json` · `cup_track.json` | Current state of the position memory; the track of this run's cup close looks | Runtime |
| `state/tidy/log.jsonl` | The result of every attempt on every item (skill, score, reason, who judged) | Runtime |
| `state/tidy/judge.jsonl` | Each image judgement side by side with the geometric verdict | Runtime |
| `state/trials/<pack>/<subtask>.jsonl` | Single-subtask trial scores | Runtime |
| `state/rec/<id>/` | The recording of one run: three camera streams + joints + world model | Runtime |
| `logs/agent.jsonl` | Thinking chain (right column of the dashboard) | Runtime |

## 6. Trade-offs and limits

- **Why not an end-to-end policy**: five items, one wrist camera, no demonstration dataset; deterministic planning + a model looking at images can be made to work within a few days, and every failure can be traced to one concrete step.
- **Why perception switched from a segmentation model to the model pointing directly** (2026-11-26): segmentation + colour rules kept misidentifying items when they were stacked, under strong light, or when unrelated objects were on the tabletop; on the same set of images, direct pointing identified every item correctly,
  and the median difference of the end points from the segmentation pipeline was 0.6 cm (the experiment is in [lessons.md](lessons.md)). The cost is 12~15 s per image.
- **Standing / lying is not decided from the image**: seen from above, a bottle lying with its head at the far end looks the same as a standing one, and a different model does not change that. Multi-view parallax + the rule "a standing item is only ever at its home position" are used instead.
- **Where scene knowledge lives**: site and prop geometry (tabletop, walls, blocks, scan poses, cup and item dimensions, the descriptions given to the model) is in `config/scene.json`;
  the names of the five items and two cups and the handling of each kind of item are still code, see [development.md](development.md).
- **Not done**: force control (there is only torque estimated from current, used to probe the tabletop), in-hand pose estimation after the grasp, obstacle avoidance for unknown objects (handled by not placing anything on that side).
