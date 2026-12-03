# R1-7a bathroom counter tidy

English | [中文](README.zh.md)

The agent workflow is in [SKILL.md](SKILL.md).

An R1-7a arm with a Dex1-1 gripper and one wrist RGB camera tidies a bathroom counter. Five items lie scattered on the tabletop, possibly on top of each other: the toothpaste and two toothbrushes go into their cups, and the facial cleanser and the hand wash are stood upright back in their row.

- **Wrist camera and position memory only.** Perception and every decision use the wrist camera. The scene and overhead cameras, if present, only record video.
- **The model looks, code moves.** A multimodal model points at the two ends of each item and at the cup mouths in the wrist image, and judges whether each step succeeded. Pixel-to-tabletop projection, inverse kinematics, collision checks and the gripper are deterministic code.
- **The workflow is data, skills are code.** The order and the parameters of each item live in `config/workflow.json` (validated, editable from the dashboard). Which skill runs follows from the memory map (an item that belongs in a cup is put into it, the others are stood up) and the item's `hang` / `upright` parameters. Each skill plans its whole path before it moves and is listed in a catalog with its verification status.
- **Every run can be replayed.** A dashboard shows the cameras, the memory map and the thinking chain live, records each run, replays it and exports video.

This skill is the method worked out on one real robot, on one tabletop with one set of items, published as a reference for other agents and developers. What was tried, what failed and why is written down in [docs/lessons.md](docs/lessons.md).

## Hardware

| Part | Notes |
| --- | --- |
| Arm | R1-7a, connected to the PC by its USB serial adapter |
| Gripper | Dex1-1 (motor on the arm bus) |
| Wrist camera | USB RGB camera on the gripper (JR0002), used at 640×480 MJPEG |
| Scene / overhead cameras | Optional, two USB cameras at 1280×720, for recording only. `auto:scene` / `auto:top` only pick cameras whose V4L name contains "UGREEN"; for other cameras start `cam_pub` with an explicit `--source mjpeg:<device>` |
| Scene | White tabletop, arm base clamped at its front edge; two cups (pink with a handle, mint green), toothpaste, a black and a cream toothbrush, a facial cleanser tube, a hand-wash pump bottle. The home row is about 30 cm in front of the base; scattered items lie about 15–28 cm in front of it |
| PC | Linux; `ffmpeg` for the camera publishers; a browser for the dashboard (the 3D view loads three.js from a CDN) |

## Before you start

Run every command below from this directory.

**0. Prerequisites.**

- Linux packages: `ffmpeg` (camera publishers, video export), `cmake` and a C++ compiler (controller build); optional `node` and `google-chrome` (film export).
- Permissions: the user must be in the `dialout` group (serial port) and the `video` group (cameras); log in again after adding.
- Arm port: the default is `/dev/r1arm` if that udev link exists, else `/dev/ttyUSB0`. With several USB serial adapters set `R1_ARM_PORT` (`scripts/find_arm_port.sh <adapter serial>` prints it).

**1. Controller.** The arm is driven by `slow_move`, built from the official [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) plus the patch in `patches/`. It is the only process on the serial port: it reads commands from a FIFO, plays whole trajectories back as splines at 50 Hz, drives the gripper motor and writes joint state, temperature and voltage to a file. The patch was made against r1-7a_sdk commit `92f32514c6a9089c580ddf331eeb26075fcc5609` (2026-11-11).

```bash
git clone https://github.com/unitreerobotics/r1-7a_sdk.git && cd r1-7a_sdk
git checkout 92f3251             # the commit the patch was made against; later upstream versions may need the patch rebased
git apply ../patches/r1-7a_sdk.patch
./build.sh x86 && cd ..          # produces r1-7a_sdk/bin/slow_move
```

**2. Python.** One environment runs everything (Python 3.10+; verified on the robot with 3.12):

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
scripts/check.sh                 # offline checks, no hardware, no model calls, about 15 s
```

`scripts/py` runs Python with the skill's interpreter, import path and working directory, for example `scripts/py -m r1task.real.skill_catalog` (lists the skills).

**3. Model access.** Perception and verification call a multimodal model through the Anthropic Messages API. Copy `.env.example` to `.env` and set `ANTHROPIC_API_KEY` (or `ANTHROPIC_AUTH_TOKEN` with `ANTHROPIC_BASE_URL`). The default model is `claude-opus-5-5`; change it with `R1_VLM_MODEL` (perception) and `R1_JUDGE_MODEL` (the per-step verdict only; unset, it follows `R1_VLM_MODEL`), and replay a recorded scan before trusting another model on the robot. The chat model behind 「微调」 (tune) and `settings.agent.reason = llm` is separate: `R1_AGENT_MODEL`.

**4. Calibration and scene data.** The files shipped here are the author's and are starting points:

| File | Contents | Reuse |
| --- | --- | --- |
| `config/wrist_camera.json`, `config/wrist_fingers_open.png` | Wrist camera intrinsics and mounting correction; the image region the open fingers cover | Usable with the same camera and bracket; otherwise recalibrate ([docs/hardware.md](docs/hardware.md)) |
| `state/memory/stage1.json` | Memory map: the home position of every item and which cup holds what | Site-specific; rebuild or edit it for your layout ([docs/development.md](docs/development.md)) |
| `config/workflow.json` | Order and parameters per item, global settings. Which skill runs is not chosen here: it follows from the memory map (in a cup or not) and the item's `hang` / `upright` parameters | Tuned for these items; ranges are validated on save |
| `config/scene.json` | Tabletop height, walls, the block behind the items, scan poses, cup and item dimensions, the item descriptions given to the model | Site-specific; re-measure for your counter and props ([docs/development.md](docs/development.md)) |

**5. Pre-run check.** `scripts/py scripts/preflight.py` is read-only: it moves nothing and never opens the serial port. It prints ok / WARN / FAIL per line for the Python packages, the shipped data, workflow validity, the controller binary (built with the patch), the serial port (exists, permission), ffmpeg, wrist camera frames, the dashboard (reachable, running from this directory, with model credentials), model credentials, another active task, the arm state (temperature, gripper homed) and host memory. Exit code 1 on any FAIL. `--model` adds one real model call.

## Running

Read [docs/runbook.md](docs/runbook.md) before the first run: pre-run checks, stopping, troubleshooting.

```bash
scripts/start_all.sh                                   # camera publishers and the dashboard at http://127.0.0.1:8099/
scripts/py -m r1task.agent run                         # one full run (or press 「开始整理」 on the dashboard)
scripts/py -m r1task.agent run brush_black cleanser    # only these items
scripts/trial.sh toothpaste_in 3                       # practise one subtask three times
scripts/py -c "from r1task.agent import tools; tools.park()"   # fold the arm and drop torque
```

A run goes prepare → choose → act → review → finish: one scan, then for each item locate → plan the whole path → execute the skill → re-check, with retry, defer-to-the-end and give-up rules. The run starts the controller on demand, homes the gripper, records itself, and folds the arm and drops torque at the end. The first thing a run does after starting the controller is to open the gripper fully to home it, so anything in the fingers drops. See [docs/workflow.md](docs/workflow.md).

The dashboard UI, the thinking chain and the failure reasons returned by the skills are in Chinese.

## Using it through the skill

Give this directory to the agent as a skill; [SKILL.md](SKILL.md) is the entry point. The agent checks the setup, starts the services, runs and watches a tidy run, handles failures by the documented rules, and reports the result with evidence. It can also drive the robot tool by tool:

- **MCP server**: `scripts/py -m r1task.agent mcp` (stdio) or `--http 8765` exposes `observe`, `world`, `tidy_item`, `run_workflow`, `cups_home`, `park`, `get_workflow`, `update_workflow` and `ask_human`. All motion tools share one arm lock.
- **DeepSeek-Harness**: `scripts/dsh.sh web` attaches the same tools (configuration in `config/dsh/`). Without `DEEPSEEK_API_KEY` it needs `ANTHROPIC_AUTH_TOKEN` and `ANTHROPIC_BASE_URL`; an `ANTHROPIC_API_KEY` alone is not passed through.

## Layout

| Path | Contents |
| --- | --- |
| [SKILL.md](SKILL.md), [SKILL.zh.md](SKILL.zh.md) | Agent workflow: checks, running, what to do on each failure, rules, reporting |
| [docs/](docs/) | See the table below |
| `config/` | `workflow.json`, `scene.json` (site and prop geometry), wrist and scene camera calibration, DSH configuration |
| `state/memory/` | Shipped memory map and cup colour features; everything else under `state/` is runtime output |
| `assets/r1_7a_dex1/` | URDF and meshes: R1-7a with the SDK joint convention, Dex1-1 and the wrist camera |
| `patches/r1-7a_sdk.patch` | The controller `slow_move` on top of the official SDK |
| `scripts/` | `start_all.sh`, `start_arm.sh`, `stop_arm.sh`, `trial.sh`, `teach.sh`, `check.sh`, `preflight.py` (read-only pre-run check), `py`, `dsh.sh`, video export, `offline/` replay tools |
| `tests/` | Offline regression tests (no hardware, no model calls) |
| `src/r1task/core/`, `src/r1task/packs/` | Generic subtask and trial framework; the bathroom-counter scenario pack |
| `src/r1task/agent/` | The run as a LangGraph graph, the robot tools with the arm lock, auto-recording, workflow tuning, MCP server |
| `src/r1task/real/` | Robot code: `link.py` (arm interface), `motion.py` (IK, lines, collision outline), `skills.py` and `skill_catalog.py`, `belief.py` and `vlm.py` (perception), `judge.py` (verification), `tidy_run.py` (one item end to end), `workflow.py`, `world.py` |
| `src/r1task/common/` | URDF kinematics; optional SAM3 segmenter |
| `src/dashboard/` | Dashboard server (standard library) and web pages, camera publishers, recorder |

| Document | Contents |
| --- | --- |
| [docs/architecture.md](docs/architecture.md) | Layers, data flow, processes and files, design trade-offs |
| [docs/workflow.md](docs/workflow.md) | One run from start to finish: per-item decision ladders, thresholds, retry rules, known limitations |
| [docs/skills.md](docs/skills.md) | Skill catalog, generated from the code: preconditions, parameters, failure reasons, verification status |
| [docs/runbook.md](docs/runbook.md) | Starting, pre-run checks, running, recording and export, stopping, troubleshooting |
| [docs/development.md](docs/development.md) | Environment, checks, how to verify a change, adding a skill or a scenario, the SDK patch |
| [docs/hardware.md](docs/hardware.md) | Control link, gripper, camera calibration, frames, reachability, temperature, fault recovery |
| [docs/lessons.md](docs/lessons.md) | What was tried on the robot, what failed and why |

Each document has a Chinese version (`*.zh.md`).

## Results and limits

Measured on the author's robot with `claude-opus-5-5`; five items per run, placed at random and allowed to overlap.

| Date | Runs | Result |
| --- | --- | --- |
| 2026-11-26 | 8 full runs | 5 recorded as 5/5; 2 more had all five items placed correctly but were misjudged by the single-view check used at the time (since replaced by pixel and two-view evidence); 1 was 4/5 |
| 2026-11-30 | 1 full run after a power cycle | 5/5, every item at the first attempt, 673 s |

A run takes about 12 minutes; a large part of it is waiting 12–15 s per image for the model. The verification status of each skill is in [docs/skills.md](docs/skills.md).

The main limits (full list in [docs/workflow.md](docs/workflow.md#known-limitations)):

- A facial cleanser lying with its cap at the far end is refused on every attempt (ask the user to turn it tail-out before the run): the turn-around skill exists but is unverified on the robot.
- Grasping the black toothbrush when the toothpaste lies on top of it is the least reliable step (7/9).
- Placement precision is about 1–2 cm; there is no in-hand pose estimation, only fixed offsets per item.
- Objects the model is not asked about (plants, other bottles) are not in the collision list.
- Validated on one tabletop with one set of items. Site and prop geometry is a config file; the handling of each kind of item is code.

## Safety

- These scripts drive a real robot. Read the repository's [Safety section](../../README.md#safety) first, clear the workspace, have someone on site, and keep the hardware emergency stop within reach. The dashboard's stop button only stops after the current item; it is not an emergency stop.
- The dashboard listens on `127.0.0.1` by default; with `--host` / `R1_HOST=0.0.0.0` it is reachable from the LAN, and its POST endpoints start runs and edit the workflow without authentication, so do that only on a trusted network.
- Dropping torque lets the arm fall unless it is in the folded rest pose. `tools.park()` folds first. Stopping the controller in any way ends with torque off shortly after: `scripts/stop_arm.sh` without `--release` exits without sending mode 0, but once the controller is gone the motor command watchdog times out and the motors fall back to mode 0. Only stop it, with or without `--release`, when the arm is folded or supported.
- Motors heat up while holding a pose. While `real.live` is running (started by `scripts/start_all.sh`), it folds the arm and drops torque after 3 minutes powered and still, unless a run or trial process exists or some process holds the arm lock. Every item starts with a temperature check: at 60°C or above a run does not start, and a run that reaches 60°C between items stops, folds the arm and drops torque. At 72°C the arm refuses to move.
- Every skill plans its full path and checks the hand, the arm and the held item against the tabletop, the walls, the cups and standing items before moving, but nothing detects people or unknown objects.
- Keep the PC free of heavy jobs during a run: a stalled control loop trips the motor watchdog and the arm loses torque.
