# Development conventions

English | [中文](development.zh.md)

How to set up the environment, what to check before committing, how to verify a change, and how to add skills and scenarios. For background see [architecture.md](architecture.md).

Run all commands in this document from the skill directory (`skills/r17a-bathroom-tidy/`).

## Environment

### Prerequisites

- Linux packages: `ffmpeg` (camera publishers, video export), `cmake` and a C++ compiler (controller build); optional `node` and `google-chrome` (film export).
- Permissions: be in the `dialout` group (serial port) and the `video` group (cameras); log in again after adding.
- Arm port: `/dev/r1arm` if that udev link exists, else `/dev/ttyUSB0`. With several USB serial adapters set `R1_ARM_PORT` (`scripts/find_arm_port.sh <adapter serial>` prints it).
- Recording cameras: `auto:scene` / `auto:top` only pick cameras whose V4L name contains "UGREEN"; start `cam_pub` with `--source mjpeg:<device>` for others.

### Python

One interpreter runs everything: the task process, the dashboard, the camera publishers and the check scripts. Verified on Python 3.12; the syntax is compatible with 3.10.

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

Every script under `scripts/` first reads `scripts/env.sh`: the interpreter is taken from `R1_PY`; if that is not set, `.venv/bin/python` is used; failing that, `python3`.
`PYTHONPATH` points to `src/`; the working directory is changed to the skill directory (the code contains relative paths written against the working directory, such as `state/...`).
So use `scripts/py` to run any module:

```bash
scripts/py -m r1task.real.skill_catalog  # lists the skills; equivalent to cd into the skill directory, PYTHONPATH=src, run with R1_PY
```

The optional segmentation model (SAM3): it is needed in only three cases: `settings.segment = sam3`, re-scanning to build the memory map (`pipeline remember`),
and as the fallback for that one look when the multimodal model API fails. It needs the `torch` and `sam3` packages installed separately, with the weights (`sam3.pt`, `bpe_simple_vocab_16e6.txt.gz`) placed in `R1_SAM3_DIR`
(default `~/.cache/r1task/sam3`). The default flow (`segment = vlm`) does not need it; when it is not installed, an error from the multimodal model API stops the run right there.

### Controller (C++)

The arm is driven by `slow_move`, which is the official [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) with a patch applied:

```bash
git clone https://github.com/unitreerobotics/r1-7a_sdk.git && cd r1-7a_sdk
git checkout 92f3251                          # the commit the patch was made against; later upstream versions may need the patch rebased
git apply ../patches/r1-7a_sdk.patch          # adds slow_move, the gripper channel (with zero offset), temperature / voltage reporting, trajectory playback
./build.sh x86                                # output: bin/slow_move
```

The patch was made against r1-7a_sdk commit `92f32514c6a9089c580ddf331eeb26075fcc5609` (2026-11-11).
`r1-7a_sdk/` is not part of this repository (if you put it elsewhere, set `R1_SDK_DIR`); after changing code inside it, regenerate the patch, see "SDK patch" below.

### Model API

Judging from the image (perception, the re-check look) goes through the Anthropic Messages API: `ANTHROPIC_API_KEY`, or `ANTHROPIC_AUTH_TOKEN` + `ANTHROPIC_BASE_URL`.
They can go in `.env` in the skill directory (template `.env.example`; not committed). The model name defaults to `claude-opus-5-5`; change it with `R1_VLM_MODEL` (perception). The per-step verdict (`judge.verify`) uses `R1_JUDGE_MODEL`, then `settings.judge_model` in `config/workflow.json` (not set in the shipped file), then `R1_VLM_MODEL`.
The chat model behind 「微调」 (tune) and `settings.agent.reason = llm` is separate: `R1_AGENT_MODEL`, default `claude-opus-5-5` (deepseek backend: `deepseek-chat`, endpoint `DEEPSEEK_BASE_URL`; `src/r1task/agent/llm.py`).
After changing the model, check it offline first (`scripts/offline/replay_vlm.py`), then go to the real robot.

### Shipped calibration and scene data

The author's values, a starting point for another setup:

| File | Contents | For your setup |
|---|---|---|
| `config/scene.json` | Tabletop height, walls, blocks, scan poses, cup and item dimensions, item descriptions for the model | Re-measure (see [new-site.md](new-site.md)) |
| `config/workflow.json` | Order and parameters per item, global settings | Tuned for these items; validated on save |
| `config/wrist_camera.json`, `config/wrist_fingers_open.png` | Wrist camera intrinsics and mounting; the image region of the open fingers | Same camera and bracket: usable; otherwise recalibrate ([hardware.md](hardware.md)) |

### Memory map (built per site)

Two files in `state/memory/` are generated on your machine and are not in the repository:

| File | What it is | How it is made |
|---|---|---|
| `stage1.json` | The **memory map**: where every item belongs and which item goes in which cup, i.e. what the counter looks like when tidy. Every run reads it to decide where to put things back (the dashed circles on the dashboard map) | Once per layout, see below. Runs read it and never change it |
| `cup_features.json` | Colour ranges of the two cups, used by live tracking | Learned automatically while running; until then fixed colour ranges are used. Delete it after changing the lighting or the cups |

Where the items are **now** is not stored here: every run scans the counter again before it starts and looks again after each item.

Build the memory map whenever the layout changes (new site, items moved, other cups), before the first run:

- **Scan** (recommended): lay every item out at its home position, step away, run `scripts/py -m r1task.real.pipeline remember`. The arm looks from 17 poses (about 3 minutes) and writes `state/memory/stage1.json`; the previous one is kept as `stage1_before_<time>.json`. Needs SAM3 (see "Python" above).
- **By hand** (no SAM3): `mkdir -p state/memory` first, then copy [docs/examples/stage1.example.json](examples/stage1.example.json) (the map of the author's counter) to `state/memory/stage1.json` and change, per item, `base_xy` (centre of the bottom face, base_link, metres), `z_top` (height of the top) and `inside` (the cup it goes in, or `null`). The other fields are scan details and can stay.

Without a memory map `preflight.py` reports FAIL and a run stops before the arm moves, saying how to build it.

### Several counters (`sites/`)

One profile per counter under `sites/<name>/` (scene geometry, workflow, camera calibration), switched with environment variables — no code or file copying:

```bash
scripts/py scripts/site.py new lab2      # copy the current config into sites/lab2/
eval "$(scripts/py scripts/site.py use lab2)"   # R1_SCENE / R1_WORKFLOW / R1_MEMORY for this shell (or put them in .env)
scripts/py scripts/site.py list          # current profile, and which have a memory map
scripts/py scripts/site.py save lab2     # store the current workflow back into the profile
```

The memory map of a profile lives in `state/memory/sites/<name>.json`; each is built once with `pipeline remember`. Step by step for a new counter: [new-site.md](new-site.md).

### Layout

| Path | Contents |
|---|---|
| `src/r1task/core/`, `src/r1task/packs/` | Generic subtask and trial framework; the bathroom-counter scenario pack |
| `src/r1task/agent/` | The run as a LangGraph graph, robot tools with the arm lock, auto-recording, workflow tuning, MCP server |
| `src/r1task/real/` | Robot code: `link.py` (arm), `motion.py` (IK, collision outline), `skills.py` + `skill_catalog.py`, `belief.py` + `vlm.py` (perception), `judge.py` (verification), `tidy_run.py` (one item end to end), `scene.py`, `workflow.py` |
| `src/r1task/common/` | URDF kinematics; optional SAM3 segmenter |
| `src/dashboard/` | Dashboard server (standard library) and pages, camera publishers, recorder |
| `scripts/` | `start_all.sh`, `start_arm.sh`, `stop_arm.sh`, `preflight.py`, `check.sh`, `trial.sh`, `teach.sh`, `py`, `dsh.sh`, video export, `offline/` replay tools |
| `assets/r1_7a_dex1/`, `patches/` | URDF and meshes; the controller patch for r1-7a_sdk |
| `tests/` | Offline regression tests |

## Before committing

```bash
scripts/check.sh       # about 15 s, touches no hardware, calls no model
```

It does five things. Do not commit if any one of them fails:

1. All Python files compile.
2. The **skill catalog** matches the code and `docs/skills.md` / `docs/skills.zh.md` (every public function in `skills.py` is registered; the Chinese and English entries agree; both documents are freshly generated).
3. `config/workflow.json` is valid (every parameter is within its safe range).
4. The offline tests in `tests/`: trajectory time parameterisation, collision checking, **planning regression** (positions where things went wrong on the real robot), standing / lying and in-cup checks, the retry rules after a failure, scenario packs.
5. Shell script syntax is correct.

After changing `skill_catalog.py` or `skill_catalog_en.py`: `scripts/py -m r1task.real.skill_catalog --write` regenerates the two skill documents.

## How to verify a change

Time on the real robot is expensive, and when several things are changed at once you cannot tell which one deserves the credit and which the blame (that is how three runs in a row got worse with each change on the evening of 2026-11-25). The order:

| Step | What to do | Tool |
|---|---|---|
| 1 | **Reproduce offline**: use the recording of the run that went wrong and feed the images / positions from that moment to the changed code | See the table below |
| 2 | **Add a regression**: write this position into `tests/test_offline.py` (for planning issues), or record the replay command and the conclusion in [lessons.md](lessons.md) | — |
| 3 | `scripts/check.sh` | — |
| 4 | **Real robot, look without acting**: if the change is to perception → `tools.observe()` scans once round; look at the result | [runbook.md](runbook.md) |
| 5 | **Real robot, single subtask**: `scripts/trial.sh <subtask> 1`, verify only one change at a time | — |
| 6 | **A full run**; update the result (done / not done / why) in the `evidence` of the skill catalog, and write the lessons into [lessons.md](lessons.md) | — |

Replay tools (`scripts/offline/`; none of them moves the arm; run them with `scripts/py`):

| Script | What question it answers |
|---|---|
| `replay_vlm.py <t0> <t1> [recording index]` | For the three images of this scan, what the current perception code would see (the end points in each look, the cup fit, the standing / lying check) |
| `replay_stand_check.py <recording> <t0> <t1>` | Whether the facial cleanser in this stretch of recording counts as standing or lying by the parallax between two views |
| `landing.py [recording…]` | How far in front of and to the side of the grasp point the facial cleanser / hand wash actually landed (for tuning `lead` / `side`) |
| `dry_plan.py` | Based on the most recent scan, whether a whole path can be planned for each item now, and where it gets stuck |
| `seq.py [keyword]` | Stitches the scene camera frames of one step in the most recent recording into a single image |

Note when measuring: **measure the same quantity the same way before and after**. On 2026-11-26, the first estimate that "the hand wash lands 4 cm too far" used the wrong measuring method and the wrong target point;
the compensation overshot, and in the next run it landed 4 cm too near instead.

## Adding a new skill

The complete steps are in [skills.md § Writing a new skill](skills.md#writing-a-new-skill). The key points:

- `plan_xxx(P, …) -> dict | None` only computes and does not move; `xxx(arm, P, plan, …) -> {"ok", "why"}` only executes.
- In the plan, check the hand and whatever it holds against the obstacles (`hand_hits`, `sweep_ok`); when no plan is found, make it clear to a person where it got stuck (record it in `skills.WHY`).
- In execution, check the jaw opening after every close / lift (`arm.gap < EMPTY_GAP` = dropped); if it dropped, stop; do not carry out the remaining motions with an empty hand.
- `why` must fall into a class in `skill_catalog.FAIL_CLASS`; register it in `CATALOG` (Chinese) and `skill_catalog_en.EN` (English), with `status` starting at `untested`; change it once it has worked on the real robot.
- New parameters must go into the whitelist in `tidy_run.configure` and into `workflow.RANGES` (give a safe range).

The `why` a skill returns and the sentences in the thinking chain are all in Chinese, and **code matches on these characters** (`skill_catalog.FAIL_CLASS`, `NO_RETRY` / `LATER` in `agent.graph`).
Before changing the wording, search for who uses it.

## Adding a new scenario

The generic layer (`core`) and the orchestration layer (`agent`) do not need to change. What to do:

1. `src/r1task/packs/<name>.py`: export `PACK = Pack(name=…, title=…, observe=…)`, and for each subtask write `setup` (how a person lays it out), `check` (start conditions),
   `run`, `guard` (whether anything else was broken after it is done). The task drop-down in the dashboard top bar lists it automatically (`/api/packs`).
2. Items: `config/scene.json` (dimensions, the description given to the multimodal model), `src/r1task/real/items.py` (grasp defaults, segmentation prompts), `items` in `config/workflow.json` (parameters). The per-item `skill` key is validated but not used for dispatch: which skill runs follows from `inside` in the memory map (in a cup → `into_cup`, else stand) plus the item's `hang` / `upright` parameters (`tidy_run.do_item`).
3. The memory map `state/memory/stage1.json`: build it for the new layout by scanning or by hand, see "Memory map" above; the end-to-end checklist for a new counter is [new-site.md](new-site.md).
4. Site and prop geometry in `config/scene.json` (base_link coordinates, metres / radians; validate with `scripts/py -m r1task.real.scene`). For another counter, other cups or other items of the same kind, edit only this file:

   | Key | What it is |
   |---|---|
   | `table_z` | Height of the tabletop in base_link (measured by a light fingertip touch) |
   | `walls`, `blocks` | One side wall (`y_min`) and the back wall (`x_min`); blocks behind the items (half-plane `normal · p ≥ offset`, applied below `height`) |
   | `scan` | Scan poses: `sweep` (centre, left, right) and `near` (looking down in front of the base), set for the depth of this tabletop |
   | `cups.<cup>` | Description given to the model, mouth radius `r_top`, base radius `r_base`, mouth height `rim_z`, the radius used for avoidance, outer dimensions |
   | `items.<item>` | Description given to the model, outer dimensions `h` / `w` / `t` |
   | `align_to` | Which cup each standing item is aligned to |

   Still in code: the **names** of the five items and two cups, and the handling written per name (toothbrushes and toothpaste into cups, the standing / lying and orientation logic for the facial cleanser and the hand wash, the rule in `belief.decide_pose` that a standing item can only be within 7 cm of its home position).
   A different kind of item needs changes in `tidy_run.do_item` and the matching branches in `belief.py`.

5. Camera: `config/wrist_camera.json` holds the intrinsics and mounting pose of the author's unit; after changing the camera or the bracket, calibrate again (`r1task.real.calibrate`, see [hardware.md](hardware.md)).

## SDK patch

The source of `slow_move` is in `r1-7a_sdk/src/slow_move.cpp`. After changing it:

```bash
cd r1-7a_sdk && (cd build && make slow_move)
git diff origin/main -- . ':!bin' ':!build' > ../patches/r1-7a_sdk.patch     # all changes relative to upstream (including uncommitted ones)
```

And verify that the patch applies to a clean upstream:

```bash
rm -rf /tmp/sdk_up && mkdir /tmp/sdk_up && git -C r1-7a_sdk archive origin/main | tar -x -C /tmp/sdk_up
(cd /tmp/sdk_up && git apply --check "$OLDPWD/patches/r1-7a_sdk.patch") && echo ok
```

## Pitfalls we hit

- **Do not rename files in a high-frequency path**: on some machines a rename can occasionally suspend the calling process for tens of seconds;
  as soon as the control loop stops, the motor watchdog times out. State files and camera frames are all overwritten in place (leading and trailing sequence numbers / a frame-trailer checksum guard against torn reads).
- **Only one process may use the serial port**: only `slow_move` touches the serial port; other processes read `state/arm.json` and write `state/arm.cmd`.
- **Start background processes with `nohup setsid`**; do not put words that appear in your own command line into a `pkill -f` pattern.
- **Recording lives in the dashboard process**: changes to `src/dashboard/` take effect only after the dashboard is restarted, but do not restart it while someone is recording.
- **Tasks started from the dashboard inherit the environment variables of the dashboard process** (the address and key of the model API): after changing environment variables, restart the dashboard.

For more hardware details (gripper readings and homing, calibration, the reachability table, recovery from a motor timeout) see [hardware.md](hardware.md).
