# R1-7a bathroom counter tidy

English | [中文](README.zh.md)

An R1-7a arm with a Dex1-1 gripper and **one wrist camera** tidies a bathroom counter. Five items lie scattered, possibly stacked: the toothpaste and two toothbrushes go into their cups, the facial cleanser and the hand wash are stood upright back in their row. Agent workflow: [SKILL.md](SKILL.md).

<p align="center">
  <a href="../../assets/demo_bathroom_tidy.mp4"><img src="../../assets/preview_bathroom_tidy.webp" alt="Demo: a full run" width="100%"></a><br>
  <sub>A full run, sped up. Click for the video.</sub>
</p>

- **The model looks, code moves.** A multimodal model points at the items and cup mouths in the wrist image and judges every step; projection, inverse kinematics, collision checks and the gripper are deterministic code.
- **Plan first, verify with evidence.** Each action plans its whole path before moving; success is checked from pixels (one end inside the cup mouth) and two-view parallax (standing or lying).
- **Configuration for a new setup.** Order and parameters in `config/workflow.json`; tabletop, walls, cups and items in `config/scene.json`.

## How it works: base actions

**Explore → locate → measure → grasp → place → nudge / push → park.** Putting the black toothbrush into the pink cup, scene camera above, wrist camera below:

![Put into a cup, step by step](docs/img/seq_into_cup.jpg)

| Action | In short |
| --- | --- |
| Explore | Three look-down photos (left, centre, right); the model points at every item |
| Locate | Close looks at the target cup, fused with earlier looks |
| Measure | Fingertips touch the table; jaw opening after closing; in-cup and standing checks after placing |
| Grasp | Top grasp near the far end; open and back off if the jaw opening is wrong |
| Place | Into a cup, stood up hanging in the fingers, or upright with the elbow to the side |
| Nudge / push | Pull closer, carry to a free spot, or push with the closed gripper when no placement path exists |

Every action, with pictures and code: [docs/actions.md](docs/actions.md).

## Use

The patched SDK must sit **next to this directory** (`skills/r17a-bathroom-tidy/r1-7a_sdk/`); run everything below from `skills/r17a-bathroom-tidy/`.

```bash
# once: controller (official SDK + our patch) and Python environment
git clone https://github.com/unitreerobotics/r1-7a_sdk.git
cd r1-7a_sdk && git checkout 92f3251 && git apply ../patches/r1-7a_sdk.patch && ./build.sh x86 && cd ..
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
cp .env.example .env               # model access: ANTHROPIC_API_KEY (or ANTHROPIC_AUTH_TOKEN + ANTHROPIC_BASE_URL)

# once per counter: lay the items out where they belong, then build its memory map (docs/new-site.md)
scripts/py -m r1task.real.pipeline remember

# every time
scripts/py scripts/preflight.py    # read-only check: ok / WARN / FAIL per item
scripts/start_all.sh               # cameras + dashboard at http://127.0.0.1:8099/
```

Lay out the items, step away, press **「开始整理」 (Start tidying)**. On another counter, do [docs/new-site.md](docs/new-site.md) first. A run takes about 12 minutes: it powers the arm, homes the gripper (anything in it drops), scans, tidies item by item, records itself and folds the arm at the end.

![Dashboard walkthrough](docs/img/dashboard_walkthrough.gif)

The dashboard shows the cameras, memory map, arm pose and the thinking chain; it also replays recordings, exports video and edits the workflow. Guide: [docs/dashboard.md](docs/dashboard.md). Command line: `scripts/py -m r1task.agent run [items…]`. Setup details: [docs/development.md](docs/development.md).

## Improve it

When an item fails, change one thing at a time:

1. **Find out why.** The failure reason is in the dashboard's thinking chain; open the recording in 「回放 ▾」 (Replay) and look at the wrist photos of that step.
2. **Reproduce offline.** Replay the recorded images through the code (`scripts/offline/`), no robot needed.
3. **Change configuration first.** Parameters per item in `config/workflow.json` (also from the dashboard's 「流程」), geometry in `config/scene.json`; code only if that is not enough.
4. **Check.** `scripts/check.sh`, then one item on the robot: `scripts/trial.sh <subtask> 1`.
5. **Full run.** Then record what you learned in [docs/lessons.md](docs/lessons.md).

Details: [docs/development.md](docs/development.md).

## Results

![Before and after a run](docs/img/before_after.jpg)

| Date | Runs | Result |
| --- | --- | --- |
| 2026-11-26 | 8 full runs | 5 recorded as 5/5; 2 placed all five but were misjudged by an earlier check (since replaced); 1 at 4/5 |
| 2026-11-30 | 1 full run | 5/5, every item at the first attempt, 673 s |

Limits: a facial cleanser lying cap-outward is refused; the black toothbrush under the toothpaste is the least reliable grasp (7/9); placement precision is about 1–2 cm; objects the model is not asked about are not avoided. Full list: [docs/workflow.md](docs/workflow.md#known-limitations).

## Documents

| | |
| --- | --- |
| [docs/new-site.md](docs/new-site.md) | Another counter: measure, build the memory map, check, then run; switch between counters later |
| [docs/actions.md](docs/actions.md) | Base actions, step by step |
| [docs/dashboard.md](docs/dashboard.md) | Using the dashboard |
| [docs/runbook.md](docs/runbook.md) | Running on the robot, stopping, troubleshooting |
| [docs/workflow.md](docs/workflow.md) | What a run does, thresholds, retry rules, limits |
| [docs/skills.md](docs/skills.md) | Skill catalog with verification status (generated) |
| [docs/development.md](docs/development.md) | Setup, layout, adding a skill or a new scene |
| [docs/architecture.md](docs/architecture.md) · [docs/hardware.md](docs/hardware.md) · [docs/lessons.md](docs/lessons.md) | Design, hardware notes, what was tried |

Every document has a Chinese version (`*.zh.md`). The dashboard and the run log are in Chinese.

## Safety

This drives a real robot. Read the [Safety](../../README.md#safety) section of the repository README and [safety.md](safety.md), keep people out of the workspace and the hardware emergency stop within reach; the dashboard's stop takes effect only after the current item. Torque may be released only in the folded rest pose: stopping the controller anywhere else drops the arm.
