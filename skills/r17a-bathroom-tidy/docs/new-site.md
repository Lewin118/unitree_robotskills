# Bringing it up on a new counter

English | [中文](new-site.zh.md)

What it takes to run this skill on **your own counter, cups and items**, and how to switch back to a previous setup later.
The reference layout works out of the box for the author's counter; another counter needs about an hour, mostly measuring.

All commands are run from the skill directory (`skills/r17a-bathroom-tidy/`), using `scripts/py` (see [development.md](development.md#python)).
Read [safety.md](../safety.md) first: this drives a real arm; keep people out of the workspace and the emergency stop within reach.

## 1. Install (once per machine)

**The patched SDK must sit next to the skill directory.** `preflight.py` and `scripts/env.sh` look for `r1-7a_sdk/bin/slow_move` there (or wherever `R1_SDK_DIR` points):

```
skills/r17a-bathroom-tidy/
    r1-7a_sdk/          ← the patched SDK checkout, built
    config/  scripts/  src/  state/  ...
```

```bash
# in skills/r17a-bathroom-tidy/
git clone https://github.com/unitreerobotics/r1-7a_sdk.git
cd r1-7a_sdk && git checkout 92f3251 && git apply ../patches/r1-7a_sdk.patch && ./build.sh x86 && cd ..

python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # Python 3.10+
cp .env.example .env                # fill in ANTHROPIC_API_KEY (or ANTHROPIC_AUTH_TOKEN + ANTHROPIC_BASE_URL)

scripts/py scripts/preflight.py     # ok / WARN / FAIL per line; --model adds one real model call
```

Done when `preflight.py` shows `ok controller`, `ok model credentials`, `ok arm serial port` and no FAIL other than **memory map** (built in step 4).

## 2. Measure the counter (`config/scene.json`)

Everything is in `base_link` coordinates: metres and radians, arm base at the origin, **x away from the counter, y to the right, z up**; items sit at negative x.

| Key | What it is | How to get it |
|---|---|---|
| `table_z` | Tabletop height in base_link | Move the open gripper down until the fingertips just touch the counter, read the wrist point's z and subtract the fingertip length; or `scripts/py -c "from r1task.real import belief; print(belief.TABLE_Z)"` after a touch |
| `walls.y_min`, `walls.x_min` | One side wall (y ≥ `y_min`) and the back wall (x ≥ `x_min`) | Touch the wall with the fingertips, read the position |
| `blocks` | Boxes behind the items (tissue box, riser): half-plane `normal · p ≥ offset` below `height` | Measure its front face and height; one entry per box, or `[]` if none |
| `cups.<cup>.r_top`, `r_base`, `base_r` | Mouth radius, base radius, radius used for avoidance | Measure with a ruler, or the width of the cup in a look-down photo × (distance / focal length from `config/wrist_camera.json`) |
| `cups.<cup>.rim_z` | Mouth height above base_link | `table_z` + the cup's height |
| `items.<item>.h`, `w`, `t` | Height, width, thickness | Measure |
| `cups.*.description`, `items.*.description` | What the multimodal model is told the thing looks like | Write what distinguishes it in the image: colour, shape, text on it |
| `scan.sweep`, `scan.near` | Scan poses (7 joint angles): centre/left/right looking down, and in front of the base | Keep the shipped poses when the counter depth is similar; check with a look-only run (step 6) that the whole tabletop is in view, then adjust |
| `align_to` | Which cup a standing item is aligned to | Edit only if your items are arranged differently |

Check the file:

```bash
scripts/py -m r1task.real.scene          # prints the summary and every problem it can see
```

Validation only checks structure and plausible ranges; it cannot tell whether a measurement is right. Step 6 is how you check that.

## 3. Make a profile for this counter

Each counter gets a directory under `sites/<name>/`, so you can switch back later:

```bash
scripts/py scripts/site.py new lab2      # copies the current scene.json / workflow.json / wrist_camera.json into sites/lab2/
#   → edit sites/lab2/config/scene.json with your measurements from step 2
eval "$(scripts/py scripts/site.py use lab2)"   # this shell now uses sites/lab2/ (R1_SCENE / R1_WORKFLOW / R1_MEMORY)
scripts/py -m r1task.real.scene          # validates the one you are on
scripts/py scripts/site.py list          # which is current, which have a memory map
```

To keep using it in later shells, put the three `export` lines that `use` prints into `.env` (it is read by every script).

## 4. Build the memory map

The memory map is **where every item belongs**; it is not shipped and is different for every counter. The layout you have when you run `remember` becomes the "home" layout, so **lay everything out exactly as it should look when tidy first** — items at their home positions, cups standing, toothpaste and toothbrushes in the cups, facial cleanser cap towards the arm.

```bash
scripts/start_all.sh                     # cameras + dashboard
scripts/start_arm.sh                     # controller (only needed by remember, not by a run)
scripts/py -m r1task.real.pipeline remember   # 17 views, about 3 minutes; needs SAM3 (development.md#python)
```

It writes `state/memory/stage1.json` (or `state/memory/sites/<name>.json` when a profile is in use), keeps the previous one as `stage1_before_<time>.json`, and takes a scene-camera reference photo. `preflight.py` then shows `ok memory map`.

No SAM3? Write the file by hand and edit each item's `base_xy`, `z_top` and `inside` ([development.md](development.md#memory-map-built-per-site)):

```bash
mkdir -p state/memory/sites                     # state/memory without a profile
cp docs/examples/stage1.example.json state/memory/sites/lab2.json
scripts/py scripts/preflight.py                  # now shows ok memory map
```

## 5. Wrist camera

If you moved the camera or the bracket, calibrate again (`scripts/py -m r1task.real.scan <dir>`, then `scripts/py -m r1task.real.calibrate <dir>`, [hardware.md](hardware.md#wrist-camera-calibration)). With the same camera and bracket, the shipped `config/wrist_camera.json` is a starting point.

## 6. Check perception before letting it act

```bash
scripts/py -c "from r1task.agent import tools; print(tools.observe()); tools.park()"
```

The arm rises and looks from three directions; print out: every item is found, the pose (lying / standing) is right, and the positions on the dashboard's memory map sit on the items. If they do not, fix `scene.json` or recalibrate — do not go on to a full run.

## 7. One item, then a full run

```bash
scripts/py -m r1task.core list           # subtask names
scripts/trial.sh <subtask> 1             # one item, waits for the result
scripts/py -m r1task.agent run toothpaste   # one real item through the full workflow
```

Then a full run (`scripts/py -m r1task.agent run`, or 「开始整理」 on the dashboard). Tune parameters per item in `config/workflow.json` (or the dashboard's 「流程」); when you are happy, `scripts/py scripts/site.py save lab2` writes the workflow back into the profile.

## 8. Switching between counters later

```bash
scripts/py scripts/site.py list
eval "$(scripts/py scripts/site.py use lab2)"     # or another profile; memory map included
scripts/start_all.sh
```

The memory map follows the profile (`state/memory/sites/<name>.json`), so switching back needs no re-scan. `scripts/py scripts/site.py save <name>` stores the current workflow into the profile; `rm <name>` deletes both.

## Different items or cups

The five item names, both cup names and the per-name handling (toothbrush/toothpaste into a cup, the cleanser and the hand wash standing up, the cap-outward rule) are in code. A counter with the *same kinds* of things needs only `scene.json` + the memory map; a different kind of item needs `tidy_run.do_item` and the matching branches in `belief.py`: [development.md](development.md#adding-a-new-scenario).

## Pitfalls

- Running `remember` on a messy counter: that messy layout becomes the target for every later run.
- Using another counter's memory map or `scene.json`: the arm confidently puts things where they do not belong.
- `scene.json` validates but the numbers are wrong: nothing catches it until step 6.
- A facial cleanser lying cap-outward is refused by design; lay it cap towards the arm.
- After changing the lighting or the cups, delete `state/memory/cup_features.json` so the cup colours are learned again.
- Moving the white block behind the items without updating `blocks`: the collision check becomes wrong.
