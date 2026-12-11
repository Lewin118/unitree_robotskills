<div align="center">
  <h1 align="center">Unitree RobotSkills</h1>
  <a href="https://www.unitree.com/" target="_blank">
    <img src="https://www.unitree.com/images/0079f8938336436e955ea3a98c4e1e59.svg" alt="Unitree LOGO" width="15%">
  </a>
  <p align="center"><b>The official skill library for Unitree robots · Plug into your agent and run</b></p>
  <p align="center">
    <a>English</a> | <a href="README.zh.md">中文</a>
  </p>
  <p align="center">
    <img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License">
    <img src="https://img.shields.io/badge/Robots-R1--D%20%7C%20R1--7a%20%7C%20G1--D%20%7C%20...-black" alt="Robots">
    <img src="https://img.shields.io/badge/Models-DeepSeek%20%7C%20Qwen%20%7C%20Claude%20%7C%20GPT%20%7C%20...-6A5ACD" alt="Models">
    <img src="https://img.shields.io/badge/Skills-10-2E8B57" alt="Skills">
  </p>
</div>

**Unitree RobotSkills** is Unitree's official open-source skill library for its robots. If you own a Unitree robot, connect these skills to an agent such as Codex or Claude Code and the robot can paint, play board games, tidy a desk and more, with no data collection and no model training.

## 1. Highlights

1. **Ready to use**: a skill consists of a `SKILL.md` and its code tools. Connect it to an agent and it runs.
2. **Tested on real robots**: every skill has run on real hardware; see the [video demos](#demo) below.
3. **Several robots**: supports [R1-D](https://www.unitree.com/R1-D), [R1-7a](https://www.unitree.com/R1-7a), [G1-D](https://www.unitree.com/G1-D) and more; click a model to open its product page.
4. **Several models**: supports DeepSeek, Qwen, Claude, GPT and other model families.
5. **Several agent harnesses**: supports DeepSeek-Harness, Claude Code, Codex and other agent harnesses.
6. **Many tasks, with room for more**: 10 skills across 8 kinds of task, with more to come, for hands-on trials, embodied AI research and real-world validation.

<p align="center">
  <img src="assets/architecture.png" alt="RobotSkills architecture: agent harnesses and models on top, the Unitree RobotSkills library in the middle, and the R1-D, R1-7a and G1-D robots below" width="100%">
</p>

<a id="demo"></a>

## 2. Video Demo

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_navigation.mp4"><img src="assets/preview_navigation.webp" alt="Navigation on R1-D" width="100%"></a>
      <p><b>Navigation</b><br>R1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw_r1d.mp4"><img src="assets/preview_draw_r1d.webp" alt="Painting on R1-D" width="100%"></a>
      <p><b>Painting</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomuku_r1d.mp4"><img src="assets/preview_gomoku_r1d.webp" alt="Gomoku on R1-D" width="100%"></a>
      <p><b>Gomoku</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess_r1d.mp4"><img src="assets/preview_chess_r1d.webp" alt="Chinese chess on R1-D" width="100%"></a>
      <p><b>Chinese chess</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_sandwich_r1d.mp4"><img src="assets/preview_sandwich_r1d.webp" alt="Sandwich making on R1-D" width="100%"></a>
      <p><b>Sandwich making</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_marker_sort.mp4"><img src="assets/preview_marker_sort.webp" alt="Marker sorting on R1-7a" width="100%"></a>
      <p><b>Marker sorting</b><br>R1-7a (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_bathroom_tidy.mp4"><img src="assets/preview_bathroom_tidy.webp" alt="Bathroom counter tidy on R1-7a" width="100%"></a>
      <p><b>Bathroom counter tidy</b><br>R1-7a (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw.mp4"><img src="assets/preview_draw.webp" alt="Painting on G1-D" width="100%"></a>
      <p><b>Painting</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomoku.mp4"><img src="assets/preview_gomoku.webp" alt="Gomoku on G1-D" width="100%"></a>
      <p><b>Gomoku</b><br>G1-D (GPT6-Astra)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess.mp4"><img src="assets/preview_chess.webp" alt="Chinese chess on G1-D" width="100%"></a>
      <p><b>Chinese chess</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_fold_cloth_g1d.mp4"><img src="assets/preview_fold_cloth_g1d.webp" alt="Shirt folding on G1-D" width="100%"></a>
      <p><b>Shirt folding</b><br>G1-D (Gemini4-Neon)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <p><b>More coming soon…</b></p>
    </td>
  </tr>
</table>

Click a preview to watch the full video. The demos are sped up, and part of the waiting time for model reasoning and network requests has been trimmed.

<a id="skills"></a>

## 3. Skills

<table>
  <tr><th>Task</th><th>Skill</th><th>Robot</th><th>Tested on real robots</th></tr>
  <tr><td>Navigation</td><td><a href="skills/g1d-r1d-navigation/README.md">g1d-r1d-navigation</a></td><td>R1-D / G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Painting</td><td><a href="skills/r1d-draw/README.md">r1d-draw</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Chinese chess</td><td><a href="skills/r1d-chess/README.md">r1d-chess</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Sandwich making</td><td><a href="skills/r1d-sandwich/README.md">r1d-sandwich</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Marker sorting</td><td><a href="skills/r17a-marker-sort/README.md">r17a-marker-sort</a></td><td>R1-7a</td><td>DeepSeek 4.1 Flash<br>Claude Fable 5.2<br>GPT-6.1 Terra</td></tr>
  <tr><td>Bathroom counter tidy</td><td><a href="skills/r17a-bathroom-tidy/README.md">r17a-bathroom-tidy</a></td><td>R1-7a</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Painting</td><td><a href="skills/g1d-draw/README.md">g1d-draw</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Chinese chess</td><td><a href="skills/g1d-chess/README.md">g1d-chess</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Gomoku</td><td><a href="skills/g1d-gomoku/README.md">g1d-gomoku</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Shirt folding</td><td><a href="skills/g1d-fold-cloth/README.md">g1d-fold-cloth</a></td><td>G1-D</td><td>Gemini4-Neon</td></tr>
  <tr><td colspan="4" align="center">More coming soon…</td></tr>
</table>

## 4. Quick Start

1. **Get the skill**: clone the whole repository, or download the skill you need with a sparse checkout.

   ```bash
   # Clone the whole repository
   git clone https://github.com/unitreerobotics/unitree_robotskills.git

   # Or: download a single skill with a sparse checkout
   git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_robotskills.git
   cd unitree_robotskills
   git sparse-checkout set skills/r17a-marker-sort   # replace with the skill you need
   ```

2. **Hand it to an agent**: have the agent read the skill's directory, usually starting from `SKILL.md`.
3. **Run**: the agent operates the robot step by step, following the skill's instructions, until the task is done.

## 5. Repository Layout

```text
unitree_robotskills/
├── README.md / README.zh.md / LICENSE
├── assets/                   # demo videos, previews and architecture diagrams
├── docs/
│   └── skill-conventions.md  # skill requirements and conventions
└── skills/
    ├── g1d-r1d-navigation/   # navigation on R1-D / G1-D: follows natural-language instructions, saves and returns to places
    ├── r1d-draw/             # painting on R1-D: plans strokes from a reference image, measures the paper, then paints
    ├── r1d-chess/            # Chinese chess on R1-D: reads the board, picks a move with an engine, moves pieces with both arms
    ├── r1d-sandwich/         # sandwich making on R1-D: locates the ingredients from images and makes a sandwich with both arms
    ├── r17a-marker-sort/     # marker sorting on R1-7a: puts scattered markers back into the box in colour-number order
    ├── r17a-bathroom-tidy/   # bathroom counter tidy on R1-7a: with the wrist camera only, puts brushes into cups and stands bottles upright
    ├── g1d-draw/             # painting on G1-D: plans strokes from a reference image, measures the paper, then paints
    ├── g1d-chess/            # Chinese chess on G1-D: reads the board, picks a move with an engine, moves pieces with either hand
    ├── g1d-gomoku/           # Gomoku on G1-D: reads the board from four cameras, picks a point, then picks and places the stone
    ├── g1d-fold-cloth/       # shirt folding on G1-D: reads head and wrist images and folds a flat shirt in seven stages
    ├── ...                   # more coming soon…
    └── <robot>-<task>/       # layout of every skill
        ├── SKILL.md          # instructions for the agent
        ├── README.md         # install, calibration and usage for people
        └── ...               # the skill's own code, configuration and docs
```

See [docs/skill-conventions.md](docs/skill-conventions.md) for the skill requirements and conventions.

<a id="safety"></a>

## 6. Safety

> [!WARNING]
> A moving robot can injure people and damage equipment. Know what the robot will do before you run it, stay next to it with a hardware emergency stop or a way to cut power within reach, and keep the workspace clear. You are responsible for the safe operation of your robot.

Each skill's own `safety.md` lists the specific limits of that skill.

## 7. License

This project is licensed under the [Apache License 2.0](LICENSE). Third-party components bundled with a skill keep their original licenses, which are stored alongside them.

Our goal is to give AI agents the ability to act in the physical world, achieved step by step, one robot skill at a time.
