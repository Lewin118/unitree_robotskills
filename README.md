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
    <img src="https://img.shields.io/badge/Robots-G1--D%20%7C%20R1--D%20%7C%20R1--7a-black" alt="Robots">
    <img src="https://img.shields.io/badge/Models-GPT%20%7C%20Claude%20%7C%20DeepSeek-6A5ACD" alt="Models">
    <img src="https://img.shields.io/badge/Skills-9-2E8B57" alt="Skills">
  </p>
</div>

**Unitree RobotSkills** is Unitree's official open-source skill library for its robots. If you own a Unitree robot, connect these skills to an agent such as Codex or Claude Code and the robot can paint, play board games, tidy a desk and more, with no data collection and no model training.

<p align="center">
  <img src="assets/architecture_v2.png" alt="RobotSkills architecture showing the General-Purpose Agent Harness, the painting, Gomoku, Chinese chess, sandwich, navigation, marker sorting and bathroom counter tidy skills, and the G1-D, R1-D and R1-7a robots" width="100%">
</p>

## 1. Highlights

1. **Ready to use**: a skill consists of a `SKILL.md` and its code tools. Connect it to an agent and it runs.
2. **Tested on real robots**: every skill has run on real hardware; see the [video demos](#demo) below.
3. **Several robots**: supports [G1-D](https://www.unitree.com/G1-D), [R1-D](https://www.unitree.com/R1-D) and [R1-7a](https://www.unitree.com/R1-7a); click a model to open its product page.
4. **Several models and agents**: GPT, Claude and DeepSeek models; agents such as Codex, Claude Code and DeepSeek-Harness.
5. **Many tasks, with room for more**: 9 skills across 7 kinds of task, with more to come, for hands-on trials, embodied AI research and real-world validation.

<a id="demo"></a>

## 2. Video Demo

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw.mp4"><img src="assets/preview_draw.gif" alt="Painting on G1-D" width="100%"></a>
      <p><b>Painting</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomoku.mp4"><img src="assets/preview_gomoku.gif" alt="Gomoku on G1-D" width="100%"></a>
      <p><b>Gomoku</b><br>G1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess.mp4"><img src="assets/preview_chess.gif" alt="Chinese Chess on G1-D" width="100%"></a>
      <p><b>Chinese Chess</b><br>G1-D (GPT6-Astra)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_navigation.mp4"><img src="assets/preview_navigation.gif" alt="Navigation" width="100%"></a>
      <p><b>Navigation</b><br>R1-D (GPT6-Astra)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw_r1d.mp4"><img src="assets/preview_draw_r1d.gif" alt="Painting on R1-D" width="100%"></a>
      <p><b>Painting</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomuku_r1d.mp4"><img src="assets/preview_gomoku_r1d.gif" alt="Gomoku on R1-D" width="100%"></a>
      <p><b>Gomoku</b><br>R1-D (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess_r1d.mp4"><img src="assets/preview_chess_r1d.gif" alt="Chinese Chess on R1-D" width="100%"></a>
      <p><b>Chinese Chess</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_sandwich_r1d.mp4"><img src="assets/preview_sandwich_r1d.gif" alt="Sandwich on R1-D" width="100%"></a>
      <p><b>Sandwich</b><br>R1-D (Fable5.2)</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_marker_sort.mp4"><img src="assets/preview_marker_sort.gif" alt="Marker Sorting" width="100%"></a>
      <p><b>Marker Sorting</b><br>R1-7a (Fable5.2)</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_bathroom_tidy.mp4"><img src="assets/preview_bathroom_tidy.gif" alt="Bathroom Counter Tidy on R1-7a" width="100%"></a>
      <p><b>Bathroom Counter Tidy</b><br>R1-7a (Fable5.2)</p>
    </td>
    <td align="center" colspan="4" width="66%">
      <p><b>More coming soon…</b></p>
    </td>
  </tr>
</table>

Click a preview to watch the full video. The demos are sped up, and part of the waiting time for model reasoning and network requests has been trimmed.

<a id="skills"></a>

## 3. Skills

<table>
  <tr><th>Task</th><th>Skill</th><th>Robot</th><th>Tested on real robots</th></tr>
  <tr><td rowspan="2">Painting</td><td><a href="skills/g1d-draw/README.md">g1d-draw</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td><a href="skills/r1d-draw/README.md">r1d-draw</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Gomoku</td><td><a href="skills/g1d-gomoku/README.md">g1d-gomoku</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td rowspan="2">Chinese chess</td><td><a href="skills/g1d-chess/README.md">g1d-chess</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td><a href="skills/r1d-chess/README.md">r1d-chess</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Sandwich making</td><td><a href="skills/r1d-sandwich/README.md">r1d-sandwich</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>Navigation</td><td><a href="skills/g1d-r1d-navigation/README.md">g1d-r1d-navigation</a></td><td>R1-D / G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>Marker sorting</td><td><a href="skills/r17a-marker-sort/README.md">r17a-marker-sort</a></td><td>R1-7a</td><td>Claude Fable 5.2<br>GPT-6.1 Terra<br>DeepSeek 4.1 Flash<br>About $1.42–$5.93 per run</td></tr>
  <tr><td>Bathroom counter tidy</td><td><a href="skills/r17a-bathroom-tidy/README.md">r17a-bathroom-tidy</a></td><td>R1-7a</td><td>Claude Fable 5.2</td></tr>
  <tr><td colspan="4" align="center">More coming soon…</td></tr>
</table>

Costs in the table are approximate ranges for completing a task once, for reference only; actual amounts depend on the model and API provider you use.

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
├── assets/                      # demo videos, previews and architecture diagrams
├── docs/
│   ├── architecture.md          # architecture and conventions of the library
│   └── safety.md                # safety requirements before running on a real robot
└── skills/
    └── <robot>-<task>/          # one directory per skill, independent of the others
        ├── SKILL.md             # instructions for the agent
        ├── README.md            # install, calibration and usage for people
        └── ...                  # the skill's own code, configuration and docs
```

See [docs/architecture.md](docs/architecture.md) for the architecture and conventions.

## 6. Safety

**These skills can drive a real robot. Check carefully before actual operation to ensure safety.**

- Every physical skill requires matching hardware and SDK versions, validated coordinates and units, current calibration, a cleared area, on-site personnel and an accessible hardware emergency stop.
- A software stop does not replace the hardware emergency stop. If the robot behaves dangerously, follow the on-site emergency stop and isolation procedure first, then collect logs with personal and site information removed.
- Do not reproduce safety issues on an unsupervised real robot. Report security issues privately to the maintainers, without public exploit details or credentials.

Read [docs/safety.md](docs/safety.md) and the limitations in each skill's documentation before connecting to hardware.

## 7. License

This project is licensed under the [Apache License 2.0](LICENSE). Third-party components bundled with a skill keep their original licenses, which are stored alongside them.

Our goal is to give AI agents the ability to act in the physical world, achieved step by step, one robot skill at a time.
