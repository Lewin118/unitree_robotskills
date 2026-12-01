<div align="center">
  <h1 align="center">Unitree RobotSkills</h1>
  <a href="https://www.unitree.com/" target="_blank">
    <img src="https://www.unitree.com/images/0079f8938336436e955ea3a98c4e1e59.svg" alt="Unitree LOGO" width="15%">
  </a>
  <p align="center"><b>Unitree Robots · General Skills for Agents in the Physical World</b></p>
  <p align="center">
    <a>English</a> | <a href="README.zh.md">中文</a>
  </p>
  <p align="center">
    <img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License">
    <img src="https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white" alt="Python">
    <img src="https://img.shields.io/badge/Robots-G1--D%20%7C%20R1--D%20%7C%20R1--7a-black" alt="Robots">
  </p>
</div>

**Unitree RobotSkills** provides reusable Agent skills for Unitree robots. Agents such as Codex and Claude Code can use these skills with the capabilities each workflow requires, such as image input, shell access or MCP tools. See each skill's README for its setup and runtime requirements.

> **Unitree Robots × Frontier AI → Entering the Era of Physical AI**: one general AI agent empowers multiple Unitree robots, turning intelligence in conversation into action in the physical world.

## 📺 Video Demo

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
  </tr>
</table>

Click a preview to watch the full video. The demos are sped up, and part of the waiting time for model reasoning and network requests has been trimmed.

## 0. 📖 Introduction

### 1. Why It Matters

RobotSkills gives an Agent the instructions, observations and tools it needs for each task.

- **Visual perception**: raw camera frames from the robot, read and interpreted directly by the agent.
- **Motion control**: bounded robot tools built on Unitree SDK2 / DDS (arm poses, gripper, base motion, return to home).
- **Skill knowledge**: a `SKILL.md` or tool description that tells the agent how to perform the task, what to check and when to stop.

The agent closes the loop autonomously: observe → reason → act → verify. A new task only requires a new skill, not a new model; supporting a new robot only requires adding its tools.

<p align="center">
  <img src="assets/architecture_v2.png" alt="RobotSkills architecture showing the General-Purpose Agent Harness, the painting, Gomoku, Chinese chess, sandwich, navigation, marker sorting and bathroom counter tidy skills, and the G1-D, R1-D and R1-7a robots" width="100%">
</p>

### 2. Skills

| Skill | Robot | What the agent does | Interface |
| --- | --- | --- | --- |
| [g1d_draw](skills/g1d_draw/README.md) | G1-D | Plans strokes, measures the paper and material points, compiles trajectories offline, then paints through the SDK | [SKILL.md](skills/g1d_draw/SKILL.md) |
| [r1d_draw](skills/r1d_draw/README.md) | R1-D | Plans strokes, measures the paper and material points, compiles trajectories offline, then paints through a controller run on the robot over wired SSH | [SKILL.md](skills/r1d_draw/SKILL.md) |
| [g1d_gomoku](skills/g1d_gomoku/README.md) | G1-D | Recognizes the 19×19 board from four cameras, selects a move, picks and places the stone with the right arm and returns to home; asks for user confirmation before releasing the gripper | [SKILL.md](skills/g1d_gomoku/SKILL.md), autonomous-round CLI |
| [g1d_chess](skills/g1d_chess/README.md) | G1-D | Recognizes the Chinese chess board, plans the move for the current round with Fairy-Stockfish, picks and places with either hand, handles captures and reviews the result | [SKILL.md](skills/g1d_chess/SKILL.md), service and single-round scripts |
| [r1d_chess](skills/r1d_chess/README.md) | R1-D | Reads the Chinese chess board from the head camera, selects the move with Fairy-Stockfish, generates grasp and release poses, runs a full preflight, judges every visual gate from the head and wrist images, picks and places with either Dex1 gripper, handles captures and reviews the result; includes bring-up tools for a new robot (camera check, head camera calibration, arm accuracy calibration, scene and board calibration) | [SKILL.md](skills/r1d_chess/SKILL.md), chess service, robot runtime and single-round commands |
| [r1d_sandwich](skills/r1d_sandwich/README.md) | R1-D | Reads the head and wrist images, estimates object positions, emits direct end-effector waypoints and makes one sandwich with both Dex1 grippers and a fixed lift; includes planner preview, shadow mode and run-metric collection | [SKILL.md](skills/r1d_sandwich/SKILL.md), local EEF service and direct-waypoint CLI |
| [g1d_r1d_navigation](skills/g1d_r1d_navigation/README.md) | R1-D / G1-D | Navigates autonomously from natural-language instructions through MCP tools: observes, moves, keeps reasoning while in motion, and records and returns to places | MCP tool server; plus a deterministic preview CLI |
| [r17a_marker_sort](skills/r17a_marker_sort/README.md) | R1-7a | Locates the pen box, picks up the markers one by one and puts them into their slots in colour-number order | [SKILL.md](skills/r17a_marker_sort/SKILL.md) |
| [r17a_bathroom_tidy](skills/r17a_bathroom_tidy/README.md) | R1-7a | Tidies a bathroom counter with the wrist camera only: a multimodal model points at each item in the image and judges every step, while code plans collision-checked paths; puts the toothpaste and toothbrushes into their cups and stands the facial cleanser and hand wash upright, with retries, a live dashboard, recording and replay | [SKILL.md](skills/r17a_bathroom_tidy/SKILL.md), run CLI, dashboard, MCP tool server |

### 3. 🗺️ Repository Layout

```text
unitree_robotskills/
├── README.md / README.zh.md / LICENSE
├── pyproject.toml               # all skill dependencies (extras) and packaging
├── assets/                      # demo videos, previews and architecture diagrams
├── docs/
│   ├── architecture.md          # interface conventions and lifecycle
│   └── safety.md                # safety requirements before running on a real robot
└── skills/
    ├── g1d_draw/                # G1-D painting: stroke planning, measurement, offline compilation and SDK execution
    ├── r1d_draw/                # R1-D painting: stroke planning, measurement, offline compilation and on-robot execution
    ├── g1d_gomoku/              # G1-D Gomoku: autonomous rounds and hardware tools
    ├── g1d_chess/               # G1-D Chinese chess: service, scripts and board annotation tools
    ├── r1d_chess/               # R1-D Chinese chess: service, robot runtime, setup and calibration tools
    ├── r1d_sandwich/            # R1-D sandwich: direct EEF service, planner checks and run tools
    ├── g1d_r1d_navigation/      # G1-D / R1-D navigation: MCP runtime and preview skeleton
    ├── r17a_marker_sort/        # R1-7a marker sorting: step scripts, IK and camera calibration
    └── r17a_bathroom_tidy/      # R1-7a bathroom counter tidy: skills, workflow graph, dashboard and controller patch
```

### 4. ⚠️ Safety

**These skills can drive a real robot. Check carefully before actual operation to ensure safety.**

- Every physical skill requires matching hardware and SDK versions, validated coordinates and units, current calibration, a cleared area, on-site personnel and an accessible hardware emergency stop.
- A software stop does not replace the hardware emergency stop. If the robot behaves dangerously, follow the on-site emergency stop and isolation procedure first, then collect logs with personal and site information removed.
- Do not reproduce safety issues on an unsupervised real robot. Report security issues privately to the maintainers, without public exploit details or credentials.

Read [docs/safety.md](docs/safety.md) and the limitations in each skill's documentation before connecting to hardware.

### 5. 🙏 Acknowledgements

This project builds on the following open-source projects. Please visit each project's page for its license:

1. [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python): DDS communication with Unitree robots (bundled with the Gomoku skill under BSD 3-Clause)
2. [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate): teleoperation and image service for Unitree robots
3. [unitree_ros](https://github.com/unitreerobotics/unitree_ros): G1 and R1-D robot descriptions
4. [Pinocchio](https://github.com/stack-of-tasks/pinocchio) and [CasADi](https://github.com/casadi/casadi): kinematics and inverse kinematics
5. [Fairy-Stockfish](https://github.com/fairy-stockfish/Fairy-Stockfish): Chinese chess engine (installed separately)
6. [DeepSeek-Harness](https://github.com/deepseek-ai/deepseek-harness) and the [Model Context Protocol](https://modelcontextprotocol.io): agent host and tool protocol for the navigation skill
7. [Cyclone DDS](https://github.com/eclipse-cyclonedds/cyclonedds), [OpenCV](https://github.com/opencv/opencv) and [pyzmq](https://github.com/zeromq/pyzmq)
8. [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk): serial SDK of the R1-7a arm (the bathroom counter tidy skill ships a patch for it), [LangGraph](https://github.com/langchain-ai/langgraph): run orchestration of the bathroom counter tidy skill, and [three.js](https://github.com/mrdoob/three.js): 3D view of its dashboard

### 6. 📝 License

This project is licensed under the [Apache License 2.0](LICENSE). Bundled third-party components keep their original licenses, stored next to the components (for example `skills/g1d_gomoku/models/g1/licenses/`, `skills/g1d_gomoku/src/unitree_sdk2py/LICENSE` and `skills/r1d_chess/third_party/robot_runtime/LICENSE`). Third-party models, SDKs, assets and data are governed by their own licenses.

Our goal is to give AI agents the ability to act in the physical world, achieved step by step, one robot skill at a time.
