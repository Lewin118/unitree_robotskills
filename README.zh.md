<div align="center">
  <h1 align="center">Unitree RobotSkills</h1>
  <a href="https://www.unitree.com/" target="_blank">
    <img src="https://www.unitree.com/images/0079f8938336436e955ea3a98c4e1e59.svg" alt="Unitree LOGO" width="15%">
  </a>
  <p align="center"><b>宇树机器人 · 面向 Agent 的物理世界通用技能</b></p>
  <p align="center">
    <a href="README.md">English</a> | <a>中文</a>
  </p>
  <p align="center">
    <img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License">
    <img src="https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white" alt="Python">
    <img src="https://img.shields.io/badge/Robots-G1--D%20%7C%20R1--D%20%7C%20R1--7a-black" alt="Robots">
  </p>
</div>

**Unitree RobotSkills** 为宇树机器人提供可复用的 Agent 技能。Codex、Claude Code 等 Agent 可以按各技能的说明接入，使用任务所需的图像输入、Shell 或 MCP 工具。安装步骤和运行环境要求见各技能的 README。

> **宇树机器人 × 最前沿 AI → 迈入物理 AI 时代**：一个通用 AI Agent 为多款宇树机器人赋能，把对话中的智能变成物理世界中的行动。

## 📺 视频演示

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw.mp4"><img src="assets/preview_draw.gif" alt="G1-D 绘画" width="100%"></a>
      <p><b>绘画</b><br>G1-D（GPT6-Astra）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomoku.mp4"><img src="assets/preview_gomoku.gif" alt="G1-D 五子棋" width="100%"></a>
      <p><b>五子棋</b><br>G1-D（GPT6-Astra）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess.mp4"><img src="assets/preview_chess.gif" alt="G1-D 中国象棋" width="100%"></a>
      <p><b>中国象棋</b><br>G1-D（GPT6-Astra）</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_navigation.mp4"><img src="assets/preview_navigation.gif" alt="导航" width="100%"></a>
      <p><b>导航</b><br>R1-D（GPT6-Astra）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw_r1d.mp4"><img src="assets/preview_draw_r1d.gif" alt="R1-D 绘画" width="100%"></a>
      <p><b>绘画</b><br>R1-D（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomuku_r1d.mp4"><img src="assets/preview_gomoku_r1d.gif" alt="R1-D 五子棋" width="100%"></a>
      <p><b>五子棋</b><br>R1-D（Fable5.2）</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess_r1d.mp4"><img src="assets/preview_chess_r1d.gif" alt="R1-D 中国象棋" width="100%"></a>
      <p><b>中国象棋</b><br>R1-D（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_sandwich_r1d.mp4"><img src="assets/preview_sandwich_r1d.gif" alt="R1-D 三明治" width="100%"></a>
      <p><b>三明治</b><br>R1-D（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_marker_sort.mp4"><img src="assets/preview_marker_sort.gif" alt="马克笔整理" width="100%"></a>
      <p><b>马克笔整理</b><br>R1-7a（Fable5.2）</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_bathroom_tidy.mp4"><img src="assets/preview_bathroom_tidy.gif" alt="R1-7a 洗漱台整理" width="100%"></a>
      <p><b>洗漱台整理</b><br>R1-7a（Fable5.2）</p>
    </td>
  </tr>
</table>

点击预览图查看完整视频。演示视频有加速，并剪去了部分模型思考和网络请求的等待时间。

## 0. 📖 项目简介

### 1. 项目价值

RobotSkills 为 Agent 提供每项任务所需的操作说明、现场观测和工具。

- **视觉感知**：机器人相机的原始画面，由 Agent 直接读取并理解。
- **运动控制**：基于 Unitree SDK2 / DDS、带边界约束的机器人工具（手臂位姿、夹爪、底盘运动、归位）。
- **技能知识**：`SKILL.md` 或工具说明，告诉 Agent 任务如何执行、需要检查什么、何时停止。

Agent 自主完成闭环：观察 → 推理 → 执行 → 验证。新增任务只需编写新技能，无需训练新模型；支持新机器人只需补充相应的工具。

<p align="center">
  <img src="assets/architecture_v2.zh.png" alt="RobotSkills 架构图，展示通用 Agent Harness、绘画、五子棋、中国象棋、三明治、导航、马克笔整理与洗漱台整理技能，以及 G1-D、R1-D 与 R1-7a 机器人" width="100%">
</p>

### 2. 技能列表

| 技能 | 机器人 | Agent 完成的工作 | 接口 |
| --- | --- | --- | --- |
| [g1d_draw](skills/g1d_draw/README.zh.md) | G1-D | 规划笔画、测量纸面与材料点、离线编译轨迹，再通过 SDK 执行绘制 | [SKILL.zh.md](skills/g1d_draw/SKILL.zh.md) |
| [r1d_draw](skills/r1d_draw/README.zh.md) | R1-D | 规划笔画、测量纸面与材料点、离线编译轨迹，再通过有线 SSH 在机器人上执行绘制 | [SKILL.zh.md](skills/r1d_draw/SKILL.zh.md) |
| [g1d_gomoku](skills/g1d_gomoku/README.zh.md) | G1-D | 通过四路相机识别 19×19 棋局，自主选点，右臂抓放棋子并归位；松爪前征得用户确认 | [SKILL.zh.md](skills/g1d_gomoku/SKILL.zh.md)、自主轮次 CLI |
| [g1d_chess](skills/g1d_chess/README.zh.md) | G1-D | 识别中国象棋棋局，调用 Fairy-Stockfish 规划本轮走法，左右手抓放、处理吃子并复盘结果 | [SKILL.zh.md](skills/g1d_chess/SKILL.zh.md)、服务与单轮脚本 |
| [r1d_chess](skills/r1d_chess/README.zh.md) | R1-D | 通过头部相机读中国象棋棋局，调用 Fairy-Stockfish 选着，生成抓放位姿并做完整预检，依据头图和腕图判断每个视觉门禁，用左右 Dex1 夹爪抓放、处理吃子并复盘结果；自带新机器人上线工具（相机检查、头部相机标定、机械臂精度标定、场景与棋盘标定） | [SKILL.zh.md](skills/r1d_chess/SKILL.zh.md)、象棋服务、机器人运行时与单轮命令 |
| [r1d_sandwich](skills/r1d_sandwich/README.zh.md) | R1-D | 读取头部和两路腕部图像，估计物体位置，直接下发末端路点，用左右 Dex1 夹爪和固定升降制作一份三明治；包含 planner 预演、shadow 模式和运行指标采集 | [SKILL.zh.md](skills/r1d_sandwich/SKILL.zh.md)、本机 EEF 服务与直出末端命令行 |
| [g1d_r1d_navigation](skills/g1d_r1d_navigation/README.zh.md) | R1-D / G1-D | 依据自然语言指令，通过 MCP 工具自主导航：观察画面、移动、移动中持续推理，并可记录与返回地点 | MCP 工具服务；另有确定性预览 CLI |
| [r17a_marker_sort](skills/r17a_marker_sort/README.zh.md) | R1-7a | 定位笔盒，逐支抓起，按照颜色顺序放入对应的槽位 | [SKILL.zh.md](skills/r17a_marker_sort/SKILL.zh.md) |
| [r17a_bathroom_tidy](skills/r17a_bathroom_tidy/README.zh.md) | R1-7a | 只靠腕部相机整理洗漱台：多模态模型在画面上指出每件物品并判断每一步成没成，代码规划带碰撞检查的路径；把牙膏和牙刷放进杯子、把洗面奶和洗手液立回原位，带重试、实时看板、录制和回放 | [SKILL.zh.md](skills/r17a_bathroom_tidy/SKILL.zh.md)、运行命令行、看板、MCP 工具服务 |

### 3. 🗺️ 目录结构

```text
unitree_robotskills/
├── README.md / README.zh.md / LICENSE
├── pyproject.toml               # 全部技能依赖（extras）与打包配置
├── assets/                      # 演示视频、预览图与架构图
├── docs/
│   ├── architecture.md          # 接口约定与生命周期
│   └── safety.md                # 真机运行前的安全要求
└── skills/
    ├── g1d_draw/                # G1-D 绘画：笔画规划、测量、离线编译与 SDK 执行
    ├── r1d_draw/                # R1-D 绘画：笔画规划、测量、离线编译与机器人端执行
    ├── g1d_gomoku/              # G1-D 五子棋：自主轮次与硬件工具
    ├── g1d_chess/               # G1-D 中国象棋：服务、脚本与棋盘标注工具
    ├── r1d_chess/               # R1-D 中国象棋：服务、机器人运行时、setup 与标定工具
    ├── r1d_sandwich/            # R1-D 三明治：直出末端服务、planner 检查与运行工具
    ├── g1d_r1d_navigation/      # G1-D / R1-D 导航：MCP 运行时与预览骨架
    ├── r17a_marker_sort/        # R1-7a 马克笔整理：分步脚本、IK 与相机标定
    └── r17a_bathroom_tidy/      # R1-7a 洗漱台整理：技能、工作流图、看板与控制端补丁
```

### 4. ⚠️ 安全

**这些技能可以驱动真实机器人，在实际运行前请仔细检查，确保安全。**

- 所有实体技能都需要匹配的硬件与 SDK 版本、经过验证的坐标与单位、当前标定、清空的场地、现场值守人员，以及触手可及的硬件急停。
- 软件停止不能替代硬件急停，设备出现危险时，先按现场急停与隔离流程处理，再收集去除个人和现场信息的日志。
- 不要在无人监护的真实机器人上复现安全问题。安全问题请私下报告给维护者，不要公开利用细节或密钥。

接入硬件前请阅读 [docs/safety.zh.md](docs/safety.zh.md) 和各技能文档中的限制说明。

### 5. 🙏 致谢

本项目基于以下开源项目，许可证请访问各项目页面查看：

1. [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)：宇树机器人 DDS 通信（以 BSD 3-Clause 随五子棋技能内置）
2. [xr_teleoperate](https://github.com/unitreerobotics/xr_teleoperate)：宇树机器人遥操作和图像服务
3. [unitree_ros](https://github.com/unitreerobotics/unitree_ros)：G1 与 R1-D 机器人描述
4. [Pinocchio](https://github.com/stack-of-tasks/pinocchio) 与 [CasADi](https://github.com/casadi/casadi)：运动学与逆运动学
5. [Fairy-Stockfish](https://github.com/fairy-stockfish/Fairy-Stockfish)：中国象棋引擎（需单独安装）
6. [DeepSeek-Harness](https://github.com/deepseek-ai/deepseek-harness) 与 [Model Context Protocol](https://modelcontextprotocol.io)：导航技能的 Agent 宿主与工具协议
7. [Cyclone DDS](https://github.com/eclipse-cyclonedds/cyclonedds)、[OpenCV](https://github.com/opencv/opencv)、[pyzmq](https://github.com/zeromq/pyzmq)
8. [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk)：R1-7a 机械臂串口 SDK（洗漱台整理技能为其附带补丁），[LangGraph](https://github.com/langchain-ai/langgraph)：洗漱台整理技能的运行编排，[three.js](https://github.com/mrdoob/three.js)：其看板的 3D 视图

### 6. 📝 许可证

本项目采用 [Apache License 2.0](LICENSE)。随包内置的第三方组件保留其原始许可证，存放在组件旁（如 `skills/g1d_gomoku/models/g1/licenses/`、`skills/g1d_gomoku/src/unitree_sdk2py/LICENSE` 与 `skills/r1d_chess/third_party/robot_runtime/LICENSE`）。第三方模型、SDK、素材与数据遵守各自的许可。

我们的目标是让 AI Agent 具备在物理世界中行动的能力，并以机器人技能为单位逐步实现。
