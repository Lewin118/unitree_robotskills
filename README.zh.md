<div align="center">
  <h1 align="center">Unitree RobotSkills</h1>
  <a href="https://www.unitree.com/" target="_blank">
    <img src="https://www.unitree.com/images/0079f8938336436e955ea3a98c4e1e59.svg" alt="Unitree LOGO" width="15%">
  </a>
  <p align="center"><b>宇树官方机器人技能库 · 接入 Agent，开箱即用</b></p>
  <p align="center">
    <a href="README.md">English</a> | <a>中文</a>
  </p>
  <p align="center">
    <img src="https://img.shields.io/badge/License-Apache--2.0-blue.svg" alt="License">
    <img src="https://img.shields.io/badge/Robots-G1--D%20%7C%20R1--D%20%7C%20R1--7a-black" alt="Robots">
    <img src="https://img.shields.io/badge/Models-GPT%20%7C%20Claude%20%7C%20DeepSeek-6A5ACD" alt="Models">
    <img src="https://img.shields.io/badge/Skills-9-2E8B57" alt="Skills">
  </p>
</div>

**Unitree RobotSkills** 是宇树官方开源的机器人技能库。只要你有一台宇树机器人，把这里的技能接入 Codex、Claude Code 等 Agent，机器人就能完成绘画、下棋、整理桌面等任务，不需要采集数据，也不需要训练模型。

<p align="center">
  <img src="assets/architecture_v2.zh.png" alt="RobotSkills 架构图，展示通用 Agent Harness、绘画、五子棋、中国象棋、三明治、导航、马克笔整理与洗漱台整理技能，以及 G1-D、R1-D 与 R1-7a 机器人" width="100%">
</p>

## 1. 核心特点

1. **开箱即用**：技能由 `SKILL.md` 与相关代码工具构成，接入 Agent 就能执行。
2. **真机实测**：每个技能都在宇树真机上跑通，见下方的[视频演示](#demo)。
3. **多款机器人**：支持 [G1-D](https://www.unitree.com/cn/G1-D)、[R1-D](https://www.unitree.com/cn/R1-D)、[R1-7a](https://www.unitree.com/cn/R1-7a)，点击型号可查看产品介绍。
4. **多种模型与 Agent**：GPT、Claude、DeepSeek 系列模型；Codex、Claude Code、DeepSeek-Harness 等 Agent。
5. **多种任务，持续扩展**：现有 9 个技能、7 类任务，并会持续增加；可用于上手体验、具身智能研究和落地验证。

<a id="demo"></a>

## 2. 视频演示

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
    <td align="center" colspan="4" width="66%">
      <p><b>持续更新中…</b></p>
    </td>
  </tr>
</table>

点击预览图查看完整视频。演示视频有加速，并剪去了部分模型思考和网络请求的等待时间。

<a id="skills"></a>

## 3. 技能列表

<table>
  <tr><th>任务</th><th>技能</th><th>机器人</th><th>真机实测</th></tr>
  <tr><td rowspan="2">绘画</td><td><a href="skills/g1d-draw/README.zh.md">g1d-draw</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td><a href="skills/r1d-draw/README.zh.md">r1d-draw</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>五子棋</td><td><a href="skills/g1d-gomoku/README.zh.md">g1d-gomoku</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td rowspan="2">中国象棋</td><td><a href="skills/g1d-chess/README.zh.md">g1d-chess</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td><a href="skills/r1d-chess/README.zh.md">r1d-chess</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>做三明治</td><td><a href="skills/r1d-sandwich/README.zh.md">r1d-sandwich</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>自主导航</td><td><a href="skills/g1d-r1d-navigation/README.zh.md">g1d-r1d-navigation</a></td><td>R1-D / G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>马克笔整理</td><td><a href="skills/r17a-marker-sort/README.zh.md">r17a-marker-sort</a></td><td>R1-7a</td><td>Claude Fable 5.2<br>GPT-6.1 Terra<br>DeepSeek 4.1 Flash<br>单次花费约 $1.42～$5.93</td></tr>
  <tr><td>洗漱台整理</td><td><a href="skills/r17a-bathroom-tidy/README.zh.md">r17a-bathroom-tidy</a></td><td>R1-7a</td><td>Claude Fable 5.2</td></tr>
  <tr><td colspan="4" align="center">持续更新中…</td></tr>
</table>

表中花费是完成一次任务的大致范围，仅供参考，实际金额取决于所用模型和 API 服务商。

## 4. 快速上手

1. **获取技能**：克隆完整仓库，或者通过稀疏检出下载你需要的技能。

   ```bash
   # 克隆完整仓库
   git clone https://github.com/unitreerobotics/unitree_robotskills.git

   # 或者：通过稀疏检出只下载一个技能
   git clone --depth 1 --filter=blob:none --sparse https://github.com/unitreerobotics/unitree_robotskills.git
   cd unitree_robotskills
   git sparse-checkout set skills/r17a-marker-sort   # 换成你需要的技能
   ```

2. **交给 Agent**：让 Agent 阅读这个技能的目录，一般从 `SKILL.md` 开始。
3. **开始执行**：Agent 会按技能说明一步步操作机器人，完成任务。

## 5. 目录结构

```text
unitree_robotskills/
├── README.md / README.zh.md / LICENSE
├── assets/                      # 演示视频、预览图与架构图
├── docs/
│   ├── architecture.md          # 技能库的架构与约定
│   └── safety.md                # 真机运行前的安全要求
└── skills/
    └── <机器人>-<任务>/          # 每个技能一个目录，互相独立
        ├── SKILL.md             # 给 Agent 的操作说明
        ├── README.md            # 给人看的安装、标定与使用说明
        └── ...                  # 该技能自己的代码、配置与文档
```

架构与约定见 [docs/architecture.zh.md](docs/architecture.zh.md)。

## 6. 安全

**这些技能可以驱动真实机器人，在实际运行前请仔细检查，确保安全。**

- 所有实体技能都需要匹配的硬件与 SDK 版本、经过验证的坐标与单位、当前标定、清空的场地、现场值守人员，以及触手可及的硬件急停。
- 软件停止不能替代硬件急停，设备出现危险时，先按现场急停与隔离流程处理，再收集去除个人和现场信息的日志。
- 不要在无人监护的真实机器人上复现安全问题。安全问题请私下报告给维护者，不要公开利用细节或密钥。

接入硬件前请阅读 [docs/safety.zh.md](docs/safety.zh.md) 和各技能文档中的限制说明。

## 7. 许可证

本项目采用 [Apache License 2.0](LICENSE)。技能内附带的第三方组件保留其原始许可证，许可证文件放在组件所在的目录。

我们的目标是让 AI Agent 具备在物理世界中行动的能力，并以机器人技能为单位逐步实现。
