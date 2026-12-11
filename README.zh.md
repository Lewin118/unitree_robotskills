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
    <img src="https://img.shields.io/badge/Robots-R1--D%20%7C%20R1--7a%20%7C%20G1--D%20%7C%20...-black" alt="Robots">
    <img src="https://img.shields.io/badge/Models-DeepSeek%20%7C%20Qwen%20%7C%20Claude%20%7C%20GPT%20%7C%20...-6A5ACD" alt="Models">
    <img src="https://img.shields.io/badge/Skills-10-2E8B57" alt="Skills">
  </p>
</div>

**Unitree RobotSkills** 是宇树官方开源的机器人技能库。只要你有一台宇树机器人，把这里的技能接入 Codex、Claude Code 等 Agent，机器人就能完成绘画、下棋、整理桌面等任务，不需要采集数据，也不需要训练模型。

## 1. 核心特点

1. **开箱即用**：技能由 `SKILL.md` 与相关代码工具构成，接入 Agent 就能执行。
2. **真机实测**：每个技能都在宇树真机上跑通，见下方的[视频演示](#demo)。
3. **多款机器人**：支持 [R1-D](https://www.unitree.com/cn/R1-D)、[R1-7a](https://www.unitree.com/cn/R1-7a)、[G1-D](https://www.unitree.com/cn/G1-D) 等，点击型号可查看产品介绍。
4. **多种模型**：支持 DeepSeek、Qwen、Claude、GPT 等系列模型。
5. **多种 Agent 框架**：支持 DeepSeek-Harness、Claude Code、Codex 等 Agent 框架。
6. **多种任务，持续扩展**：现有 10 个技能、8 类任务，并会持续增加；可用于上手体验、具身智能研究和落地验证。

<p align="center">
  <img src="assets/architecture.zh.png" alt="RobotSkills 架构图：上层是 Agent 框架与模型，中间是 Unitree RobotSkills 技能库，下层是 R1-D、R1-7a 与 G1-D 机器人" width="100%">
</p>

<a id="demo"></a>

## 2. 视频演示

<table>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_navigation.zh.mp4"><img src="assets/preview_navigation.zh.webp" alt="R1-D 自主导航" width="100%"></a>
      <p><b>自主导航</b><br>R1-D（GPT6-Astra）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw_r1d.mp4"><img src="assets/preview_draw_r1d.webp" alt="R1-D 绘画" width="100%"></a>
      <p><b>绘画</b><br>R1-D（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomuku_r1d.mp4"><img src="assets/preview_gomoku_r1d.webp" alt="R1-D 五子棋" width="100%"></a>
      <p><b>五子棋</b><br>R1-D（Fable5.2）</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess_r1d.mp4"><img src="assets/preview_chess_r1d.webp" alt="R1-D 中国象棋" width="100%"></a>
      <p><b>中国象棋</b><br>R1-D（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_sandwich_r1d.mp4"><img src="assets/preview_sandwich_r1d.webp" alt="R1-D 三明治制作" width="100%"></a>
      <p><b>三明治制作</b><br>R1-D（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_marker_sort.zh.mp4"><img src="assets/preview_marker_sort.zh.webp" alt="R1-7a 马克笔整理" width="100%"></a>
      <p><b>马克笔整理</b><br>R1-7a（Fable5.2）</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_bathroom_tidy.zh.mp4"><img src="assets/preview_bathroom_tidy.zh.webp" alt="R1-7a 洗漱台整理" width="100%"></a>
      <p><b>洗漱台整理</b><br>R1-7a（Fable5.2）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_draw.mp4"><img src="assets/preview_draw.webp" alt="G1-D 绘画" width="100%"></a>
      <p><b>绘画</b><br>G1-D（GPT6-Astra）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_gomoku.mp4"><img src="assets/preview_gomoku.webp" alt="G1-D 五子棋" width="100%"></a>
      <p><b>五子棋</b><br>G1-D（GPT6-Astra）</p>
    </td>
  </tr>
  <tr>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_chess.mp4"><img src="assets/preview_chess.webp" alt="G1-D 中国象棋" width="100%"></a>
      <p><b>中国象棋</b><br>G1-D（GPT6-Astra）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <a href="assets/demo_fold_cloth_g1d.mp4"><img src="assets/preview_fold_cloth_g1d.webp" alt="G1-D 叠衣" width="100%"></a>
      <p><b>叠衣</b><br>G1-D（Gemini4-Neon）</p>
    </td>
    <td align="center" colspan="2" width="33%">
      <p><b>持续更新中…</b></p>
    </td>
  </tr>
</table>

点击预览图查看完整视频。演示视频有加速，并剪去了部分模型思考和网络请求的等待时间。

<a id="skills"></a>

## 3. 技能列表

<table>
  <tr><th>任务</th><th>技能</th><th>机器人</th><th>真机实测</th></tr>
  <tr><td>自主导航</td><td><a href="skills/g1d-r1d-navigation/README.zh.md">g1d-r1d-navigation</a></td><td>R1-D / G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>绘画</td><td><a href="skills/r1d-draw/README.zh.md">r1d-draw</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>中国象棋</td><td><a href="skills/r1d-chess/README.zh.md">r1d-chess</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>三明治制作</td><td><a href="skills/r1d-sandwich/README.zh.md">r1d-sandwich</a></td><td>R1-D</td><td>Claude Fable 5.2</td></tr>
  <tr><td>马克笔整理</td><td><a href="skills/r17a-marker-sort/README.zh.md">r17a-marker-sort</a></td><td>R1-7a</td><td>DeepSeek 4.1 Flash<br>Claude Fable 5.2<br>GPT-6.1 Terra</td></tr>
  <tr><td>洗漱台整理</td><td><a href="skills/r17a-bathroom-tidy/README.zh.md">r17a-bathroom-tidy</a></td><td>R1-7a</td><td>Claude Fable 5.2</td></tr>
  <tr><td>绘画</td><td><a href="skills/g1d-draw/README.zh.md">g1d-draw</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>中国象棋</td><td><a href="skills/g1d-chess/README.zh.md">g1d-chess</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>五子棋</td><td><a href="skills/g1d-gomoku/README.zh.md">g1d-gomoku</a></td><td>G1-D</td><td>GPT6-Astra</td></tr>
  <tr><td>叠衣</td><td><a href="skills/g1d-fold-cloth/README.zh.md">g1d-fold-cloth</a></td><td>G1-D</td><td>Gemini4-Neon</td></tr>
  <tr><td colspan="4" align="center">持续更新中…</td></tr>
</table>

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
├── assets/                   # 演示视频、预览图与架构图
├── docs/
│   └── skill-conventions.md  # 技能规范与约定
└── skills/
    ├── g1d-r1d-navigation/   # R1-D / G1-D 自主导航：按自然语言指令边看边走，可记录并返回地点
    ├── r1d-draw/             # R1-D 绘画：按参考图规划笔画、测量纸面，再执行作画
    ├── r1d-chess/            # R1-D 中国象棋：看图识别棋局、引擎选着，双臂抓放走子
    ├── r1d-sandwich/         # R1-D 三明治制作：看图定位食材，双臂完成一份三明治
    ├── r17a-marker-sort/     # R1-7a 马克笔整理：把散落的马克笔按颜色编号插回笔盒
    ├── r17a-bathroom-tidy/   # R1-7a 洗漱台整理：仅凭腕部相机把牙具放回杯中、瓶子立回原位
    ├── g1d-draw/             # G1-D 绘画：按参考图规划笔画、测量纸面，再执行作画
    ├── g1d-chess/            # G1-D 中国象棋：看图识别棋局、引擎选着，左右手抓放走子
    ├── g1d-gomoku/           # G1-D 五子棋：四路相机识别棋局，自主选点并抓取落子
    ├── g1d-fold-cloth/       # G1-D 叠衣：看头腕图像，按七个阶段折叠平铺短袖上衣
    ├── ...                   # 持续更新中…
    └── <机器人>-<任务>/      # 技能目录模板
        ├── SKILL.md          # 给 Agent 的操作说明
        ├── README.md         # 给人看的安装、标定与使用说明
        └── ...               # 该技能自己的代码、配置与文档
```

技能规范与约定见 [docs/skill-conventions.zh.md](docs/skill-conventions.zh.md)。

<a id="safety"></a>

## 6. 安全

> [!WARNING]
> 运行中的机器人可能伤人，也可能损坏设备。运行前了解机器人会做哪些动作；运行时人在机器人旁边，硬件急停或断电开关伸手可及；工作区内不要有无关的人和物。你需要对机器人的安全运行负责。

每个技能的具体限制见该技能目录下的 `safety.md`。

## 7. 许可证

本项目采用 [Apache License 2.0](LICENSE)。技能内附带的第三方组件保留其原始许可证，许可证文件放在组件所在的目录。

我们的目标是让 AI Agent 具备在物理世界中行动的能力，并以机器人技能为单位逐步实现。
