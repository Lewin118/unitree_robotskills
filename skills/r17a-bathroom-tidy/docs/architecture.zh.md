# 架构：R1-7a 洗漱台整理

[English](architecture.md) | 中文

一句话：**工作流是数据，技能是代码，感知交给多模态模型，判断留证据，每一轮都能回放**。
人在看板上看、改、确认；agent 按工作流执行并把结果写回。

本文讲分层、数据流、进程和文件。一轮整理的具体步骤和门槛见 [workflow.zh.md](workflow.zh.md)，每个技能见 [skills.zh.md](skills.zh.md)。

## 1. 分层

```mermaid
flowchart TB
  subgraph Human["人 · 看板 :8099"]
    H1["看：全景 / 腕部 / 俯视 · 记忆地图 · URDF · 思考链路（简化 / 详细）"]
    H2["改：工作流（流程）· 一句话微调"]
    H3["确认：复看拿不准时点 成了 / 没成"]
    H4["录：自动录制 · 回放 · 拍摄模式出片"]
  end

  subgraph Core["通用范式 src/r1task/core"]
    C1["Subtask：setup · check · run · guard"]
    C2["trial：单项练习 · 成绩 · 失败归因 · 达标门槛"]
  end
  subgraph Pack["场景包 src/r1task/packs"]
    K1["bathroom：子任务 · 起始条件 · 连锁检查 · 组合"]
  end

  subgraph Agent["编排 src/r1task/agent"]
    A1["graph：prepare → choose → act → review → finish（LangGraph）"]
    A2["tools：机器人能力的唯一出口 + 机械臂锁"]
    A3["record · tune · mcp_server"]
  end

  subgraph Item["一件物品的流程 src/r1task/real/tidy_run.do_item"]
    I1["定位（位置记忆，必要时再看一眼）"] --> I2["规划整条路（过碰撞检查）"]
    I2 -->|"规划不出来"| I5["换办法：夹点后退 → 搬到空位 → 拨开"]
    I5 --> I2
    I2 --> I3["执行技能"] --> I4["复看：证据 + 看图 + 问人"]
  end

  subgraph Skill["技能 src/r1task/real/skills"]
    S1["into_cup · stand_at · upright · relocate · push …"]
    S2["skill_catalog：目录 · 状态 · 失败归因"]
  end
  subgraph Percept["感知 src/r1task/real"]
    P1["belief：三眼扫描 · 多视角融合 · 位置记忆 · 杯子近看"]
    P2["vlm：大模型直接指（两头像素 / 杯口）"]
    P3["judge：看图判成没成"]
  end
  subgraph Body["本体"]
    B1["motion.Planner：逆解 · 直线 · 外形点"]
    B2["link.RealArm：FIFO 指令 · 状态 · 整条轨迹上传 · 夹爪 · 温度"]
    B3["slow_move（C++）：唯一碰串口 · 50 Hz · 样条回放"]
  end

  subgraph Data["数据"]
    D1[("config/workflow.json")]
    D2[("state/memory：stage1.json 原位 · belief.json 现状")]
    D3[("state/tidy/log.jsonl · judge.jsonl")]
    D4[("state/rec/ 录制")]
    D5["docs/lessons.zh.md"]
  end

  H2 --> D1 --> A1
  Core --> Pack --> A2
  A1 --> A2 --> Item
  Item --> Skill --> Body
  Item --> Percept --> Body
  Percept <--> D2
  Item --> D3
  A3 --> D4
  A1 -->|"say / World"| H1
  H3 --> I4
  D3 & D4 -.复盘.-> D5 -.改参数 / 改技能.-> D1
```

| 层 | 目录 | 职责 | 不做什么 |
|---|---|---|---|
| 通用范式 | `src/r1task/core` | 子任务的数据结构、单项练习、成绩、达标门槛（最近 10 次成 8 次） | 不认识任何具体物品 |
| 场景包 | `src/r1task/packs` | 一个业务怎么拆成子任务、起始条件怎么查、做完怎么查连锁反应 | 不直接碰机械臂（经 `agent.tools`） |
| 编排 | `src/r1task/agent` | 整轮的状态图、选下一件、失败后重试 / 排到最后 / 放弃、录制 | 不含任何动作细节 |
| 物品流程 | `src/r1task/real/tidy_run.py` | 一件东西从定位到复看的全过程，决定用哪个技能、失败了换哪个办法 | 不写具体轨迹 |
| 技能 | `src/r1task/real/skills.py` | 规划一条完整的路并执行；每个技能只做一件事 | 不看图、不判成没成 |
| 感知 | `belief.py` `vlm.py` `judge.py` | 东西在哪、什么姿态、做成没有 | 不动机械臂（只请求「到某个位姿拍一张」） |
| 本体 | `motion.py` `link.py` `slow_move` | 运动学、轨迹、电机 | 不知道任务 |

## 2. 三条设计原则

**① 模型看，代码动。** 多模态模型只回答「画面里这件东西的两头在哪个像素、杯口中心在哪、这一步成没成」。
像素到台面坐标、逆解、碰撞、夹力全是确定性代码。模型的回答都带结构化约束（JSON schema），超时就退回规则。

**② 先规划完整再动，判断要有证据。**
- 技能分成 `plan_xxx`（只算）和 `xxx`（只执行）：任何一段解不出来就不动手，并说清卡在哪一步（`skills.WHY`）。
- 去夹、提起、转竖、换臂型，手和手里的东西都对「杯子 / 立着的东西 / 墙 / 台面」过一遍（`hand_hits`、`sweep_ok`）。
- 复看不只靠「看起来像」：进杯看「一头在不在杯口圈里」（像素），立住看「两个视角的视差」（几何）。证据和看图相反时按证据算。

**③ 不硬来，也不放弃。** 一件做不了先换办法（夹点后退 → 搬到空位重新摆 → 拨开），还不行排到最后等台面腾出来再试；
程序自己出错（异常）则整轮停下，不带着 bug 往下做。

## 3. 一轮整理的状态图

```mermaid
stateDiagram-v2
  [*] --> prepare
  prepare --> choose: 读工作流 · 开头扫一圈
  choose --> act: 还有没做的
  choose --> finish: 都过了一遍 / 人点了停
  act --> review
  review --> act: 重试（同一件，重新看）
  review --> choose: 成了 / 排到最后 / 放弃
  finish --> [*]: 收回 · 断力 · 写总结
```

`review` 的规则见 [workflow.zh.md § 失败之后](workflow.zh.md#4-失败之后)。图本身在 `src/r1task/agent/graph.py`，`scripts/py -m r1task.agent graph` 可以打印。

## 4. 进程和它们之间的文件

所有进程之间**只通过文件**交换数据（原地覆盖写，不 rename——有的机器上 rename 偶尔会把进程挂起几十秒，见 [hardware.zh.md](hardware.zh.md#链路)）。

```mermaid
flowchart LR
  SM["slow_move<br/>(C++，串口)"] -- "state/arm.json（每 100 ms）" --> PY
  PY["任务进程<br/>r1task.agent run"] -- "state/arm.cmd（FIFO）" --> SM
  CAM["cam_pub × 3<br/>wrist / scene / top"] -- "frames/*.jpg" --> PY
  CAM -- "frames/*.jpg" --> DASH
  PY -- "logs/agent.jsonl · state/world.json · state/agent_graph.json · state/ask.json" --> DASH["dashboard.server :8099"]
  DASH -- "state/ask.json（人的回答）· state/agent.stop" --> PY
  DASH -- "state/rec/<编号>/" --> REC[("录制")]
  LIVE["real.live<br/>(实时跟踪)"] -- "state/live.json" --> DASH
```

| 进程 | 怎么起 | 说明 |
|---|---|---|
| `slow_move` | `scripts/start_arm.sh`（任务会按需拉起） | **唯一**碰串口的进程。50 Hz 位置环；自己起来时是 kp 25 / kd 1.5，Python 客户端连上时由 `RealArm` 设成 kp 60 / kd 4.5（`link.py`）；指令：`j` 同起同停、`tb/tp/tg` 整条轨迹样条回放、`g` 夹爪 |
| `cam_pub` | `scripts/start_all.sh` | 每路相机一个，帧原地写 `frames/<名字>.jpg`（带帧尾校验） |
| `dashboard.server` | `scripts/start_all.sh` | 标准库 HTTP，只读文件 + 起任务子进程。录制也在这里（重启它会打断录制） |
| 任务进程 | 看板「开始整理」/ `scripts/py -m r1task.agent run` | 一轮一个进程；拿 `state/arm.lock`，同一时刻只有一个在动手 |
| `real.live` | `scripts/start_all.sh` | 夹爪张开时按颜色跟踪杯子，更新记忆地图；手臂通电静止满 3 分钟就收回断力，除非有整轮 / 单项练习的进程在，或者有进程拿着机械臂锁 |
| `seg_server` | `scripts/start_all.sh`（装了 `sam3` 才起） | SAM3 常驻。`settings.segment = sam3` 时用；默认（`vlm`）只在大模型接口出错时当退路 |

## 5. 数据

| 文件 | 内容 | 随仓库发布 |
|---|---|---|
| `config/workflow.json` | 顺序、每件的参数、全局设置；保存时校验，旧版留在 `state/workflow_history/`。每件的 `skill` 键会校验，但不用来选技能：用哪个技能由记忆地图里的 `inside`（在杯子里 → `into_cup`，否则竖到原位）加上这件的 `hang` / `upright` 参数决定 | ✓ |
| `config/wrist_camera.json` | 腕部相机内参、安装位（扫描自标定） | ✓ |
| `state/memory/stage1.json` | 记忆地图：每件东西的原位、谁插在谁里面 | 每个场地自己生成（[development.zh.md](development.zh.md)「记忆地图」）；示例在 `docs/examples/` |
| `state/memory/cup_features.json` | 两只杯子的颜色特征（边跑边学） | 运行时 |
| `state/memory/belief.json` · `cup_track.json` | 位置记忆的现状、本轮杯子近看的轨迹 | 运行时 |
| `state/tidy/log.jsonl` | 每件每次的结果（技能、评分、原因、谁判的） | 运行时 |
| `state/tidy/judge.jsonl` | 每次看图判断和几何判定的对照 | 运行时 |
| `state/trials/<包>/<子任务>.jsonl` | 单项练习成绩 | 运行时 |
| `state/rec/<编号>/` | 一轮的录制：三路画面 + 关节 + 世界模型 | 运行时 |
| `logs/agent.jsonl` | 思考链路（看板右栏） | 运行时 |

## 6. 取舍和边界

- **为什么不用端到端策略**：五件东西、一只腕部相机、没有示教数据集；确定性的规划 + 模型看图能在几天内调通，并且每次失败都能定位到具体一步。
- **为什么感知从分割模型换成大模型直接指**（2026-11-26）：分割 + 颜色规则在叠放、强光、台面有无关物品时反复认错；直接指在同一批画面上认物全对，
  端点和分割流程差的中位数 0.6 cm（试验见 [lessons.zh.md](lessons.zh.md)）。代价是每张图 12~15 s。
- **立 / 躺不靠看图**：俯拍下瓶头朝外躺着的瓶子和立着的一样，换模型也一样。用多视角视差 + 「立着的只会在原位」的规律。
- **场景知识放在哪**：现场和道具的几何（台面、墙、挡块、扫描位姿、杯子和物品尺寸、给模型的描述）在 `config/scene.json`；
  五件物品和两只杯子的名字、每类物品怎么处理还在代码里，见 [development.zh.md](development.zh.md#加一个新场景)。
- **没有做的**：力控（只有电流估的力矩，用来探台面）、抓取后的在手位姿估计、对不认识的物体的避障（靠不往那一侧放）。
