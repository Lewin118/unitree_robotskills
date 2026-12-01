# R1-7a 洗漱台整理

[English](README.md) | 中文

Agent 的做法见 [SKILL.zh.md](SKILL.zh.md)。

用 R1-7a 机械臂、Dex1-1 夹爪和一只腕部 RGB 相机整理洗漱台。五件东西乱放在台面上（可以叠着放）：牙膏和两支牙刷放进各自的杯子，洗面奶和洗手液立回一排。

- **只靠腕部相机和位置记忆。** 感知和每一个判断都只用腕部相机。全景、俯视相机（如果有）只用来录像。
- **模型看，代码动。** 多模态模型在腕部画面上指出每件东西的两头和杯口，并判断每一步成没成。像素到台面坐标、逆解、碰撞检查、夹爪都是确定性代码。
- **工作流是数据，技能是代码。** 顺序和每件的参数都在 `config/workflow.json`（保存时校验，看板上能改）。用哪个技能由记忆地图（该进杯子的放进杯子，其余的竖到原位）和这件的 `hang` / `upright` 参数决定。每个技能先规划完整条路再动，并登记在技能目录里，带真机验证状态。
- **每一轮都能回放。** 看板实时显示相机画面、记忆地图和思考链路，自动录制每一轮，可以回放和导出视频。

这份技能是在一台真机、一张台面、一套道具上摸索出来的做法，供其他 Agent 和开发者参考。试过什么、哪里失败、为什么，都写在 [docs/lessons.zh.md](docs/lessons.zh.md)。

## 硬件

| 部件 | 说明 |
| --- | --- |
| 机械臂 | R1-7a，通过 USB 串口转接头接电脑 |
| 夹爪 | Dex1-1（电机挂在机械臂总线上） |
| 腕部相机 | 夹爪上的 USB RGB 相机（JR0002），用 640×480 MJPEG |
| 全景 / 俯视相机 | 可选，两个 1280×720 的 USB 相机，只用来录像。`auto:scene` / `auto:top` 只认 V4L 名字里带「UGREEN」的相机；别的相机要用明确的 `--source mjpeg:<设备>` 起 `cam_pub` |
| 场景 | 白色台面，机械臂底座夹在台面前沿；两只杯子（带把手的粉杯、薄荷绿杯）、牙膏、黑牙刷、米色牙刷、洗面奶软管、洗手液按压瓶。原位那一排在底座前方约 30 cm，乱放的东西在底座前方约 15~28 cm |
| 电脑 | Linux；相机发布要 `ffmpeg`；看板用浏览器打开（三维视图从 CDN 加载 three.js） |

## 开始之前

下面的命令都在本目录下执行。

**0. 前置条件。**

- Linux 软件包：`ffmpeg`（相机发布、视频导出）、`cmake` 和 C++ 编译器（编控制端）；可选 `node` 和 `google-chrome`（拍摄模式出片）。
- 权限：用户要在 `dialout` 组（串口）和 `video` 组（相机）里；加进去之后要重新登录。
- 机械臂串口：默认是 `/dev/r1arm`（有这个 udev 链接的话），否则 `/dev/ttyUSB0`。接了好几个 USB 串口转接头时设 `R1_ARM_PORT`（`scripts/find_arm_port.sh <转接头序列号>` 会打印出来）。

**1. 控制端。** 机械臂由 `slow_move` 驱动：官方 [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) 加上 `patches/` 里的补丁。它是唯一碰串口的进程：从 FIFO 读指令，以 50 Hz 把整条轨迹按样条回放，驱动夹爪电机，并把关节状态、温度、电压写进文件。补丁是对着 r1-7a_sdk 的提交 `92f32514c6a9089c580ddf331eeb26075fcc5609`（2026-11-11）做的。

```bash
git clone https://github.com/unitreerobotics/r1-7a_sdk.git && cd r1-7a_sdk
git checkout 92f3251             # 补丁对着的那个提交；上游更新后的版本可能要把补丁重新对一遍
git apply ../patches/r1-7a_sdk.patch
./build.sh x86 && cd ..          # 产物 r1-7a_sdk/bin/slow_move
```

**2. Python。** 一个环境跑全部（Python 3.10+；真机上用 3.12 验证）：

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
scripts/check.sh                 # 离线检查：不碰硬件、不调模型，约 15 s
```

`scripts/py` 用本技能的解释器、导入路径和工作目录跑 Python，例如 `scripts/py -m r1task.real.skill_catalog`（列出技能）。

**3. 模型接口。** 感知和复看通过 Anthropic Messages API 调多模态模型。把 `.env.example` 复制成 `.env`，填 `ANTHROPIC_API_KEY`（或 `ANTHROPIC_AUTH_TOKEN` 加 `ANTHROPIC_BASE_URL`）。默认模型 `claude-opus-5-5`，用 `R1_VLM_MODEL`（感知）和 `R1_JUDGE_MODEL`（只管每一步的复看；没设就跟 `R1_VLM_MODEL`）换；换模型后先回放一次录下来的扫描，再上真机。「微调」和 `settings.agent.reason = llm` 背后的对话模型是另一个：`R1_AGENT_MODEL`。

**4. 标定和场景数据。** 随包附带的是作者这一台的，当起点用：

| 文件 | 内容 | 能不能直接用 |
| --- | --- | --- |
| `config/wrist_camera.json`、`config/wrist_fingers_open.png` | 腕部相机内参和安装位修正；张开的手指在画面里占的区域 | 同型号相机、同样的支架可以先用；否则重标（[docs/hardware.zh.md](docs/hardware.zh.md)） |
| `state/memory/stage1.json` | 记忆地图：每件东西的原位、哪只杯子里放什么 | 随现场不同；按你的摆法重建或直接改（[docs/development.zh.md](docs/development.zh.md)） |
| `config/workflow.json` | 顺序、每件的参数、全局设置。用哪个技能不在这里选：由记忆地图（在不在杯子里）和这件的 `hang` / `upright` 参数决定 | 按这套道具调的；保存时校验安全范围 |
| `config/scene.json` | 台面高度、墙、物品后面的方台、扫描位姿、杯子和物品的尺寸、给模型的物品描述 | 随现场不同；按你的台面和道具重新量（[docs/development.zh.md](docs/development.zh.md)） |

**5. 跑前自检。** `scripts/py scripts/preflight.py` 是只读的：什么都不动，也不打开串口。它逐行打印 ok / WARN / FAIL，查的是：Python 包、随包数据、工作流合不合法、控制端可执行文件（是不是打了补丁编的）、串口（在不在、有没有权限）、ffmpeg、腕部相机的帧、看板（打不打得开、是不是从本目录起的、有没有模型密钥）、模型密钥、有没有别的任务在跑、机械臂状态（温度、夹爪回没回零）、电脑内存。有任何一条 FAIL 退出码就是 1。加 `--model` 会真调一次模型。

## 运行

第一次跑之前先读 [docs/runbook.zh.md](docs/runbook.zh.md)：跑前检查、怎么停、故障排查。

```bash
scripts/start_all.sh                                   # 相机发布 + 看板 http://127.0.0.1:8099/
scripts/py -m r1task.agent run                         # 整轮（或在看板上点「开始整理」）
scripts/py -m r1task.agent run brush_black cleanser    # 只做这两件
scripts/trial.sh toothpaste_in 3                       # 单项练习三次
scripts/py -c "from r1task.agent import tools; tools.park()"   # 收回折叠位并断力
```

一轮是 prepare → choose → act → review → finish：开头扫一圈，然后每件 定位 → 规划整条路 → 执行技能 → 复看，带重试、排到最后、放弃的规则。任务会按需拉起控制端、给夹爪回零、自动录制，结束时收回并断力。控制端起来之后，任务做的第一件事是把夹爪张到头回零，手指里夹着的东西会掉。见 [docs/workflow.zh.md](docs/workflow.zh.md)。

看板界面、思考链路和技能返回的失败原因是中文的。

## 作为技能使用

把这个目录作为技能交给 Agent，入口是 [SKILL.zh.md](SKILL.zh.md)。Agent 检查环境、起服务、跑并盯着一轮整理、按文档里的规则处理失败，最后带证据汇报结果。也可以一件一件地调工具：

- **MCP 服务**：`scripts/py -m r1task.agent mcp`（stdio）或 `--http 8765`，提供 `observe`、`world`、`tidy_item`、`run_workflow`、`cups_home`、`park`、`get_workflow`、`update_workflow`、`ask_human`。会动机械臂的工具共用一把锁。
- **DeepSeek-Harness**：`scripts/dsh.sh web` 挂上同一组工具（配置在 `config/dsh/`）。没有 `DEEPSEEK_API_KEY` 时要有 `ANTHROPIC_AUTH_TOKEN` 和 `ANTHROPIC_BASE_URL`；只有 `ANTHROPIC_API_KEY` 不行，它不会被传过去。

## 目录

| 路径 | 内容 |
| --- | --- |
| [SKILL.md](SKILL.md)、[SKILL.zh.md](SKILL.zh.md) | Agent 的做法：检查、运行、每种失败怎么办、规则、汇报 |
| [docs/](docs/) | 见下表 |
| `config/` | `workflow.json`、`scene.json`（现场和道具的几何）、腕部和全景相机标定、DSH 配置 |
| `state/memory/` | 随包的记忆地图和杯子颜色特征；`state/` 下其余都是运行时产物 |
| `assets/r1_7a_dex1/` | URDF 和网格：按 SDK 关节约定的 R1-7a + Dex1-1 + 腕部相机 |
| `patches/r1-7a_sdk.patch` | 在官方 SDK 上加的控制端 `slow_move` |
| `scripts/` | `start_all.sh`、`start_arm.sh`、`stop_arm.sh`、`trial.sh`、`teach.sh`、`check.sh`、`preflight.py`（只读的跑前自检）、`py`、`dsh.sh`、视频导出、`offline/` 回放工具 |
| `tests/` | 离线回归测试（不碰硬件、不调模型） |
| `src/r1task/core/`、`src/r1task/packs/` | 通用的子任务和单项练习框架；洗漱台场景包 |
| `src/r1task/agent/` | 整轮的 LangGraph 图、带机械臂锁的机器人工具、自动录制、工作流微调、MCP 服务 |
| `src/r1task/real/` | 真机代码：`link.py`（机械臂接口）、`motion.py`（逆解、直线、外形点）、`skills.py` 和 `skill_catalog.py`、`belief.py` 和 `vlm.py`（感知）、`judge.py`（复看）、`tidy_run.py`（一件物品的完整流程）、`workflow.py`、`world.py` |
| `src/r1task/common/` | URDF 运动学；可选的 SAM3 分割 |
| `src/dashboard/` | 看板服务（只用标准库）和页面、相机发布、录制 |

| 文档 | 内容 |
| --- | --- |
| [docs/architecture.zh.md](docs/architecture.zh.md) | 分层、数据流、进程和文件、设计取舍 |
| [docs/workflow.zh.md](docs/workflow.zh.md) | 一轮从头到尾：每件物品的决策阶梯、门槛、重试规则、已知局限 |
| [docs/skills.zh.md](docs/skills.zh.md) | 技能目录（由代码生成）：前置条件、参数、失败原因、验证状态 |
| [docs/runbook.zh.md](docs/runbook.zh.md) | 起服务、跑前检查、运行、录制和出片、停机、故障排查 |
| [docs/development.zh.md](docs/development.zh.md) | 环境、检查、怎么验证一个改动、加技能 / 加场景、SDK 补丁 |
| [docs/hardware.zh.md](docs/hardware.zh.md) | 控制链路、夹爪、相机标定、坐标、可达性、温度、故障恢复 |
| [docs/lessons.zh.md](docs/lessons.zh.md) | 真机上试过什么、哪里失败、为什么 |

每份文档都有英文版（不带 `.zh`）。

## 结果和局限

在作者这台机器人上用 `claude-opus-5-5` 测的；每轮五件，随意乱放、可以叠着。

| 日期 | 轮数 | 结果 |
| --- | --- | --- |
| 2026-11-26 | 8 轮 | 5 轮记为 5/5；另有 2 轮五件都放好了，但被当时的单视角复看误判（后来换成了像素证据和两视角视差）；1 轮 4/5 |
| 2026-11-30 | 断电重启后 1 轮 | 5/5，每件都是一次成，用时 673 s |

一轮约 12 分钟，其中相当一部分是每张图等模型的 12~15 s。每个技能在真机上验证到哪一步见 [docs/skills.zh.md](docs/skills.zh.md)。

主要局限（完整清单见 [docs/workflow.zh.md](docs/workflow.zh.md#已知局限)）：

- 洗面奶盖子朝外躺着时每次尝试都会被拒绝（跑之前请用户把它转成封尾朝外）：调头的技能写了，真机没验证过。
- 黑牙刷被牙膏压着时的抓取最不稳（7/9）。
- 落点精度约 1~2 cm：没有在手位姿估计，只有每件物品固定的补偿。
- 没让模型认的东西（绿植、别的瓶子）不进避障清单。
- 只在一张台面、一套道具上验证过。现场和道具的几何在配置文件里；每类物品怎么处理还在代码里。

## 安全

- 这些脚本会驱动真机。先读仓库的 [docs/safety.zh.md](../../docs/safety.zh.md)，清空工作区，现场有人，硬件急停触手可及。看板上的停止按钮只是「做完这件就停」，不是急停。
- 看板默认只监听 `127.0.0.1`；用 `--host` / `R1_HOST=0.0.0.0` 时局域网里都能访问，而它的 POST 接口不用鉴权就能起任务、改工作流，所以只在可信网络里这么开。
- 断力后手臂会掉下来，除非它在折叠位。`tools.park()` 会先收回再断力。不管用哪种方式停控制端，稍后都会断力：`scripts/stop_arm.sh` 不带 `--release` 时控制端退出前不发 mode 0，但它一退出，电机的指令看门狗就超时，电机自己退回 mode 0。所以带不带 `--release`，都只在手臂已折叠或有支撑时停它。
- 电机撑着不动也会发热。`real.live` 在跑的时候（由 `scripts/start_all.sh` 起），手臂通电静止满 3 分钟它就把手臂收回并断力，除非有整轮 / 单项练习的进程在，或者有进程拿着机械臂锁。每件开始前都查一次温度：≥ 60°C 不开始新一轮；跑到两件之间到了 60°C，这一轮就停下，收回并断力。到 72°C 拒动。
- 每个技能动之前都会规划整条路，并把手、手臂和手里的东西对台面、墙、杯子和立着的东西过一遍；但没有任何东西能检测人或不认识的物体。
- 跑的时候电脑别同时干重活：控制循环一卡，电机看门狗超时，手臂就失力。
