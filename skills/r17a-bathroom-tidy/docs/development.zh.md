# 开发约定

[English](development.md) | 中文

怎么搭环境、提交前查什么、怎么验证一个改动、怎么加技能和场景。背景见 [architecture.zh.md](architecture.zh.md)。

本文的命令都在技能目录（`skills/r17a-bathroom-tidy/`）下执行。

## 环境

### 前置条件

- 系统包：`ffmpeg`（相机发布、视频导出）、`cmake` 和 C++ 编译器（编译控制端）；可选 `node`、`google-chrome`（导出成片）。
- 权限：用户要在 `dialout` 组（串口）和 `video` 组（相机）里，加完重新登录。
- 机械臂串口：有 `/dev/r1arm` 这个 udev 链接就用它，否则 `/dev/ttyUSB0`；接了多个 USB 串口转接头时设 `R1_ARM_PORT`（`scripts/find_arm_port.sh <转接头序列号>` 能找出来）。
- 录像相机：`auto:scene` / `auto:top` 只认 V4L 名字里带 "UGREEN" 的相机，别的相机给 `cam_pub` 指定 `--source mjpeg:<设备>`。

### Python

一个解释器跑全部：任务进程、看板、相机发布、检查脚本。在 Python 3.12 上验证过，语法兼容 3.10。

```bash
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

`scripts/` 下的脚本都先读 `scripts/env.sh`：解释器取 `R1_PY`，没设就用 `.venv/bin/python`，再没有就用 `python3`；
`PYTHONPATH` 指到 `src/`；工作目录切到技能目录（代码里有按工作目录写的相对路径，如 `state/...`）。
所以跑任何模块都用 `scripts/py`：

```bash
scripts/py -m r1task.real.skill_catalog  # 列出技能；等价于 cd 到技能目录、PYTHONPATH=src、用 R1_PY 跑
```

可选的分割模型（SAM3）：只有三种情况要它——`settings.segment = sam3`、重新扫描建记忆地图（`pipeline remember`）、
以及大模型接口出错时那一眼的退路。要另装 `torch` 和 `sam3` 包，权重（`sam3.pt`、`bpe_simple_vocab_16e6.txt.gz`）放在 `R1_SAM3_DIR`
（默认 `~/.cache/r1task/sam3`）。默认流程（`segment = vlm`）不需要它；没装时大模型接口出错会让这一轮直接停下。

### 控制端（C++）

机械臂由 `slow_move` 驱动，它是在官方 [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) 上打补丁得到的：

```bash
git clone https://github.com/unitreerobotics/r1-7a_sdk.git && cd r1-7a_sdk
git checkout 92f3251                          # 补丁对着的那个提交；上游更新后的版本可能要把补丁重新对一遍
git apply ../patches/r1-7a_sdk.patch          # 加 slow_move、夹爪通道（含零位偏移）、温度 / 电压上报、轨迹回放
./build.sh x86                                # 产物 bin/slow_move
```

补丁是对着 r1-7a_sdk 的提交 `92f32514c6a9089c580ddf331eeb26075fcc5609`（2026-11-11）做的。
`r1-7a_sdk/` 不入本仓库（放在别处就设 `R1_SDK_DIR`）；在它里面改了代码要重新生成补丁，见下「SDK 补丁」。

### 模型接口

看图（感知、复看）走 Anthropic Messages API：`ANTHROPIC_API_KEY`，或者 `ANTHROPIC_AUTH_TOKEN` + `ANTHROPIC_BASE_URL`。
可以写在技能目录的 `.env` 里（模板 `.env.example`，不入库）。模型名默认 `claude-opus-5-5`，用 `R1_VLM_MODEL`（感知）换。每一步的复看（`judge.verify`）先用 `R1_JUDGE_MODEL`，再是 `config/workflow.json` 的 `settings.judge_model`（随包的文件里没设），再是 `R1_VLM_MODEL`。
「微调」和 `settings.agent.reason = llm` 背后的对话模型是另一个：`R1_AGENT_MODEL`，默认 `claude-opus-5-5`（deepseek 后端：`deepseek-chat`，接口地址 `DEEPSEEK_BASE_URL`；`src/r1task/agent/llm.py`）。
换模型后先离线对一遍（`scripts/offline/replay_vlm.py`），再上真机。

### 随包的标定和场景数据

作者这一台的值，换设备时当起点：

| 文件 | 内容 | 你的设备 |
|---|---|---|
| `config/scene.json` | 台面高度、墙、挡块、扫描位姿、杯子和物品尺寸、给模型的物品描述 | 重新量（见 [new-site.zh.md](new-site.zh.md)） |
| `config/workflow.json` | 顺序、每件的参数、全局设置 | 按这套道具调的；保存时校验 |
| `config/wrist_camera.json`、`config/wrist_fingers_open.png` | 腕部相机内参和安装位；张开的手指在画面里占的区域 | 同型号相机、同样支架可以直接用，否则重标（[hardware.zh.md](hardware.zh.md)） |

### 记忆地图（每个场地自己生成）

`state/memory/` 里有两个文件在你自己的机器上生成，不在仓库里：

| 文件 | 是什么 | 怎么来 |
|---|---|---|
| `stage1.json` | **记忆地图**：每件东西该放在哪、哪件插在哪只杯子里，也就是「整理好是什么样」。每轮整理都读它来决定放回哪（看板地图上的虚线圈） | 每换一次摆法做一次，见下面。整理时只读不改 |
| `cup_features.json` | 两只杯子的颜色范围，实时跟踪用 | 运行中自动学；没学到之前用写死的颜色范围。换了灯光或杯子可以删掉重学 |

东西**现在**在哪不存在这里：每轮开始前都会重新扫一圈，每件做完也会再看。

摆法变了（新场地、东西换了位置、换了杯子）就要在第一轮之前重建记忆地图：

- **扫描**（推荐）：把每件东西摆到原位，人离开，跑 `scripts/py -m r1task.real.pipeline remember`。机械臂从 17 个位姿看一遍（约 3 分钟），写出 `state/memory/stage1.json`；旧的留作 `stage1_before_<时间>.json`。需要 SAM3（见上面「Python」）。
- **手写**（没有 SAM3 时）：先 `mkdir -p state/memory`，再把 [docs/examples/stage1.example.json](examples/stage1.example.json)（作者那张台面的记忆地图）复制成 `state/memory/stage1.json`，逐件改 `base_xy`（底面中心，base_link 坐标，米）、`z_top`（顶端高度）、`inside`（插在哪只杯子里，没有就是 `null`）。其余字段是扫描的细节，可以不动。

没有记忆地图时，`preflight.py` 会报 FAIL；开始整理会在机械臂动之前停下，并提示怎么生成。

### 多场地（`sites/`）

每个场地一个配置目录 `sites/<名字>/`（现场几何、工作流、相机标定），靠环境变量切换，不改代码、不复制文件：

```bash
scripts/py scripts/site.py new lab2      # 把当前配置复制到 sites/lab2/
eval "$(scripts/py scripts/site.py use lab2)"   # 当前 shell 用 R1_SCENE / R1_WORKFLOW / R1_MEMORY（也可以写进 .env）
scripts/py scripts/site.py list          # 现在用哪个，哪些建了记忆地图
scripts/py scripts/site.py save lab2     # 把当前工作流存回这个场地
```

每个场地的记忆地图在 `state/memory/sites/<名字>.json`，各跑一次 `pipeline remember` 生成。换一张台面的完整步骤见 [new-site.zh.md](new-site.zh.md)。

### 目录

| 路径 | 内容 |
|---|---|
| `src/r1task/core/`、`src/r1task/packs/` | 通用的子任务和单项练习框架；洗漱台场景包 |
| `src/r1task/agent/` | 整轮的 LangGraph 图、带机械臂锁的机器人工具、自动录制、工作流微调、MCP 服务 |
| `src/r1task/real/` | 真机代码：`link.py`（机械臂）、`motion.py`（逆解、外形点）、`skills.py` + `skill_catalog.py`、`belief.py` + `vlm.py`（感知）、`judge.py`（复看）、`tidy_run.py`（一件的完整流程）、`scene.py`、`workflow.py` |
| `src/r1task/common/` | URDF 运动学；可选的 SAM3 分割 |
| `src/dashboard/` | 看板服务（只用标准库）和页面、相机发布、录制 |
| `scripts/` | `start_all.sh`、`start_arm.sh`、`stop_arm.sh`、`preflight.py`、`check.sh`、`trial.sh`、`teach.sh`、`py`、`dsh.sh`、视频导出、`offline/` 回放工具 |
| `assets/r1_7a_dex1/`、`patches/` | URDF 和网格；r1-7a_sdk 的控制端补丁 |
| `tests/` | 离线回归测试 |

## 提交前

```bash
scripts/check.sh       # 约 15 s，不碰硬件、不调模型
```

它做五件事，任何一件不过都不要提交：

1. 所有 Python 文件能编译。
2. **技能目录**和代码、`docs/skills.md` / `docs/skills.zh.md` 对得上（`skills.py` 里每个公开函数都登记了；中英文条目一致；两份文档是最新生成的）。
3. `config/workflow.json` 合法（每个参数在安全范围内）。
4. 离线测试 `tests/`：轨迹时间参数化、碰撞检查、**规划回归**（真机上出过事的位置）、立躺 / 进杯判定、失败后的重试规则、场景包。
5. shell 脚本语法对。

改了 `skill_catalog.py` 或 `skill_catalog_en.py` 之后：`scripts/py -m r1task.real.skill_catalog --write` 重新生成两份技能文档。

## 怎么验证一个改动

真机时间贵，而且一次改几处就分不清是谁的功劳、谁的锅（2026-11-25 晚上连着三轮越改越差就是这么来的）。顺序：

| 步 | 做什么 | 工具 |
|---|---|---|
| 1 | **离线复现**：用出事那一轮的录制，把当时的画面 / 位置喂给改过的代码 | 见下表 |
| 2 | **加一条回归**：把这个位置写进 `tests/test_offline.py`（规划类），或把回放命令和结论记进 [lessons.zh.md](lessons.zh.md) | — |
| 3 | `scripts/check.sh` | — |
| 4 | **真机只看不动**：改的是感知 → `tools.observe()` 扫一圈看结果 | [runbook.zh.md](runbook.zh.md) |
| 5 | **真机单项**：`scripts/trial.sh <子任务> 1`，一次只验一个改动 | — |
| 6 | **整轮**；结果（成 / 没成 / 为什么）更新到技能目录的 `evidence`，教训写进 [lessons.zh.md](lessons.zh.md) | — |

回放工具（`scripts/offline/`，都不动机械臂，用 `scripts/py` 跑）：

| 脚本 | 回答什么问题 |
|---|---|
| `replay_vlm.py <t0> <t1> [第几条录制]` | 这次扫描的三张图，按现在的感知代码会看到什么（每眼的端点、杯子拟合、立躺判定） |
| `replay_stand_check.py <录制> <t0> <t1>` | 这段录像里洗面奶按两视角视差算是立是躺 |
| `landing.py [录制…]` | 洗面奶 / 洗手液实际落在夹点前面、侧面多远（调 `lead` / `side` 用） |
| `dry_plan.py` | 按最近一次扫描，每件现在能不能规划出整条路、卡在哪 |
| `seq.py [关键词]` | 把最近一条录制里某一步的全景画面拼成一张图 |

量东西时注意：**同一个量前后要用同一种量法**。2026-11-26 第一次估「洗手液落点偏远 4 cm」时量法和目标点都取错了，
补偿过头，下一轮反而偏近 4 cm。

## 加一个新技能

完整步骤在 [skills.zh.md § 写一个新技能](skills.zh.md#写一个新技能)。要点：

- `plan_xxx(P, …) -> dict | None` 只算不动；`xxx(arm, P, plan, …) -> {"ok", "why"}` 只执行。
- 规划里把手和手里的东西对障碍过一遍（`hand_hits`、`sweep_ok`）；规划不出来时让人看得懂卡在哪（往 `skills.WHY` 里记）。
- 执行里每次合拢 / 提起之后查夹口（`arm.gap < EMPTY_GAP` = 掉了），掉了就停，不要空着手把后面的动作做完。
- `why` 要能归进 `skill_catalog.FAIL_CLASS`；登记进 `CATALOG`（中文）和 `skill_catalog_en.EN`（英文），`status` 从 `untested` 开始，真机做成了再改。
- 新参数要进 `tidy_run.configure` 的白名单和 `workflow.RANGES`（给安全范围）。

技能返回的 `why`、思考链路里的话都是中文，而且**有代码按这些字匹配**（`skill_catalog.FAIL_CLASS`、`agent.graph` 的 `NO_RETRY` / `LATER`）。
改措辞之前先搜一下谁在用它。

## 加一个新场景

通用层（`core`）和编排层（`agent`）不用动。要做的：

1. `src/r1task/packs/<名字>.py`：导出 `PACK = Pack(name=…, title=…, observe=…)`，为每个子任务写 `setup`（人怎么摆）、`check`（起始条件）、
   `run`、`guard`（做完别的东西坏没坏）。看板顶栏的任务下拉会自动列出它（`/api/packs`）。
2. 物品：`config/scene.json`（尺寸、给大模型的描述）、`src/r1task/real/items.py`（抓法默认值、分割提示词）、`config/workflow.json` 的 `items`（参数）。每件的 `skill` 键会校验，但不用来选技能：用哪个技能由记忆地图里的 `inside`（在杯子里 → `into_cup`，否则竖到原位）加上这件的 `hang` / `upright` 参数决定（`tidy_run.do_item`）。
3. 记忆地图 `state/memory/stage1.json`：按新摆法扫描或手写生成，见上面「记忆地图」；换一张台面的完整清单见 [new-site.zh.md](new-site.zh.md)。
4. 现场和道具的几何 `config/scene.json`（base_link 坐标，米 / 弧度；`scripts/py -m r1task.real.scene` 校验）。换台面、换杯子、换同类道具只改这份文件：

   | 键 | 是什么 |
   |---|---|
   | `table_z` | 台面在 base_link 下的高度（指尖轻触量的） |
   | `walls`、`blocks` | 一面侧墙（`y_min`）、后墙（`x_min`）；物品后面的挡块（半平面 `normal · p ≥ offset`，只管 `height` 以下） |
   | `scan` | 扫描位姿 `sweep`（左中右）和 `near`（低头看底座跟前），按这张台面的深度定的 |
   | `cups.<杯子>` | 给模型的描述、杯口半径 `r_top`、底半径 `r_base`、杯口高 `rim_z`、避障用的半径、外形尺寸 |
   | `items.<物品>` | 给模型的描述、外形尺寸 `h` / `w` / `t` |
   | `align_to` | 立着放的东西按哪只杯子对齐 |

   还在代码里的：五件物品和两只杯子的**名字**，以及按名字写的处理方式（牙刷 / 牙膏进杯、洗面奶和洗手液的立躺判定和朝向、`belief.decide_pose` 里「立着的只会在原位 7 cm 以内」）。
   换成另一类物品要改 `tidy_run.do_item`、`belief.py` 里对应的分支。

5. 相机：`config/wrist_camera.json` 是作者这台的内参和安装位；换了相机或支架要重标（`r1task.real.calibrate`，见 [hardware.zh.md](hardware.zh.md)）。

## SDK 补丁

`slow_move` 的源码在 `r1-7a_sdk/src/slow_move.cpp`。改了之后：

```bash
cd r1-7a_sdk && (cd build && make slow_move)
git diff origin/main -- . ':!bin' ':!build' > ../patches/r1-7a_sdk.patch     # 相对上游的全部改动（含没提交的）
```

并验证补丁能打在干净的上游上：

```bash
rm -rf /tmp/sdk_up && mkdir /tmp/sdk_up && git -C r1-7a_sdk archive origin/main | tar -x -C /tmp/sdk_up
(cd /tmp/sdk_up && git apply --check "$OLDPWD/patches/r1-7a_sdk.patch") && echo ok
```

## 踩过的坑

- **不要在高频路径里 rename 文件**：有的机器上 rename 偶尔会把发起它的进程挂起几十秒，
  控制循环一停电机看门狗就超时。状态文件、相机帧都是原地覆盖写（首尾序号 / 帧尾校验防撕裂）。
- **串口只能一个进程用**：只有 `slow_move` 碰串口，别的进程读 `state/arm.json`、写 `state/arm.cmd`。
- **后台进程用 `nohup setsid` 起**；`pkill -f` 的模式别带自己命令行里出现的词。
- **录制在看板进程里**：改了 `src/dashboard/` 要重启看板才生效，但别在有人录制时重启。
- **看板起的任务继承看板进程的环境变量**（模型接口的地址和密钥）：改了环境变量要重启看板。

更多硬件细节（夹爪读数和回零、标定、可达性表、电机超时恢复）见 [hardware.zh.md](hardware.zh.md)。
