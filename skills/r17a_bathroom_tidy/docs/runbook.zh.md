# 操作手册（真机）

[English](runbook.md) | 中文

给要上手跑这套系统的人：怎么起、跑之前查什么、怎么跑、怎么录和出片、怎么停、出了问题先看哪。
原理见 [architecture.zh.md](architecture.zh.md) 和 [workflow.zh.md](workflow.zh.md)。命令都在技能目录下执行。

> **安全**：软件停止不是急停。跑的时候人在急停 / 电源开关旁边；手不要伸进工作区。先读仓库的 [docs/safety.zh.md](../../../docs/safety.zh.md)。
> 机械臂在 FOC 里不动也会发热（2026-11-25：通电约 50 分钟，肘关节到 67°C），不用就断力。
> 断力只在折叠位做：别的姿态断力，手臂会掉下来。

## 1. 起服务

看板页面怎么操作（带截图）见 [dashboard.zh.md](dashboard.zh.md)。

```bash
scripts/start_all.sh        # 已经在跑的不动；机器重启后要重新跑一次
```

| 起了什么 | 检查 |
|---|---|
| 腕部 / 全景 / 俯视 相机发布（`cam_pub`） | `ls -l frames/`：三个 jpg 的时间在走 |
| 看板 `http://127.0.0.1:8099/` | 画面都在动，右上角「在线」 |
| 实时跟踪（`real.live`） | 默认感知（`segment = vlm`）不依赖分割服务；装了 SAM3 时才会起分割服务 |

只有腕部相机是必需的；全景、俯视只用来录像，没接也能跑。
跑 `scripts/start_all.sh` 时腕部相机没接上的话，它的发布程序不会被起：插上之后再跑一次 `scripts/start_all.sh`（已经在跑的发布程序会自己重新接上）。

机械臂控制端 `slow_move` 不在这里起：任务开始时按需拉起，结束时断力退出。手动起停：`scripts/start_arm.sh`、`scripts/stop_arm.sh [--release]`。

环境变量（可以写在技能目录的 `.env` 里，模板 `.env.example`）：

| 变量 | 默认 | 用途 |
|---|---|---|
| `ANTHROPIC_API_KEY`，或 `ANTHROPIC_AUTH_TOKEN` + `ANTHROPIC_BASE_URL` | — | 看图 / 大模型直接指。**没有它感知跑不了** |
| `R1_VLM_MODEL` | `claude-opus-5-5` | 感知用的多模态模型 |
| `R1_JUDGE_MODEL` | `config/workflow.json` 的 `settings.judge_model`（随包的文件里没设），再是 `R1_VLM_MODEL`，再是 `claude-opus-5-5` | 只管每一步复看（`judge.verify`）用的模型 |
| `R1_AGENT_MODEL` | `claude-opus-5-5`（deepseek 后端：`deepseek-chat`，接口地址 `DEEPSEEK_BASE_URL`） | 「微调」和 `settings.agent.reason = llm` 背后的对话模型。`config/dsh/claude-model.cordis.yml` 里的模型名是它自己写的 |
| `DEEPSEEK_API_KEY` | — | 只有 `settings.agent.backend = deepseek` 或用 DSH 时要 |
| `R1_PY` | `.venv/bin/python`，否则 `python3` | 解释器 |
| `R1_SDK_DIR` | `./r1-7a_sdk` | 打过补丁的 SDK（里面有 `bin/slow_move`） |
| `R1_ARM_PORT` | `/dev/r1arm`（有的话），否则 `/dev/ttyUSB0` | 机械臂串口；`scripts/find_arm_port.sh <序列号>` 能按 USB 转接头的序列号找 |
| `R1_WRIST_CAM` | JR0002 的 by-id 路径 | 腕部相机设备 |
| `R1_PORT` | `8099` | 看板端口 |
| `R1_HOST` | `127.0.0.1` | 看板监听地址（同 `--host`）。`0.0.0.0` 时局域网里都能访问；它的 POST 接口不用鉴权就能起任务、改工作流，所以只在可信网络里这么开 |
| `R1_URDF` | `assets/r1_7a_dex1/r1_7a_dex1.urdf` | 只换规划器用的 URDF；看板画的始终是随包的 URDF 和网格 |
| `R1_SAM3` | 装了 `sam3` 包就起 | `1` 强制起分割服务，`0` 不起 |

看板起的任务继承看板进程的环境变量：改了模型接口的地址或密钥，要重启看板才生效。

## 2. 跑之前（每轮）

先跑 `scripts/py scripts/preflight.py`。它是只读的，逐行打印 ok / WARN / FAIL（Python 包、随包数据、工作流、控制端可执行文件、串口、ffmpeg、腕部相机的帧、看板、模型密钥、有没有别的任务在跑、机械臂状态和温度、电脑内存）；有任何一条 FAIL 退出码就是 1；加 `--model` 会真调一次模型。下面的表照样要查：它看不到台面。

| 查 | 怎么查 | 不满足会怎样 |
|---|---|---|
| 腕部相机在线 | 看板画面 / `frames/wrist.jpg` 的时间 | 跑不了。全景 / 俯视没有只是录不到 |
| 道具摆法 | 两只杯子**立着**在各自位置；洗面奶**封尾朝外**（盖子朝机械臂）；东西都在机械臂前方约 15~28 cm、离杯子最好 ≥ 5 cm | 洗面奶盖子朝外每次尝试都会被拒绝；贴着杯子能做但慢 |
| 后方的白色方台没挪过 | 位置在 `config/scene.json` 的 `blocks` | 挪了要重新量，否则碰撞检查不准 |
| 电机温度 < 60°C | 看板 URDF 卡 / `state/arm.json` | 不开始；跑到两件之间到了 60°C，这一轮就停下，收回并断力 |
| 没有别的任务在跑 | 看板 Agent 栏是「待命」 | 「机械臂正被占用」 |
| 录制期间不重启看板 | — | 录像断成两段（2026-11-26 发生过） |
| 电脑内存够（`free -g` 可用 > 10 G），没有别的重活在跑 | — | 控制循环被卡住，电机看门狗超时，整条臂掉出 FOC（2026-11-30 发生过） |

## 3. 跑

| 想做 | 怎么做 |
|---|---|
| 整轮 | 看板「开始整理」，或 `scripts/py -m r1task.agent run` |
| 只做几件 | `scripts/py -m r1task.agent run brush_black cleanser` |
| 中途停 | 看板「做完这件就停」（不会停在半空）。**紧急情况用急停** |
| 单项练习 | `scripts/trial.sh <子任务> [次数]`；子任务清单 `scripts/py -m r1task.core list` |
| 只看不动（检查感知） | `scripts/py -c "from r1task.agent import tools; print(tools.observe()); tools.park()"`（机械臂会抬起来转三个方向） |
| 收回并断力 | `scripts/py -c "from r1task.agent import tools; tools.park()"` |

控制端每次起来，夹爪先自己张到头回一次零（约 4 秒，手里有东西会掉），然后才开始扫描。

跑的时候看板右栏：

- **简化**页：在做哪件、哪一步、怎么做、预计成功率、上一件结果。
- **详细**页：每条判断和动作（带把握）。
- 弹出「需要你确认」：模型拿不准这一步成没成。**以现场看到的为准**点「成了 / 没成」；20 秒不点按几何判定。

一轮约 12 分钟。结束后机械臂自动收回断力。看板界面和思考链路是中文的。

## 4. 调参数

- 看板「流程」→ 直接改 JSON → 保存（会校验，不合法存不了；旧版在 `state/workflow_history/`）。下一轮生效。
- 「微调」：说一句话（「洗面奶先不做」「速度再快一点」），模型给出改动提案，点「采用」才落盘。
- 每个参数的含义：[skills.zh.md](skills.zh.md) 各技能的「参数」。安全范围：`src/r1task/real/workflow.py` 的 `validate` / `RANGES`。

## 5. 录制、回放、出片

| | |
|---|---|
| 自动录制 | 每次开始整理自动开一条（顶栏「自动录制」可关），存 `state/rec/<日期_时间>_episode_N_整理/` |
| 回放 | 顶栏「回放 ▾」选一条；进度栏可「收起」成底部小胶囊 |
| 改名 / 标结果 / 备注 | 回放列表每条后面的 ✎ |
| 删除 | 每条后面的 🗑（点两次确认）；顶部「批量清理」删失败的 / 不到 20 秒的。**画面和数据一起删，不能恢复** |
| 快速导出（双画面 + 倍速） | 回放栏「导出视频」，或 `scripts/py scripts/export_video.py <录制 id> --speed 2 --idle 6`（要 ffmpeg） |
| 对外成片 | 顶栏「🎬 拍摄」→ `/film`：选画面、亮度、高帧率录制、导出（`node scripts/demo_video.mjs … --style film`，要 node、google-chrome、ffmpeg） |

## 6. 停

```bash
scripts/py -c "from r1task.agent import tools; tools.park()"   # 收回折叠位 + 断力（正常收工）
scripts/stop_arm.sh --release                                  # 控制端直接断力退出：只在折叠位用
```

`scripts/stop_arm.sh` 不带 `--release` 也撑不住手臂：控制端退出前不发 mode 0，但它一退出，电机的指令看门狗就超时，电机自己退回 mode 0。不管用哪种方式停控制端，稍后都会断力，所以只在折叠位或手臂有支撑时停它。

手臂通电静止满 3 分钟，实时跟踪进程（`real.live`）会把它收回并断力，除非有整轮 / 单项练习的进程在，或者有进程拿着机械臂锁。只有 `real.live` 在跑时才有这个保护（它由 `scripts/start_all.sh` 起）。

## 7. 故障排查

| 现象 | 多半是 | 先做 |
|---|---|---|
| 看板打不开 / 画面不动 | 机器重启过，服务没起 | `scripts/start_all.sh` |
| 全景、俯视没画面，日志「没找到相机」 | USB 相机没枚举 | 重插 USB；发布程序会自己接上。两路对调了：`/film` 页点「全景⇄俯视」 |
| 腕部没画面 | `R1_WRIST_CAM` 指的设备不在 | 重插；`state/cam_wrist.log`。跑 `scripts/start_all.sh` 时它没接上的话，再跑一次 `scripts/start_all.sh` |
| 「机械臂正被占用」 | 上一轮的进程还在 | `pgrep -af "r1task.agent run"`；确认后结束它，再 `tools.park()` |
| 「关节反馈已 N s 没更新」/ 整条臂失力 | `slow_move` 退出了 | `tail state/arm.log`（末尾有退出码）；`scripts/start_arm.sh` |
| 跑到一半「关节反馈已 N s 没更新」，`state/arm.log` 里一串 `CRC Error` | 电脑卡住了（2026-11-30：别的程序把内存吃光，内核 OOM） | `journalctl -k \| grep -i oom`、`free -g`；跑的时候这台电脑别同时干重活 |
| 「关节 [..] 不在 FOC / 有故障」 | 电机看门狗超时锁存 | `scripts/stop_arm.sh --release` 后重起；还不行按 [hardware.zh.md](hardware.zh.md) 的恢复顺序 |
| 每件都「抓空」，腕部照片里两指一直张着 | 夹爪零位不对（电机断电重启后会变） | 看 `state/arm.json` 的 `gripper.zeroed`、`q`（张开应约 15.5）；正常流程每次起控制端会自动回零，见 [hardware.zh.md § 夹爪](hardware.zh.md#夹爪) |
| 「没到位：误差 […]」 | 手被东西顶住，或重力补偿不够 | 看 `state/skill/` 最新几张照片和录制；会自动重试一次 |
| 某件一直「没看到」 | 被压着、贴着底座、出了扫描范围 | 看 `state/tidy/wl_*.jpg`（每眼的原图）；它会被排到最后再找 |
| 某件一直「规划不出来：…」 | 原因就在冒号后面 | 「去夹时手会碰到杯子」= 贴得太近且没空位；「下探 / 提起的直线走不通」= 太靠近底座或太远 |
| 复看老是弹窗 | 模型拿不准 | 点一下；事后看 `state/tidy/judge.jsonl` 里它和几何判定谁对 |
| 「大模型看图没拿到结果」 | 网络 / 额度 / 环境变量 / 模型名在这个接口上不存在 | 查 `ANTHROPIC_*`、`R1_VLM_MODEL`；装了 SAM3 时那一眼会退回分割流程，没装则这一轮停下 |
| 「工作流中断：电机 […]°C，太热，歇一会儿再来」 | 这一轮开始时或两件之间有电机 ≥ 60°C；任务已经收回并断力 | 等降温再开始 |
| 电机过热拒动（72°C） | 连续通电太久 | 断力等降温。跑的中途自己歇（到 `settings.rest_temp_c` 就断力歇 `settings.rest_seconds`）只有把 `rest_temp_c` 设到 60 以下才会发生；随包的 62 永远不会触发 |
| 放得偏 | 见 [workflow.zh.md 已知局限](workflow.zh.md#已知局限) 第 3 条 | 调该物品的 `lead` / `side`（先用回放量，方法见 [development.zh.md](development.zh.md#怎么验证一个改动)） |

整轮每件都是同一种失败时，先查硬件和读数（夹爪、相机、控制端日志），再怀疑感知和规划。

日志都在哪：

| 文件 | 内容 |
|---|---|
| `state/agent_run.log` | 最近一轮由看板起的任务进程的输出（异常栈在这里）。前台跑的 `scripts/py -m r1task.agent run` 打在终端里 |
| `logs/agent.jsonl` | 思考链路 |
| `state/arm.log` | 控制端：每条指令、每秒关节角、退出码 |
| `state/cam_*.log` · `state/dashboard.log` | 相机发布、看板 |
| `state/tidy/` | 每眼原图 `wl_*.jpg`、每次尝试的结果 `log.jsonl`（每次尝试一行）、复看 `judge.jsonl` |
