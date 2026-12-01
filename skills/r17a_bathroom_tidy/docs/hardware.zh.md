# 硬件参考：R1-7a + Dex1-1 + 腕部相机

[English](hardware.md) | 中文

链路、夹爪、相机标定、坐标和可达性的实测数据，都是在作者这一台设备上量的：当起点用，换了设备要重新量。
流程见 [workflow.zh.md](workflow.zh.md)，操作见 [runbook.zh.md](runbook.zh.md)。

## 设备

| 部件 | 型号 / 说明 |
|---|---|
| 机械臂 | R1-7a，七个关节，串口（USB 转 RS485）接电脑，官方 [r1-7a_sdk](https://github.com/unitreerobotics/r1-7a_sdk) |
| 夹爪 | Dex1-1，两指平行，夹口 0~80 mm；电机挂在机械臂总线上（7 号） |
| 腕部相机 | 夹爪上方的 USB RGB 相机（JR0002），用 640×480 MJPEG |
| 全景 / 俯视相机（可选） | 两个 USB 相机（1280×720），只用来录像和出片，不参与感知和判断。`auto:scene` / `auto:top` 只认 V4L 名字里带「UGREEN」的相机（`src/dashboard/cam_pub.py`）；别的相机要用明确的 `--source mjpeg:<设备>` 起 `cam_pub` |
| 台面 | 白色台面；机械臂底座用夹具固定在台面前沿，物品在底座前方 15~35 cm |

## 链路

| 部件 | 怎么起 | 说明 |
|---|---|---|
| 机械臂 + 夹爪 | `scripts/start_arm.sh` / `scripts/stop_arm.sh [--release]` | `slow_move -i`，唯一碰串口的进程；指令走 FIFO `state/arm.cmd`，反馈原地写 `state/arm.json`。不带 `--release` 时控制端退出前不发 mode 0，但它一退出，电机的指令看门狗就超时，电机自己退回 mode 0：不管用哪种方式停控制端，稍后都会断力，所以只在折叠位或手臂有支撑时停它 |
| 腕部相机 | `scripts/start_all.sh`（`dashboard.cam_pub --name wrist --source mjpeg:<设备>`） | 帧原地写 `frames/wrist.jpg`（带帧尾校验，读用 `dashboard.frame_io.read_frame`） |
| 看板 | `scripts/start_all.sh`（`dashboard.server --mode real`） | 只读状态文件和帧 |

两条硬规则：

1. **不要在控制循环 / 高频路径里 rename 文件。** 有的机器上 rename 偶尔会把发起它的进程挂起几十秒（取决于系统上的文件监控配置）。`slow_move` 的循环当时就卡在写状态文件的 rename 上，电机看门狗超时，整条臂失力（2026-11-20 上午出现 4 次）。
   现在状态文件由独立线程 `pwrite` 原地覆盖（首尾序号 `n` / `n2` 防撕裂），相机帧也原地写 + CRC 帧尾。
2. **串口只能一个进程用。** 两个进程同时读一个 tty 会互相抢字节：CRC 错包、FOC 握手失败。探测别的电机 ID 用 SDK 的 `bin/probe_ids`，要先停 `slow_move`。

## 控制端 slow_move

在官方 SDK 上打 `patches/r1-7a_sdk.patch` 得到（怎么编见 [development.zh.md](development.zh.md#控制端c)）。

- 50 Hz 位置环。`slow_move` 自己起来时是 kp 25 / kd 1.5；Python 客户端连上时由 `RealArm` 设成 kp 60 / kd 4.5（`link.py`）。kp 25 时 J2 被约 1 Nm 的静摩擦卡出 0.04~0.05 rad 的误差；kd 1.5 时关节匀速转动有一个频率跟转速成正比的速度波动
  （约 101 Hz·每 rad/s，能听到异响），加到 4.5 压掉约四成，再往上收益很小。
- 指令（写进 FIFO，一行一条）：`j <q1..q7> [tau1..tau7]` 七关节同起同停（可带重力前馈）；`tb / tp / tg` 上传整条轨迹，控制端按样条回放；
  `v <速度>`、`k <kp>`、`kd <kd>`；`g <位置|off>`、`go <零位偏移>`、`gk`、`gv`、`gl`、`gc` 夹爪；`teach on|off` 示教；`trace on` 记 50 Hz 的跟踪数据；`r` / `q` 松开退出 / 锁位退出（`q` 之后电机的指令看门狗一超时，电机还是会退回 mode 0）。
- 状态文件 `state/arm.json`：每个关节的 `q / dq / tau / mode / timeout / err / temp / temp_w / volt`，夹爪的 `q / tau / on / cmd / target / zero / zeroed`。
- Python 侧 `src/r1task/real/link.py` 的 `RealArm`：`move(q)`（同起同停 + 重力前馈 + 自适应修正量）、`follow(路径)`（`plan_timing` 做时间参数化后整条上传：
  限速、限加速度、拐角提前减速、首尾静止）、`shot()`、夹爪接口、温度看护（驱动 ≥ 72°C 拒动）。

## 夹爪

- 就是机械臂总线上的 **7 号电机**（法兰口直通 RS485），`probe_ids` 探到的；8..14 没有设备。
- 读数：**5.40 合拢，15.80 张到头**（低力矩爬到两端堵转量的），对应夹口 0 .. 80 mm，按线性算，到位误差约 1 mm。
- **电机断电重启后零位会变**（2026-11-30：两端变成 −6.98 / 3.40，行程 10.38 没变）。所以上面两个数是「回零之后」的读数：
  控制端每次起来，`pipeline.ensure_arm` 先调 `RealArm.home_gripper()` —— 张到头堵转（先快后慢，约 4 s），把那里定成 15.80，
  偏移用 `go` 指令交给 `slow_move`；之后状态文件里的 `q` / `cmd` / `target` 和 `g` 指令的目标都是回零后的数（看板、录制、示教都不用改）。
  状态里 `gripper.zeroed = false` 表示这次起来还没回零；`RealArm.grip()` / `.gap` 遇到会自己先回零。
  没回零时的样子：程序让它张到 15.5、合到 4.9，它顶在张开限位上一动不动，每件都报「抓空」，腕部照片里两指始终张着。
- 下发位置最多超前实测 `gl`，堵转力矩封顶 = kp × 超前量。Python：`RealArm.grip(gap)` / `grasp()` / `squeeze(force)` / `open()` / `gap`。
- 夹力（电机读数的单位）：空载运行摩擦 0.06，起动要 0.15~0.2。**软管用 0.5 上下**（1.2 把洗面奶捏出了折痕）；每件的值在 `config/workflow.json`（现在是 0.5~0.6）。
- 扁的东西要让两指的开合方向垂直于扁平面：横着夹扁平的封尾会把它拧约 90°。
- 夹点要落在**指垫中部**（TCP）；目标在指尖前缘时一合拢就被挤出去。
- 头比颈宽的东西（泵头瓶）松开后先水平后撤再抬，否则两指会把它兜起来带走。

## 腕部相机标定

`config/wrist_camera.json`：内参、畸变、安装位修正。用扫描自标定得到（`scripts/py -m r1task.real.scan <目录>` 拍一组，再 `-m r1task.real.calibrate <目录>`）：
17 个视角 = 三档高度 × 三个方位 + 8 个只转腕 / 转底座的视角。只转腕的视角是把焦距和俯仰分开的关键。
`r1task.real.scan` 要求控制端已经起好（`scripts/start_arm.sh`），结束时停在折叠位、还通着力：之后要收回断力（park），或者跑 `scripts/stop_arm.sh --release`。

作者这台的结果：**f = 316 px，k1 = −0.019，安装俯仰修正 1.8°**，重投影中位 2.0 px。同型号相机、同样的支架可以先直接用，
跑一次只看不动（[runbook.zh.md § 跑](runbook.zh.md#3-跑)）看定位对不对，差得多再重标。

`config/wrist_fingers_open.png` 是张开的夹爪在腕部画面里占的固定区域（感知时挖掉）。没有工具能重新生成它：它是手工画的 640×480 张开手指的掩膜，凡是不是纯黑的像素都算手指（`belief._fingers`）。换了夹爪或相机位置要重画。

全景相机到机械臂坐标系的标定在 `config/scene_camera.json`（`r1task.real.scene_cam`），只用于录像里的叠加和事后分析，流程不依赖它。

## 坐标和实测量

- base_link：物品在 −x 一侧，腕部画面的右边是 +y，z 朝上。代码里的关节角 q 就是 SDK 的 q。
- URDF `assets/r1_7a_dex1/r1_7a_dex1.urdf`：SDK 自带的 R1-7a 模型 + Dex1-1 + 腕部相机，按 SDK 的关节约定修正过（J4 绕 −x、限位 [0, π]，J6 ±0.785）。
- **台面 z = −0.022**（指尖轻触量的，`motion.probe_down`；写在 `config/scene.json` 的 `table_z`）。
- 夹爪外形（dex1_base_link 系）：指尖 x = 0.143，TCP = 指垫中部 x = 0.110，指高 ±0.02，相机在指根上方 z 0.03..0.065。
- 末端负载：重力前馈按 URDF 的质量算（`gravity.py`），手里的东西按 `payload` 加。

## 可达性（决定抓法）

平面臂型（J3 = J5 = J7 = 0）下 TCP 能到的俯角范围（度，正 = 朝下）：

| TCP 高度 z | 半径 0.24 | 0.32 | 0.40 |
|---|---|---|---|
| 0.00（离台面 2 cm） | 37..87 | 33..85 | 27..78 |
| 0.06 | 23..81 | 27..78 | 20..71 |
| 0.10 | 13..71 | 16..71 | 16..64 |
| 0.20 | −11..47 | −1..51 | 2..51 |

- 贴近台面做不到水平侧抓，只能斜向下 ≥ 30°。
- 斜着夹立着的物品，**夹点必须在物品顶面往下约 3 cm 以内**：夹点以上那截会朝掌根 / 相机方向伸，留长了顶相机。
- 顶抓（俯角 80° 以上）只在 TCP 高度 ≤ 0.03、半径 ≤ 0.36 可行 —— 躺着的牙刷 / 牙膏用。
- 底座跟前（半径 < 0.2）贴近台面几乎没有可行解：进近、提升经常解不出来。
- **把躺着的东西竖起来，只能让远离底座的那端朝上**：工具只能朝外指（俯角 0~89°）。头朝机械臂躺着的，直接竖会倒立。
- 平面臂型下，夹死的东西放下时还斜 25~40°。要真正竖直放，得换成肘朝侧面的臂型（J3 ≈ 90°、J5 ≈ −80°，技能 `upright`）。

## 温度和电压

- 在 FOC 里「停着」肘关节也一直出 4~6 Nm：连续撑三个多小时到 68°C，同一时段出现母线欠压（2026-11-20）。
- 折叠静止位（`link.REST_Q`，J2 / J4 贴下限位）是唯一断力也不会掉的姿态。空闲超过一两分钟就回这里并 `RealArm.park()` 整臂断力；
  手臂通电静止满 3 分钟时 `real.live` 会自动这么做，除非有整轮 / 单项练习的进程在，或者有进程拿着机械臂锁；只有 `real.live` 在跑时才有这个保护（由 `scripts/start_all.sh` 起）。再用时 `scripts/start_arm.sh`（握手约 10 s）。
- 每件都从 `pipeline.ensure_arm` 开始，驱动 ≥ 60°C 它就拒绝：不开始新一轮；跑到两件之间到了 60°C，这一轮以「工作流中断：电机 […]°C，太热，歇一会儿再来」停下，收回并断力。
  跑的中途自己歇（到 `settings.rest_temp_c` 就断力歇 `settings.rest_seconds`）只有把 `rest_temp_c` 设到 60 以下才会发生；随包的 62 永远不会触发。≥ 72°C `RealArm` 拒动。
- 伸得远（半径 > 0.36）又贴台面的姿态最费力，尽量少待。

## 故障恢复

| 现象 | 含义 | 做法 |
|---|---|---|
| 关节 `mode = 0`、`timeout = 1`，控制端打印「中止：关节 N mode=0」后退出 | 电机看门狗超时（控制循环被卡住过，或总线丢包），整条臂掉出 FOC | 确认手臂有支撑 → `scripts/stop_arm.sh --release` → `scripts/start_arm.sh`。先查电脑为什么卡（内存、磁盘、别的进程占串口） |
| `err 8` | 母线欠压，会同时锁存在好几个电机上（含夹爪） | 别急着重试：停 `slow_move`，用 `bin/probe_ids` 看电压和温度；夹爪的故障用 `gc` 指令清（`RealArm.gripper_state()` 会自动清一次） |
| 日志里零星的 `CRC Error` | 串口丢字节 | 偶尔一条没事；成串出现说明电脑卡住或有别的进程在读串口 |
| 起来后夹爪读数不在 5.4~15.8 | 断电重启后零位变了 | 正常：`ensure_arm` 会回零。只有绕过它直接用 `RealArm` 时才需要手动 `home_gripper()` |

恢复 / 断力命令单独执行，不要和可能失败的步骤用 `;` 串起来——前一步失败了后一步照样会跑。
