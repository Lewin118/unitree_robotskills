# R1-7a 洗漱台整理

[English](README.md) | 中文

R1-7a 机械臂、Dex1-1 夹爪和**一只腕部相机**整理卫生间的洗漱台。五件东西乱放（可以叠着）：牙膏和两支牙刷放进各自的杯子，洗面奶和洗手液立回原来那一排。Agent 的做法见 [SKILL.zh.md](SKILL.zh.md)。

<p align="center">
  <a href="../../assets/demo_bathroom_tidy.zh.mp4"><img src="../../assets/preview_bathroom_tidy.zh.webp" alt="演示：完整一轮" width="100%"></a><br>
  <sub>完整一轮（加速播放），点击看视频。</sub>
</p>

- **模型看，代码动。** 多模态模型在腕部画面上指出物品和杯口，并判断每一步成没成；投影、逆解、碰撞检查、夹爪都是确定性代码。
- **先规划，再拿证据确认。** 每个动作先规划完整条路再动；成没成看像素证据（一头落在杯口里）和两视角视差（立着还是躺着）。
- **换现场改配置。** 顺序和参数在 `config/workflow.json`；台面、墙、杯子、物品在 `config/scene.json`。

## 怎么做到的：基本动作

**探索 → 检索定位 → 测量 → 夹取 → 放置 → 轻移 / 推压 → 收回。** 下面是把黑牙刷放进粉杯，上面是全景相机，下面是腕部相机：

![放进杯子的每一步](docs/img/seq_into_cup.zh.jpg)

| 动作 | 一句话 |
| --- | --- |
| 探索 | 左中右三张俯视图，模型指出每件东西 |
| 检索定位 | 到目标杯子上方近看，和之前的结果融合 |
| 测量 | 指尖探台面；合拢后量夹口；放完判断进没进杯、立没立住 |
| 夹取 | 顶抓靠朝外的一端；夹口不对就松开退回 |
| 放置 | 放进杯子；垂着竖到原位；换臂型竖直放 |
| 轻移 / 推压 | 规划不出放置的路时：拉近、搬到空位，或合拢夹爪推开 |

每个动作的图解和代码见 [docs/actions.zh.md](docs/actions.zh.md)。

## 使用

打好补丁的 SDK 必须**和这个目录并排**（`skills/r17a-bathroom-tidy/r1-7a_sdk/`）；下面的命令都在 `skills/r17a-bathroom-tidy/` 下跑。

```bash
# 只做一次：控制端（官方 SDK + 补丁）和 Python 环境
git clone https://github.com/unitreerobotics/r1-7a_sdk.git
cd r1-7a_sdk && git checkout 92f3251 && git apply ../patches/r1-7a_sdk.patch && ./build.sh x86 && cd ..
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
cp .env.example .env               # 模型接口：ANTHROPIC_API_KEY（或 ANTHROPIC_AUTH_TOKEN + ANTHROPIC_BASE_URL）

# 每换一张台面做一次：把东西摆到该放的位置，扫描建记忆地图（docs/new-site.zh.md）
scripts/py -m r1task.real.pipeline remember

# 每次
scripts/py scripts/preflight.py    # 只读检查：逐项 ok / WARN / FAIL
scripts/start_all.sh               # 相机 + 看板 http://127.0.0.1:8099/
```

摆好道具、人离开工作区，点 **「开始整理」**。换一张台面先做一遍 [docs/new-site.zh.md](docs/new-site.zh.md)。一轮约 12 分钟：上电、夹爪回零（手里有东西会掉）、扫一圈、逐件整理、自动录制，结束时收回断力。

![看板操作演示](docs/img/dashboard_walkthrough.zh.gif)

看板显示相机画面、记忆地图、机械臂姿态和思考链路，也能回放录制、导出视频、改工作流。说明见 [docs/dashboard.zh.md](docs/dashboard.zh.md)。命令行：`scripts/py -m r1task.agent run [物品…]`。环境细节见 [docs/development.zh.md](docs/development.zh.md)。

## 迭代优化

某件没做成时，一次只改一处：

1. **找原因。** 看板思考链路里有失败原因；在「回放 ▾」里打开这条录制，看那一步的腕部照片。
2. **离线复现。** 用 `scripts/offline/` 把录下来的画面重新喂给代码，不用真机。
3. **先改配置。** 每件的参数在 `config/workflow.json`（看板「流程」里也能改），几何在 `config/scene.json`；配置解决不了再改代码。
4. **检查。** `scripts/check.sh`，然后真机单项：`scripts/trial.sh <子任务> 1`。
5. **整轮。** 学到的写进 [docs/lessons.zh.md](docs/lessons.zh.md)。

细节见 [docs/development.zh.md](docs/development.zh.md)。

## 结果

![整理前后](docs/img/before_after.jpg)

| 日期 | 轮数 | 结果 |
| --- | --- | --- |
| 2026-11-26 | 8 轮 | 5 轮记为 5/5；2 轮五件都放好了但被旧的复看判错（已换掉）；1 轮 4/5 |
| 2026-11-30 | 1 轮 | 5/5，每件都是一次成，673 秒 |

局限：盖子朝外躺着的洗面奶会被拒绝；黑牙刷被牙膏压着时最不稳（7/9）；落点精度约 1~2 cm；没让模型认的东西不会避开。完整清单见 [docs/workflow.zh.md](docs/workflow.zh.md#已知局限)。

## 文档

| | |
| --- | --- |
| [docs/new-site.zh.md](docs/new-site.zh.md) | 换一张台面：量尺寸、建记忆地图、先看再跑，以及以后怎么切回来 |
| [docs/actions.zh.md](docs/actions.zh.md) | 基本动作图解 |
| [docs/dashboard.zh.md](docs/dashboard.zh.md) | 看板怎么用 |
| [docs/runbook.zh.md](docs/runbook.zh.md) | 真机怎么跑、怎么停、故障排查 |
| [docs/workflow.zh.md](docs/workflow.zh.md) | 一轮在做什么、门槛、重试规则、局限 |
| [docs/skills.zh.md](docs/skills.zh.md) | 技能目录和真机验证状态（自动生成） |
| [docs/development.zh.md](docs/development.zh.md) | 环境、目录、加技能 / 换场景 |
| [docs/architecture.zh.md](docs/architecture.zh.md) · [docs/hardware.zh.md](docs/hardware.zh.md) · [docs/lessons.zh.md](docs/lessons.zh.md) | 设计、硬件、试过什么 |

每份文档都有英文版（不带 `.zh`）。

## 安全

这会驱动真机。先读仓库 README 的[安全说明](../../README.zh.md#safety)和本技能的 [safety.zh.md](safety.zh.md)，工作区里不要有人，硬件急停放在手边；看板上的停止要等手上这件做完才生效。只能在折叠位断力：在别的姿态停控制端，手臂会掉下来。
