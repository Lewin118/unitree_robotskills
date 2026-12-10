# 换一张台面接入

English | [中文](new-site.zh.md)

怎么把这套技能用到**你自己的台面、杯子和物品**上，以及以后怎么切回原来的场地。
随包的参考布局在作者那张台面上开箱即用；换一张台面大约需要一小时，主要花在量尺寸上。

所有命令都在技能目录（`skills/r17a-bathroom-tidy/`）下用 `scripts/py` 跑（见 [development.zh.md](development.zh.md#python)）。
先读 [safety.zh.md](../safety.zh.md)：这是真机，运行的时候人离开工作区，急停开关放在手边。

## 1. 装好（每台机器一次）

**打好补丁的 SDK 必须和技能目录并排。** `preflight.py` 和 `scripts/env.sh` 在技能目录下找 `r1-7a_sdk/bin/slow_move`（或者 `R1_SDK_DIR` 指的地方）：

```
skills/r17a-bathroom-tidy/
    r1-7a_sdk/          ← 打好补丁、编译好的 SDK
    config/  scripts/  src/  state/  ...
```

```bash
# 在 skills/r17a-bathroom-tidy/ 下
git clone https://github.com/unitreerobotics/r1-7a_sdk.git
cd r1-7a_sdk && git checkout 92f3251 && git apply ../patches/r1-7a_sdk.patch && ./build.sh x86 && cd ..

python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # Python 3.10+
cp .env.example .env                # 填 ANTHROPIC_API_KEY（或 ANTHROPIC_AUTH_TOKEN + ANTHROPIC_BASE_URL）

scripts/py scripts/preflight.py     # 逐行 ok / WARN / FAIL；加 --model 会真调一次模型
```

做到 `preflight.py` 里 `ok controller`、`ok model credentials`、`ok arm serial port` 都通过，除了 **memory map** 之外没有 FAIL 就算装好（记忆地图第 4 步建）。

## 2. 量台面（`config/scene.json`）

全部是 `base_link` 坐标：米和弧度，机械臂底座为原点，**x 朝外（背离台面），y 朝右，z 朝上**；物品在负 x 一侧。

| 键 | 是什么 | 怎么量 |
|---|---|---|
| `table_z` | 台面高度（base_link） | 张开夹爪慢慢下降，指尖刚碰到台面时读腕部点的 z，减去指尖长度；或者碰过之后 `scripts/py -c "from r1task.real import belief; print(belief.TABLE_Z)"` |
| `walls.y_min`、`walls.x_min` | 一侧墙（y ≥ `y_min`）和后墙（x ≥ `x_min`） | 指尖贴到墙上，读位置 |
| `blocks` | 物品后面的盒子（纸盒、垫高块）：`height` 以下满足 `normal · p ≥ offset` 的半平面 | 量前表面和高度；一个盒子一条，没有就 `[]` |
| `cups.<杯>.r_top`、`r_base`、`base_r` | 杯口半径、底半径、避障用的半径 | 尺子量；或俯拍照片里杯子的宽度 ×（距离 / 焦距，见 `config/wrist_camera.json`） |
| `cups.<杯>.rim_z` | 杯口高度（base_link） | `table_z` + 杯子的高度 |
| `items.<物品>.h`、`w`、`t` | 高、宽、厚 | 尺子量 |
| `cups.*.description`、`items.*.description` | 告诉多模态模型这东西长什么样 | 写画面里能区分它的特征：颜色、形状、上面的字 |
| `scan.sweep`、`scan.near` | 扫描位姿（7 个关节角）：中、左、右三个俯视位，和底座正前方低头看 | 台面深浅差不多就沿用随包的位姿；用第 6 步「只看不动」确认整个台面都在画面里，再调 |
| `align_to` | 立着的物品对齐哪只杯子 | 你的摆放不一样才改 |

校验：

```bash
scripts/py -m r1task.real.scene          # 打印摘要和所有能查出来的问题
```

校验只查结构和明显不合理的数，量得准不准查不了；准不准靠第 6 步。

## 3. 给这张台面建一个配置

每张台面一个 `sites/<名字>/` 目录，以后随时切回来：

```bash
scripts/py scripts/site.py new lab2      # 把当前的 scene.json / workflow.json / wrist_camera.json 复制到 sites/lab2/
#   → 按第 2 步量到的数改 sites/lab2/config/scene.json
eval "$(scripts/py scripts/site.py use lab2)"   # 当前这个 shell 用 sites/lab2/（R1_SCENE / R1_WORKFLOW / R1_MEMORY）
scripts/py -m r1task.real.scene          # 校验当前这一份
scripts/py scripts/site.py list          # 现在用哪个、哪些建了记忆地图
```

以后一直用它：把 `use` 打印的三行 `export` 写进 `.env`（所有脚本都会读）。

## 4. 建记忆地图

记忆地图记的是**每件东西该放在哪**，不随仓库带，每张台面都不一样。跑 `remember` 时东西怎么摆，就记成「原位」——所以**先把东西摆成整理好的样子**：每件在位置上，杯子立着，牙膏和牙刷插在杯子里，洗面奶盖子朝机械臂。

```bash
scripts/start_all.sh                     # 相机 + 看板
scripts/start_arm.sh                     # 控制端（只有 remember 需要，整理不需要手动起）
scripts/py -m r1task.real.pipeline remember   # 17 个视角，约 3 分钟；需要 SAM3（development.zh.md#python）
```

写出 `state/memory/stage1.json`（用了场地配置时是 `state/memory/sites/<名字>.json`），旧的留成 `stage1_before_<时间>.json`，并拍一张第三视角参考图。之后 `preflight.py` 显示 `ok memory map`。

没有 SAM3：手写这个文件，逐件改 `base_xy`、`z_top`、`inside`（[development.zh.md](development.zh.md#记忆地图每个场地自己生成)）：

```bash
mkdir -p state/memory/sites                     # 没用场地配置时是 state/memory
cp docs/examples/stage1.example.json state/memory/sites/lab2.json
scripts/py scripts/preflight.py                  # 这时显示 ok memory map
```

## 5. 腕部相机

换了相机或支架要重新标定（`scripts/py -m r1task.real.scan <目录>`，再 `scripts/py -m r1task.real.calibrate <目录>`，见 [hardware.zh.md](hardware.zh.md#腕部相机标定)）。同型号相机、同样支架，随包的 `config/wrist_camera.json` 可以先用。

## 6. 动手前先看感知

```bash
scripts/py -c "from r1task.agent import tools; print(tools.observe()); tools.park()"
```

机械臂抬起来看三个方向；打印出来每件都认到了、躺立判断对，看板记忆地图上的点落在物品上。不对就回去改 `scene.json` 或重标相机，别急着跑整轮。

## 7. 先做一件，再跑整轮

```bash
scripts/py -m r1task.core list           # 子任务名
scripts/trial.sh <子任务> 1              # 单件，等结果
scripts/py -m r1task.agent run toothpaste   # 一件走完整工作流
```

再跑整轮（`scripts/py -m r1task.agent run`，或看板「开始整理」）。每件的参数在 `config/workflow.json`（或看板「流程」）里调；调好之后 `scripts/py scripts/site.py save lab2` 存回这个场地。

## 8. 以后换台面

```bash
scripts/py scripts/site.py list
eval "$(scripts/py scripts/site.py use lab2)"     # 或另一个场地；记忆地图跟着走
scripts/start_all.sh
```

记忆地图跟场地走（`state/memory/sites/<名字>.json`），切回来不用重新扫。`scripts/py scripts/site.py save <名字>` 把当前工作流存回场地；`rm <名字>` 连记忆地图一起删。

## 换物品或杯子

五个物品名、两个杯子名，以及按名字写好的处理方式（牙刷牙膏进杯、洗面奶和洗手液立起来、盖子朝外的规则）都在代码里。**同类物品**只需要 `scene.json` 和记忆地图；**换一种物品**要改 `tidy_run.do_item` 和 `belief.py` 里对应的分支：[development.zh.md](development.zh.md#加一个新场景)。

## 容易犯的错

- 在乱摆的台面上跑 `remember`：乱摆就成了以后每次整理的目标。
- 用别的台面的记忆地图或 `scene.json`：机械臂会很有把握地把东西放到不该放的地方。
- `scene.json` 校验通过但数错了：第 6 步之前没有东西能发现。
- 洗面奶盖子朝外躺着会被拒绝（设计如此）：摆成盖子朝机械臂。
- 换了灯光或杯子，删掉 `state/memory/cup_features.json` 让杯子颜色重新学。
- 移动了物品后面的白盒子却没改 `blocks`：碰撞检查就不准了。
