# 技能目录

[English](skills.md) | 中文

> 本文件由 `scripts/py -m r1task.real.skill_catalog --write` 生成，**不要手改**；改 `src/r1task/real/skill_catalog.py`（英文对照在 `skill_catalog_en.py`）。

这台臂（R1-7a + Dex1-1 + 腕部相机）会做的每个动作、每种看法：做什么、什么时候用、前置条件、能调的参数、会怎么失败、怎么判成没成，以及**真机上验证到哪一步**。流程怎么把它们串起来见 [workflow.zh.md](workflow.zh.md)。

状态：✅ 真机验证　🔶 真机做过、不稳或样本少　⬜ 只离线验证　❌ 真机试过没成

## 动作

| 技能 | 函数 | 用在 | 状态 |
|---|---|---|---|
| [放进杯子](#into_cup) `into_cup` | `skills.plan_into_cup` → `into_cup` | 牙膏、黑牙刷、米色牙刷（躺着，朝外的一端够得着） | ✅ |
| [竖到原位（垂着放）](#stand_at) `stand_at` | `skills.plan_stand_at` → `stand_up` | 会在指间垂下来的东西（工作流里 hang = 1）：洗手液 | ✅ |
| [竖直对准再放（换臂型）](#upright) `upright` | `skills.plan_upright` → `place_vertical` | 夹住后不会在指间转的东西（hang = 0，工作流里 upright = true）：洗面奶 | ✅ |
| [斜着触台再转正](#stand_tilt) `stand_tilt` | `skills.plan_stand_at` → `place_upright` | 洗面奶在 upright 规划不出来时的退路 | 🔶 |
| [原地竖起来](#stand_up) `stand_up` | `skills.plan_stand_up` → `stand_up` | 直接竖到原位的路走不通、又已经拉近过一次时 | 🔶 |
| [立着挪回原位](#move_standing) `move_standing` | `skills.move_standing` | 已经立着、但离原位 > 3 cm 的洗手液 / 洗面奶 | 🔶 |
| [搬到空位重新摆](#relocate) `relocate` | `skills.relocate` | 朝外那头扎在杯子 / 立着的东西中间，原地怎么夹手都会碰时 | 🔶 |
| [夹住平移](#pull_closer) `pull_closer` | `skills.pull_closer` | 离得太远好的抓取角度够不到；或者要夹的那头离底座 < 16 cm | 🔶 |
| [躺着调头](#turn_lying) `turn_lying` | `skills.plan_turn` → `turn_lying` | 该朝上的那头朝着机械臂、又不会在指间垂下来的东西 | ⬜ |
| [合拢夹爪平推](#push) `push` | `skills.plan_push` → `push` | 东西夹不了、也没有空位可搬时，把它朝外那头拨开 | ⬜ |
| [靠墙扳起来](#tilt_up) `tilt_up` | `skills.plan_tilt_up` → `tilt_up` | 洗面奶盖子朝外、正好顶着纸盒躺着时（现在台面上没有纸盒） | ❌ |
| [挪杯子](#move_cup) `move_cup` | `skills.move_cup` | 空杯子不在原位时（settings.cups_first）。现在杯子是粘住的，默认关 | 🔶 |

## 感知

| 技能 | 函数 | 用在 | 状态 |
|---|---|---|---|
| [扫一圈](#scan) `scan` | `belief.look` | 每轮开头一次；某件东西不在位置记忆里时 | ✅ |
| [对着一处看一眼](#look_at) `look_at` | `belief.look_at` | 做完一步后的复看；只看到半截的东西动手前；挪过之后 | ✅ |
| [杯子定位（近看融合）](#locate_cup) `locate_cup` | `belief.locate_cup` | 每次往杯子里放东西之前 | ✅ |

## 复看 / 判定

| 技能 | 函数 | 用在 | 状态 |
|---|---|---|---|
| [立 / 躺判定（扫描时）](#decide_pose) `decide_pose` | `belief.decide_pose` | 洗手液、洗面奶 | ✅ |
| [立住了吗（两视角视差）](#stand_check) `stand_check` | `belief.stand_check` | 洗面奶放完之后 | ✅ |
| [进杯了吗（像素证据）](#in_cup_evidence) `in_cup_evidence` | `belief.in_cup_evidence` | into_cup 之后 | ✅ |
| [看图判成没成](#judge) `judge` | `judge.verify` | 每一步之后 | ✅ |

## 逐条说明

### into_cup

**放进杯子**（动作）　✅ 真机验证

顶抓躺着的细长物靠朝外的一端 → 提起 → 转竖（放松夹力让它在指间垂正）→ 搬到杯口上方 → 竖直往下送 → 松手 → 后撤。下端沿杯心上方的竖直线走；直线搬不过去时先收到离底座 20 cm、只转 J1 绕过去。

- 代码：`src/r1task/real/skills.py`　规划 `plan_into_cup()`　执行 `into_cup()`
- 用在：牙膏、黑牙刷、米色牙刷（躺着，朝外的一端够得着）
- 谁调它：tidy_run.do_item（工作流里 skill = into_cup 的物品）
- 前置条件：
  - 目标杯子立着，位置把握 ≥ 0.6（近看两眼一致）
  - 物品朝外端拍全了；只看到半截的牙刷动手前单独再看一眼
  - 去夹、提起、转竖全程手（两指 + 掌根 + 腕部相机盒）不进杯子 / 立着的东西的圆柱
- 参数（`config/workflow.json`）：
  - `from_top`：夹点离朝外端多远（按顺序试）；东西贴着杯子时取靠后的
  - `grasp_z`：夹点离台面的高度
  - `force`：夹力
  - `hang_force`：转竖后放松到多少让它垂正（不给 = 不放松）
  - `payload`：手里东西的重量（重力补偿用）
  - `touch`：薄的东西先用指尖探台面再合拢
  - `aim_out`：夹点对准杯心外侧多少（负 = 内侧）
  - `gap_mm`：夹住后夹口应该在的范围
- 失败时的 `why`：
  - 抓空 → `grasp`
  - 夹口 N mm 不像是它（夹错 / 夹歪） → `grasp`
  - 提起时掉了 → `drop`
  - 放松夹力时掉了 → `drop`
  - 路上掉了 → `drop`
- 怎么判：对着杯子看一眼：它有一头落在杯口那一圈里（像素证据，belief.in_cup_evidence）+ 大模型看图；两者相反且看图把握 < 90% 时按像素证据算
- 依据：11-26 整轮 ep68~76：牙膏 8/8，黑牙刷 7/9，米色牙刷 8/9

### stand_at

**竖到原位（垂着放）**（动作）　✅ 真机验证

顶抓靠朝上端 → 提起 → 空中转竖 → 平移到落脚点上方 → 直着往下放到离台面 3 mm → 松手。一气呵成，不先原地竖起来再挪。落点补偿 lead / side（东西下端落在夹点前面 / 侧面多远，回放量出来的），下放深度在规划时就验证。

- 代码：`src/r1task/real/skills.py`　规划 `plan_stand_at()`　执行 `stand_up()`
- 用在：会在指间垂下来的东西（工作流里 hang = 1）：洗手液
- 谁调它：tidy_run.do_item（skill = stand_up+move_standing，hang ≥ 0.9）
- 前置条件：
  - 它是躺着的，朝上的那头（泵头）朝外
  - 落脚点四周手下得去（碰撞检查）
- 参数（`config/workflow.json`）：
  - `from_top`：夹点离朝上端多远
  - `stand_len`：竖起来后夹点以下的长度按多少算
  - `hang`：1 = 垂着放
  - `lead`：夹点往回收多少（下端落在夹点前面）
  - `lower`：比按长度算的再低多少松手
  - `force`：夹力
  - `plows`：放下时工具俯角的候选
- 失败时的 `why`：
  - 抓空（夹口合到 0） → `grasp`
  - 提起时掉了 → `drop`
  - 路上掉了（夹口合到 0） → `drop`
  - 没到位（手被挡住） → `collide`
- 怎么判：对着落脚点看一眼 + 大模型看图；立着的只认「在原位 7 cm 以内」
- 依据：11-26 整轮：洗手液 8/8（其中 1 轮第一次去夹时手指落在瓶身上被顶住，重看后成）

### upright

**竖直对准再放（换臂型）**（动作）　✅ 真机验证

夹死的东西平常只能斜着触台。换成肘朝侧面的臂型（J3 ≈ 90°、J5 ≈ −80°）后工具能放平，物品离竖直 ≤ 3°：提高 → 关节空间换臂型到落脚点上方 → 直着下放 → 松手 → 水平后撤 → 抬起 → 换回平常臂型。每一段都过 sweep_ok。

- 代码：`src/r1task/real/skills.py`　规划 `plan_upright()`　执行 `place_vertical()`
- 用在：夹住后不会在指间转的东西（hang = 0，工作流里 upright = true）：洗面奶
- 谁调它：tidy_run.do_item → skills.stand_up（plan['upright'] 存在时）
- 前置条件：
  - 先用 plan_stand_at 得到抓取和提起
  - 落脚点两侧没有立着的东西挡手：洗面奶要排在洗手液前面放
  - 换臂型的整条路不碰台面、两侧墙、后面的方台（skills.BLOCKS）、杯子
- 参数（`config/workflow.json`）：
  - `upright`：true 才走这条路
  - `stand_len`：夹点以下长度（决定松手高度）
  - `lead`：夹点往回收多少
  - `side`：夹点侧向补偿
- 失败时的 `why`：
  - （规划不出来时退回 stand_tilt）
  - 抓空（夹口合到 0） → `grasp`
  - 提起时掉了 → `drop`
- 怎么判：belief.stand_check：换两个位置各看一眼，上端投到台面的位置差 > 4.5 cm = 立着，< 2.5 cm = 躺着
- 依据：11-26 整轮 ep69~76：洗面奶 6 轮都立住（其中 2 轮被旧的单眼复看误判，已换成两视角视差）

### stand_tilt

**斜着触台再转正**（动作）　🔶 真机做过、不稳或样本少

夹死的东西在平常臂型下还斜 25~40°：慢放触台 → 夹力放到 right_force → 夹点沿着以落脚点为圆心的弧往回走，让它在指间转正 → 慢慢松手。

- 代码：`src/r1task/real/skills.py`　规划 `plan_stand_at()`　执行 `place_upright()`
- 用在：洗面奶在 upright 规划不出来时的退路
- 谁调它：skills.stand_up → place_upright
- 前置条件：
  - 落脚点能让底被台面顶住
  - plan['arc_ok']：转正的弧走得通
- 参数（`config/workflow.json`）：
  - `right`：要不要转正
  - `right_force`：转正时的夹力（洗面奶 0.12~0.18）
  - `plows`：放下时工具俯角的候选
- 失败时的 `why`：
  - 没立住 → `topple`
- 怎么判：同 upright
- 依据：11-25：洗面奶约 2/12，成不成看运气；11-26 起只作退路

### stand_up

**原地竖起来**（动作）　🔶 真机做过、不稳或样本少

不指定落脚点：在它躺的地方附近（沿轴前后挪 0~9 cm 里找一个解得出来的）竖起来。

- 代码：`src/r1task/real/skills.py`　规划 `plan_stand_up()`　执行 `stand_up()`
- 用在：直接竖到原位的路走不通、又已经拉近过一次时
- 谁调它：tidy_run.do_item（plan_stand_at 无解且已经 pull_closer 过）
- 参数（`config/workflow.json`）：
  - `from_top`：夹点离朝上端多远
  - `plows`：放下时工具俯角的候选
- 失败时的 `why`：
  - 抓空（夹口合到 0） → `grasp`
  - 提起时掉了 → `drop`
- 怎么判：同 stand_at；立住后离原位 > 3 cm 再用 move_standing 挪
- 依据：11-23：洗手液立住 2 次；之后基本被 stand_at 取代

### move_standing

**立着挪回原位**（动作）　🔶 真机做过、不稳或样本少

斜抓立着的东西的上部 → 提起 → 平移 → 触台放下。头比颈宽的（洗手液）松开后先水平后撤再抬。

- 代码：`src/r1task/real/skills.py`　`move_standing()`
- 用在：已经立着、但离原位 > 3 cm 的洗手液 / 洗面奶
- 谁调它：tidy_run.do_item 末尾
- 前置条件：
  - 它确实是立着的（瓶头朝外躺着的瓶子俯拍和立着一样，误判会抓空）
- 参数（`config/workflow.json`）：
  - `move.z_top`：物品顶面高度
  - `move.width`：夹的地方多宽
  - `move.below_top`：夹点在顶面往下多少
  - `move.retreat`：back = 先水平后撤
- 失败时的 `why`：
  - 抓 → 提 → 平移 → 放下 没有一个俯角能整条走通 → `plan`
  - 抓空 → `grasp`
  - 路上掉了 → `drop`
- 怎么判：扫描后看它是不是还立着、离原位多远
- 依据：11-20~23 第三视角流程里用；腕部相机流程里很少触发

### relocate

**搬到空位重新摆**（动作）　🔶 真机做过、不稳或样本少

夹住中段提起，搬到指定位置并转成沿半径朝外放下（带转向，不只是平移）。之后要重新看一眼再夹。dry=True 只检查做不做得到。

- 代码：`src/r1task/real/skills.py`　`relocate()`
- 用在：朝外那头扎在杯子 / 立着的东西中间，原地怎么夹手都会碰时
- 谁调它：tidy_run.do_item（plan_into_cup 无解时，最多两回）
- 前置条件：
  - tidy_run._stage_spot 找到一个空位：从那里确实规划得出整条放入的路
- 失败时的 `why`：
  - 抓空（夹口合到 0） → `grasp`
  - 中段夹不到，或者搬过去的路走不通 → `plan`
- 怎么判：对着新位置单独看一眼（tidy_run._relook）
- 依据：11-25 ep67、11-26 ep68：黑牙刷各用过一次，搬过去后放进杯子成功

### pull_closer

**夹住平移**（动作）　🔶 真机做过、不稳或样本少

夹住够得着的一段，提 4 cm，平移到目标（朝向不变），放平松开。不保证精度，之后要重新看。

- 代码：`src/r1task/real/skills.py`　`pull_closer()`
- 用在：离得太远好的抓取角度够不到；或者要夹的那头离底座 < 16 cm
- 谁调它：tidy_run.do_item
- 失败时的 `why`：
  - 抓空（夹口合到 0） → `grasp`
  - 够得着的地方都抓不了 → `plan`
- 怎么判：重新扫描
- 依据：11-23~25 多次使用，没有单独统计

### turn_lying

**躺着调头**（动作）　⬜ 只离线验证

夹中段提起，绕竖直轴转一个角度（常用 180°），放下。

- 代码：`src/r1task/real/skills.py`　规划 `plan_turn()`　执行 `turn_lying()`
- 用在：该朝上的那头朝着机械臂、又不会在指间垂下来的东西
- 谁调它：tidy_run.do_item（head_out 为 False 且 hang < 0.9）
- 失败时的 `why`：
  - 抓空（夹口合到 0） → `grasp`
- 怎么判：重新看它哪头朝外
- 依据：规划和执行都在，真机没有成功记录；洗面奶盖子朝外时目前直接拒绝（见 docs/workflow.zh.md 已知局限）

### push

**合拢夹爪平推**（动作）　⬜ 只离线验证

夹爪合拢当一根手指，指尖贴着台面从 a 平推到 b（慢速 0.12 rad/s）。

- 代码：`src/r1task/real/skills.py`　规划 `plan_push()`　执行 `push()`
- 用在：东西夹不了、也没有空位可搬时，把它朝外那头拨开
- 谁调它：tidy_run.do_item（relocate 找不到空位时）
- 前置条件：
  - 拨过去之后朝外端离别的东西 ≥ 4 cm（tidy_run._push_aside）
- 怎么判：重新看
- 依据：11-25 写好，离线算过的两种局面都没有采用，真机没跑过

### tilt_up

**靠墙扳起来**（动作）　❌ 真机试过没成

夹住朝底座的那头，往外推到另一头顶住墙 / 纸盒，再让夹点沿以它为圆心的弧抬起来。

- 代码：`src/r1task/real/skills.py`　规划 `plan_tilt_up()`　执行 `tilt_up()`
- 用在：洗面奶盖子朝外、正好顶着纸盒躺着时（现在台面上没有纸盒）
- 谁调它：tidy_run.do_item（只在 push ≤ 3 cm 时）
- 前置条件：
  - 它前面 3 cm 内有能顶住的竖直面
- 失败时的 `why`：
  - 抓空（夹口合到 0） → `grasp`
  - 扳的时候从指间滑掉了 → `drop`
- 怎么判：同 upright
- 依据：11-25 真机两次都没立住

### move_cup

**挪杯子**（动作）　🔶 真机做过、不稳或样本少

两指捏住杯壁（一指在杯内）提起 2 cm 平移。drag_cup 是不提起、指尖伸进杯里拖。

- 代码：`src/r1task/real/skills.py`　`move_cup()`
- 用在：空杯子不在原位时（settings.cups_first）。现在杯子是粘住的，默认关
- 谁调它：tidy_run._cups_home
- 失败时的 `why`：
  - 指尖压到杯沿（杯子位置估偏了） → `collide`
  - 没捏到杯壁 → `grasp`
  - 挪杯子的路规划不出来 → `plan`
  - 拖杯子的路规划不出来 → `plan`
- 怎么判：近看杯子位置
- 依据：11-23~24 用过；杯子粘住后停用

### scan

**扫一圈**（感知）　✅ 真机验证

抬高、张开夹爪，左中右三个俯视位各拍一张（手不停，拍完并行处理）。每张图由大模型直接指出每件东西两头的像素、姿态、哪头是头，以及杯口中心；像素用相机标定投到台面，多视角取一致的。有东西没找到时再低头看底座跟前。

- 代码：`src/r1task/real/belief.py`　`look()`
- 用在：每轮开头一次；某件东西不在位置记忆里时
- 谁调它：tidy_run.do_item、agent.tools.observe
- 参数（`config/workflow.json`）：
  - `settings.segment`：vlm = 大模型直接指；sam3 = 分割模型 + 模型认物
  - `settings.perception`：wrist = 只用腕部相机
- 失败时的 `why`：
  - 没看到 → `perceive`
- 依据：11-26 起每轮都用；一圈约 50~60 s

### look_at

**对着一处看一眼**（感知）　✅ 真机验证

找一个能把指定的点（或一件东西的两头）都拍进去、离画面边和手指最远的位姿，拍一张并处理。约 12 s。

- 代码：`src/r1task/real/belief.py`　`look_at()`
- 用在：做完一步后的复看；只看到半截的东西动手前；挪过之后
- 谁调它：tidy_run.do_item / _relook
- 依据：11-26 起每件都用

### locate_cup

**杯子定位（近看融合）**（感知）　✅ 真机验证

到杯口正上方近看两眼（不同俯角），大模型指杯口中心 + 颜色轮廓拟合互相核对，两眼和本轮之前的近看融合。各路相差大就降低把握。

- 代码：`src/r1task/real/belief.py`　`locate_cup()`
- 用在：每次往杯子里放东西之前
- 谁调它：tidy_run.do_item
- 参数（`config/workflow.json`）：
  - `min_plan_score`：规划分低于它不动手
- 失败时的 `why`：
  - 定位把握不够 → `perceive`
- 依据：空杯两轮之间重复性约 0.3 cm；杯里插了东西后飘 ±0.7 cm

### decide_pose

**立 / 躺判定（扫描时）**（复看 / 判定）　✅ 真机验证

俯拍看不出瓶子是立是躺。两个视角都拍全了就比远端投影（视差）；否则按规律：立着的只会在原位 7 cm 以内。

- 代码：`src/r1task/real/belief.py`　`decide_pose()`
- 用在：洗手液、洗面奶
- 谁调它：belief.look
- 依据：11-25 晚用录像重放验证，11-26 起没有再白抓

### stand_check

**立住了吗（两视角视差）**（复看 / 判定）　✅ 真机验证

放完后换两个位置各看一眼，比上端投到台面的位置：差 > 4.5 cm 立着，< 2.5 cm 躺着。

- 代码：`src/r1task/real/belief.py`　`stand_check()`
- 用在：洗面奶放完之后
- 谁调它：tidy_run.do_item
- 依据：录像离线：立着 10.7 cm、躺着 0.6 cm；11-26 ep76 真机 5.6 cm 判立着（样本 1 次）

### in_cup_evidence

**进杯了吗（像素证据）**（复看 / 判定）　✅ 真机验证

复看那一眼里，这件东西有没有一头落在杯口椭圆里。台面上的点投不进杯口圈，所以落进去 = 插在杯里。

- 代码：`src/r1task/real/belief.py`　`in_cup_evidence()`
- 用在：into_cup 之后
- 谁调它：tidy_run.do_item
- 依据：11-26 ep72~76 每次进杯都用，和现场一致

### judge

**看图判成没成**（复看 / 判定）　✅ 真机验证

把复看的图和「这一步应该变成什么样」发给大模型，拿回 成 / 没成 / 拿不准。有像素 / 视差证据时以证据为准；拿不准就在看板上问人（等 judge_ask 秒），没人答按几何判定。

- 代码：`src/r1task/real/judge.py`　`verify()`
- 用在：每一步之后
- 谁调它：tidy_run.do_item
- 参数（`config/workflow.json`）：
  - `settings.verify`：llm | geometry
  - `settings.judge_conf`：低于它算拿不准
  - `settings.judge_ask`：问人等多久（0 = 不问）
  - `settings.judge_effort`：思考量
- 依据：每次判断记在 state/tidy/judge.jsonl

## 辅助函数

| 函数 | 作用 |
|---|---|
| `skills.low_pose` | 同一个位姿抬高一点（先到这里再下去） |
| `skills.hand_hits` | 夹爪（两指 + 掌根 + 相机盒）在某个姿态下进没进障碍圆柱 |
| `skills.sweep_ok` | 关节空间一段路全程安不安全：台面、两侧墙、后方方台、杯子、手里的东西 |
| `skills.drag_cup` | 见 move_cup |
| `skills.set_down_upright` | place_upright 的旧名字（保留给老脚本） |

## 失败归因

技能返回的 `why` 是给人看的一句话；统计和复盘按下面的类别聚合（`r1task.core.subtask.FAILURES`，`skill_catalog.fail_class(why)` 做映射）。

| 类别 | 含义 | `why` 里出现这些字就归进来 |
|---|---|---|
| `setup` | 起始条件不满足（不计入成绩） | 没立着 |
| `perceive` | 没看到 / 认错 | 没看到、分不清、定位把握不够 |
| `plan` | 规划不出来 | 规划不出来、走不通、整条走通、抓不了、夹不到 |
| `grasp` | 抓空 / 夹偏 | 抓空、没捏到、夹错、夹歪 |
| `drop` | 路上掉了 | 掉了、滑掉 |
| `collide` | 碰到别的东西 / 撞停 | 没到位、压到杯沿、被挡住 |
| `place` | 放了但位置或姿态不对 | — |
| `topple` | 放下后倒了 | 没立住、倒了 |
| `regress` | 这一步成了，但把之前摆好的弄坏了 | 被挪动 |
| `unsure` | 判不出来 | — |
| `other` | 其他 | — |

## 写一个新技能

1. 在 `src/r1task/real/skills.py` 里写 `plan_xxx(P, …) -> dict | None`（只算不动；任何一段解不出来返回 None）和 `xxx(arm, P, plan, …) -> {"ok", "why"}`（只执行规划好的路，关键位置 `_snap()` 拍照）。
2. 规划里把手和手里的东西对障碍过一遍：去夹用 `hand_hits`，关节空间的大动作用 `sweep_ok`。
3. 在 `skill_catalog.py` 的 `CATALOG` 里登记（`status` 先写 `untested`），并在 `skill_catalog_en.py` 里补英文对照。
4. 先离线：拿录制回放的画面 / 位置喂给规划函数（`scripts/offline/dry_plan.py`、`replay_vlm.py`）。
5. 真机：`scripts/trial.sh <子任务> 1` 单项练，一次只验一个改动；做成了再改 `status` 和 `evidence`，值得别人知道的教训写进 `docs/lessons.zh.md`。
6. `scripts/check.sh` 通过后提交。
