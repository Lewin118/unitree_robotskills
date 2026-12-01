"""技能目录：这台臂会做的每个动作 / 每种看法的「说明书」，一处定义，文档和检查都从这里出。

    scripts/py -m r1task.real.skill_catalog            # 打印目录
    scripts/py -m r1task.real.skill_catalog --write    # 重新生成 docs/skills.md（英文）和 docs/skills.zh.md（中文）
    scripts/py -m r1task.real.skill_catalog --check    # 目录和代码、两份文档对不对得上（CI / scripts/check.sh 用）

文字在两处：中文写在本文件的 CATALOG 里（技能返回的 why 就是中文，日志和失败归因都按它匹配）；
英文对照写在 skill_catalog_en.py 的 EN 里，键和条数要和这里一致（--check 会查）。

约定（写新技能时照着做，`--check` 会查前两条）：
  1. 规划和执行分开：`plan_xxx(P, …) -> dict | None` 只算不动，任何一段解不出来就返回 None；
     `xxx(arm, P, plan, …) -> {"ok": bool, "why": str, …}` 只执行规划好的路。
  2. 每个公开函数都要登记在这里（技能、或者列进 HELPERS）。
  3. 失败用 `why` 说人话，并且能归到 r1task.core.subtask.FAILURES 的一类里（见 FAIL_CLASS）。
  4. status 只写真机上验证到哪一步，离线算过不算 verified。
"""
from __future__ import annotations

import argparse
import inspect
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DOCS = {"en": ROOT / "docs" / "skills.md", "zh": ROOT / "docs" / "skills.zh.md"}

STATUS = {"verified": "✅ 真机验证", "partial": "🔶 真机做过、不稳或样本少", "untested": "⬜ 只离线验证", "failed": "❌ 真机试过没成"}
KIND = {"manipulation": "动作", "perception": "感知", "check": "复看 / 判定"}
STATUS_EN = {"verified": "✅ verified on the robot", "partial": "🔶 done on the robot, unreliable or few samples",
             "untested": "⬜ offline only", "failed": "❌ tried on the robot, did not work"}
KIND_EN = {"manipulation": "Manipulation", "perception": "Perception", "check": "Checks and verdicts"}

#: 技能返回的 why → 通用失败归因（r1task.core.subtask.FAILURES 的键）。按「包含这段字」匹配，从上到下第一条命中的算数
FAIL_CLASS = [
    ("没看到", "perceive"), ("分不清", "perceive"), ("定位把握不够", "perceive"),
    ("规划不出来", "plan"), ("走不通", "plan"), ("整条走通", "plan"), ("抓不了", "plan"), ("夹不到", "plan"),
    ("抓空", "grasp"), ("没捏到", "grasp"), ("夹错", "grasp"), ("夹歪", "grasp"),
    ("掉了", "drop"), ("滑掉", "drop"),
    ("没到位", "collide"), ("压到杯沿", "collide"), ("被挡住", "collide"),
    ("没立住", "topple"), ("倒了", "topple"),
    ("被挪动", "regress"),
    ("没立着", "setup"),
]


def fail_class(why: str) -> str:
    """把一句失败原因归到通用的失败类别里；归不进去的是 other。"""
    for key, cls in FAIL_CLASS:
        if key in (why or ""):
            return cls
    return "other"


@dataclass(frozen=True)
class Skill:
    id: str                         # 工作流 / 日志里用的名字
    zh: str
    kind: str                       # manipulation | perception | check
    module: str                     # r1task.real 下的模块名
    run: str                        # 执行函数
    plan: str | None = None         # 规划函数（没有 = 自己边算边做，或者不需要规划）
    summary: str = ""               # 做什么、怎么做（一两句）
    applies: str = ""               # 用在什么东西 / 什么情况
    pre: tuple[str, ...] = ()       # 前置条件
    params: dict = field(default_factory=dict)      # config/workflow.json 里能调的参数 → 含义
    fails: tuple[str, ...] = ()     # 可能返回的 why
    verify: str = ""                # 做完怎么判成没成
    status: str = "untested"
    evidence: str = ""              # status 的依据（哪几轮、几次里成几次）
    used_by: str = ""               # 谁调它


CATALOG: list[Skill] = [
    # ------------------------------------------------------------------ 动作
    Skill("into_cup", "放进杯子", "manipulation", "skills", "into_cup", "plan_into_cup",
          summary="顶抓躺着的细长物靠朝外的一端 → 提起 → 转竖（放松夹力让它在指间垂正）→ 搬到杯口上方 → 竖直往下送 → 松手 → 后撤。"
                  "下端沿杯心上方的竖直线走；直线搬不过去时先收到离底座 20 cm、只转 J1 绕过去。",
          applies="牙膏、黑牙刷、米色牙刷（躺着，朝外的一端够得着）",
          pre=("目标杯子立着，位置把握 ≥ 0.6（近看两眼一致）", "物品朝外端拍全了；只看到半截的牙刷动手前单独再看一眼",
               "去夹、提起、转竖全程手（两指 + 掌根 + 腕部相机盒）不进杯子 / 立着的东西的圆柱"),
          params={"from_top": "夹点离朝外端多远（按顺序试）；东西贴着杯子时取靠后的", "grasp_z": "夹点离台面的高度",
                  "force": "夹力", "hang_force": "转竖后放松到多少让它垂正（不给 = 不放松）", "payload": "手里东西的重量（重力补偿用）",
                  "touch": "薄的东西先用指尖探台面再合拢", "aim_out": "夹点对准杯心外侧多少（负 = 内侧）", "gap_mm": "夹住后夹口应该在的范围"},
          fails=("抓空", "夹口 N mm 不像是它（夹错 / 夹歪）", "提起时掉了", "放松夹力时掉了", "路上掉了"),
          verify="对着杯子看一眼：它有一头落在杯口那一圈里（像素证据，belief.in_cup_evidence）+ 大模型看图；两者相反且看图把握 < 90% 时按像素证据算",
          status="verified", evidence="11-26 整轮 ep68~76：牙膏 8/8，黑牙刷 7/9，米色牙刷 8/9",
          used_by="tidy_run.do_item（工作流里 skill = into_cup 的物品）"),
    Skill("stand_at", "竖到原位（垂着放）", "manipulation", "skills", "stand_up", "plan_stand_at",
          summary="顶抓靠朝上端 → 提起 → 空中转竖 → 平移到落脚点上方 → 直着往下放到离台面 3 mm → 松手。一气呵成，不先原地竖起来再挪。"
                  "落点补偿 lead / side（东西下端落在夹点前面 / 侧面多远，回放量出来的），下放深度在规划时就验证。",
          applies="会在指间垂下来的东西（工作流里 hang = 1）：洗手液",
          pre=("它是躺着的，朝上的那头（泵头）朝外", "落脚点四周手下得去（碰撞检查）"),
          params={"from_top": "夹点离朝上端多远", "stand_len": "竖起来后夹点以下的长度按多少算", "hang": "1 = 垂着放",
                  "lead": "夹点往回收多少（下端落在夹点前面）", "lower": "比按长度算的再低多少松手", "force": "夹力", "plows": "放下时工具俯角的候选"},
          fails=("抓空（夹口合到 0）", "提起时掉了", "路上掉了（夹口合到 0）", "没到位（手被挡住）"),
          verify="对着落脚点看一眼 + 大模型看图；立着的只认「在原位 7 cm 以内」",
          status="verified", evidence="11-26 整轮：洗手液 8/8（其中 1 轮第一次去夹时手指落在瓶身上被顶住，重看后成）",
          used_by="tidy_run.do_item（skill = stand_up+move_standing，hang ≥ 0.9）"),
    Skill("upright", "竖直对准再放（换臂型）", "manipulation", "skills", "place_vertical", "plan_upright",
          summary="夹死的东西平常只能斜着触台。换成肘朝侧面的臂型（J3 ≈ 90°、J5 ≈ −80°）后工具能放平，物品离竖直 ≤ 3°："
                  "提高 → 关节空间换臂型到落脚点上方 → 直着下放 → 松手 → 水平后撤 → 抬起 → 换回平常臂型。每一段都过 sweep_ok。",
          applies="夹住后不会在指间转的东西（hang = 0，工作流里 upright = true）：洗面奶",
          pre=("先用 plan_stand_at 得到抓取和提起", "落脚点两侧没有立着的东西挡手：洗面奶要排在洗手液前面放",
               "换臂型的整条路不碰台面、两侧墙、后面的方台（skills.BLOCKS）、杯子"),
          params={"upright": "true 才走这条路", "stand_len": "夹点以下长度（决定松手高度）", "lead": "夹点往回收多少", "side": "夹点侧向补偿"},
          fails=("（规划不出来时退回 stand_tilt）", "抓空（夹口合到 0）", "提起时掉了"),
          verify="belief.stand_check：换两个位置各看一眼，上端投到台面的位置差 > 4.5 cm = 立着，< 2.5 cm = 躺着",
          status="verified", evidence="11-26 整轮 ep69~76：洗面奶 6 轮都立住（其中 2 轮被旧的单眼复看误判，已换成两视角视差）",
          used_by="tidy_run.do_item → skills.stand_up（plan['upright'] 存在时）"),
    Skill("stand_tilt", "斜着触台再转正", "manipulation", "skills", "place_upright", "plan_stand_at",
          summary="夹死的东西在平常臂型下还斜 25~40°：慢放触台 → 夹力放到 right_force → 夹点沿着以落脚点为圆心的弧往回走，让它在指间转正 → 慢慢松手。",
          applies="洗面奶在 upright 规划不出来时的退路",
          pre=("落脚点能让底被台面顶住", "plan['arc_ok']：转正的弧走得通"),
          params={"right": "要不要转正", "right_force": "转正时的夹力（洗面奶 0.12~0.18）", "plows": "放下时工具俯角的候选"},
          fails=("没立住",),
          verify="同 upright",
          status="partial", evidence="11-25：洗面奶约 2/12，成不成看运气；11-26 起只作退路",
          used_by="skills.stand_up → place_upright"),
    Skill("stand_up", "原地竖起来", "manipulation", "skills", "stand_up", "plan_stand_up",
          summary="不指定落脚点：在它躺的地方附近（沿轴前后挪 0~9 cm 里找一个解得出来的）竖起来。",
          applies="直接竖到原位的路走不通、又已经拉近过一次时",
          params={"from_top": "夹点离朝上端多远", "plows": "放下时工具俯角的候选"},
          fails=("抓空（夹口合到 0）", "提起时掉了"),
          verify="同 stand_at；立住后离原位 > 3 cm 再用 move_standing 挪",
          status="partial", evidence="11-23：洗手液立住 2 次；之后基本被 stand_at 取代",
          used_by="tidy_run.do_item（plan_stand_at 无解且已经 pull_closer 过）"),
    Skill("move_standing", "立着挪回原位", "manipulation", "skills", "move_standing",
          summary="斜抓立着的东西的上部 → 提起 → 平移 → 触台放下。头比颈宽的（洗手液）松开后先水平后撤再抬。",
          applies="已经立着、但离原位 > 3 cm 的洗手液 / 洗面奶",
          pre=("它确实是立着的（瓶头朝外躺着的瓶子俯拍和立着一样，误判会抓空）",),
          params={"move.z_top": "物品顶面高度", "move.width": "夹的地方多宽", "move.below_top": "夹点在顶面往下多少", "move.retreat": "back = 先水平后撤"},
          fails=("抓 → 提 → 平移 → 放下 没有一个俯角能整条走通", "抓空", "路上掉了"),
          verify="扫描后看它是不是还立着、离原位多远",
          status="partial", evidence="11-20~23 第三视角流程里用；腕部相机流程里很少触发",
          used_by="tidy_run.do_item 末尾"),
    Skill("relocate", "搬到空位重新摆", "manipulation", "skills", "relocate",
          summary="夹住中段提起，搬到指定位置并转成沿半径朝外放下（带转向，不只是平移）。之后要重新看一眼再夹。dry=True 只检查做不做得到。",
          applies="朝外那头扎在杯子 / 立着的东西中间，原地怎么夹手都会碰时",
          pre=("tidy_run._stage_spot 找到一个空位：从那里确实规划得出整条放入的路",),
          fails=("抓空（夹口合到 0）", "中段夹不到，或者搬过去的路走不通"),
          verify="对着新位置单独看一眼（tidy_run._relook）",
          status="partial", evidence="11-25 ep67、11-26 ep68：黑牙刷各用过一次，搬过去后放进杯子成功",
          used_by="tidy_run.do_item（plan_into_cup 无解时，最多两回）"),
    Skill("pull_closer", "夹住平移", "manipulation", "skills", "pull_closer",
          summary="夹住够得着的一段，提 4 cm，平移到目标（朝向不变），放平松开。不保证精度，之后要重新看。",
          applies="离得太远好的抓取角度够不到；或者要夹的那头离底座 < 16 cm",
          fails=("抓空（夹口合到 0）", "够得着的地方都抓不了"),
          verify="重新扫描",
          status="partial", evidence="11-23~25 多次使用，没有单独统计",
          used_by="tidy_run.do_item"),
    Skill("turn_lying", "躺着调头", "manipulation", "skills", "turn_lying", "plan_turn",
          summary="夹中段提起，绕竖直轴转一个角度（常用 180°），放下。",
          applies="该朝上的那头朝着机械臂、又不会在指间垂下来的东西",
          fails=("抓空（夹口合到 0）",),
          verify="重新看它哪头朝外",
          status="untested", evidence="规划和执行都在，真机没有成功记录；洗面奶盖子朝外时目前直接拒绝（见 docs/workflow.zh.md 已知局限）",
          used_by="tidy_run.do_item（head_out 为 False 且 hang < 0.9）"),
    Skill("push", "合拢夹爪平推", "manipulation", "skills", "push", "plan_push",
          summary="夹爪合拢当一根手指，指尖贴着台面从 a 平推到 b（慢速 0.12 rad/s）。",
          applies="东西夹不了、也没有空位可搬时，把它朝外那头拨开",
          pre=("拨过去之后朝外端离别的东西 ≥ 4 cm（tidy_run._push_aside）",),
          fails=(),
          verify="重新看",
          status="untested", evidence="11-25 写好，离线算过的两种局面都没有采用，真机没跑过",
          used_by="tidy_run.do_item（relocate 找不到空位时）"),
    Skill("tilt_up", "靠墙扳起来", "manipulation", "skills", "tilt_up", "plan_tilt_up",
          summary="夹住朝底座的那头，往外推到另一头顶住墙 / 纸盒，再让夹点沿以它为圆心的弧抬起来。",
          applies="洗面奶盖子朝外、正好顶着纸盒躺着时（现在台面上没有纸盒）",
          pre=("它前面 3 cm 内有能顶住的竖直面",),
          fails=("抓空（夹口合到 0）", "扳的时候从指间滑掉了"),
          verify="同 upright",
          status="failed", evidence="11-25 真机两次都没立住",
          used_by="tidy_run.do_item（只在 push ≤ 3 cm 时）"),
    Skill("move_cup", "挪杯子", "manipulation", "skills", "move_cup",
          summary="两指捏住杯壁（一指在杯内）提起 2 cm 平移。drag_cup 是不提起、指尖伸进杯里拖。",
          applies="空杯子不在原位时（settings.cups_first）。现在杯子是粘住的，默认关",
          fails=("指尖压到杯沿（杯子位置估偏了）", "没捏到杯壁", "挪杯子的路规划不出来", "拖杯子的路规划不出来"),
          verify="近看杯子位置",
          status="partial", evidence="11-23~24 用过；杯子粘住后停用",
          used_by="tidy_run._cups_home"),
    # ------------------------------------------------------------------ 感知
    Skill("scan", "扫一圈", "perception", "belief", "look",
          summary="抬高、张开夹爪，左中右三个俯视位各拍一张（手不停，拍完并行处理）。每张图由大模型直接指出每件东西两头的像素、"
                  "姿态、哪头是头，以及杯口中心；像素用相机标定投到台面，多视角取一致的。有东西没找到时再低头看底座跟前。",
          applies="每轮开头一次；某件东西不在位置记忆里时",
          params={"settings.segment": "vlm = 大模型直接指；sam3 = 分割模型 + 模型认物", "settings.perception": "wrist = 只用腕部相机"},
          fails=("没看到",),
          verify="—",
          status="verified", evidence="11-26 起每轮都用；一圈约 50~60 s",
          used_by="tidy_run.do_item、agent.tools.observe"),
    Skill("look_at", "对着一处看一眼", "perception", "belief", "look_at",
          summary="找一个能把指定的点（或一件东西的两头）都拍进去、离画面边和手指最远的位姿，拍一张并处理。约 12 s。",
          applies="做完一步后的复看；只看到半截的东西动手前；挪过之后",
          status="verified", evidence="11-26 起每件都用", used_by="tidy_run.do_item / _relook"),
    Skill("locate_cup", "杯子定位（近看融合）", "perception", "belief", "locate_cup",
          summary="到杯口正上方近看两眼（不同俯角），大模型指杯口中心 + 颜色轮廓拟合互相核对，两眼和本轮之前的近看融合。"
                  "各路相差大就降低把握。",
          applies="每次往杯子里放东西之前",
          params={"min_plan_score": "规划分低于它不动手"},
          fails=("定位把握不够",),
          status="verified", evidence="空杯两轮之间重复性约 0.3 cm；杯里插了东西后飘 ±0.7 cm",
          used_by="tidy_run.do_item"),
    Skill("decide_pose", "立 / 躺判定（扫描时）", "check", "belief", "decide_pose",
          summary="俯拍看不出瓶子是立是躺。两个视角都拍全了就比远端投影（视差）；否则按规律：立着的只会在原位 7 cm 以内。",
          applies="洗手液、洗面奶", status="verified", evidence="11-25 晚用录像重放验证，11-26 起没有再白抓",
          used_by="belief.look"),
    Skill("stand_check", "立住了吗（两视角视差）", "check", "belief", "stand_check",
          summary="放完后换两个位置各看一眼，比上端投到台面的位置：差 > 4.5 cm 立着，< 2.5 cm 躺着。",
          applies="洗面奶放完之后", status="verified",
          evidence="录像离线：立着 10.7 cm、躺着 0.6 cm；11-26 ep76 真机 5.6 cm 判立着（样本 1 次）",
          used_by="tidy_run.do_item"),
    Skill("in_cup_evidence", "进杯了吗（像素证据）", "check", "belief", "in_cup_evidence",
          summary="复看那一眼里，这件东西有没有一头落在杯口椭圆里。台面上的点投不进杯口圈，所以落进去 = 插在杯里。",
          applies="into_cup 之后", status="verified", evidence="11-26 ep72~76 每次进杯都用，和现场一致",
          used_by="tidy_run.do_item"),
    Skill("judge", "看图判成没成", "check", "judge", "verify",
          summary="把复看的图和「这一步应该变成什么样」发给大模型，拿回 成 / 没成 / 拿不准。有像素 / 视差证据时以证据为准；"
                  "拿不准就在看板上问人（等 judge_ask 秒），没人答按几何判定。",
          applies="每一步之后",
          params={"settings.verify": "llm | geometry", "settings.judge_conf": "低于它算拿不准", "settings.judge_ask": "问人等多久（0 = 不问）",
                  "settings.judge_effort": "思考量"},
          status="verified", evidence="每次判断记在 state/tidy/judge.jsonl", used_by="tidy_run.do_item"),
]

#: 不算技能、但别的模块会直接调的公开函数（登记在这里，--check 才不会报「没登记」）
HELPERS = {
    "skills": {"low_pose": "同一个位姿抬高一点（先到这里再下去）", "hand_hits": "夹爪（两指 + 掌根 + 相机盒）在某个姿态下进没进障碍圆柱",
               "sweep_ok": "关节空间一段路全程安不安全：台面、两侧墙、后方方台、杯子、手里的东西", "drag_cup": "见 move_cup",
               "set_down_upright": "place_upright 的旧名字（保留给老脚本）"},
}


def _functions(module: str) -> dict:
    import importlib
    m = importlib.import_module(f"r1task.real.{module}")
    return {n: f for n, f in inspect.getmembers(m, inspect.isfunction) if f.__module__ == m.__name__ and not n.startswith("_")}


def check() -> list[str]:
    """目录和代码、文档对不对得上。返回问题清单（空 = 没问题）。"""
    from .skill_catalog_en import EN, FAILURES_EN, HELPERS_EN
    from r1task.core.subtask import FAILURES
    bad = []
    ids = [s.id for s in CATALOG]
    bad += [f"技能 id 重复：{i}" for i in set(ids) if ids.count(i) > 1]
    fns = {}
    for s in CATALOG:
        if s.status not in STATUS or s.kind not in KIND:
            bad.append(f"{s.id}：status / kind 写错了")
        fns.setdefault(s.module, _functions(s.module))
        for fn in filter(None, (s.plan, s.run)):
            if fn not in fns[s.module]:
                bad.append(f"{s.id}：r1task.real.{s.module} 里没有 {fn}()")
        if s.kind == "manipulation" and not s.summary:
            bad.append(f"{s.id}：缺 summary")
        for w in s.fails:
            if not w.startswith("（") and fail_class(w) == "other":
                bad.append(f"{s.id}：失败原因「{w}」归不到 FAIL_CLASS 的任何一类")
        e = EN.get(s.id)
        if e is None:
            bad.append(f"{s.id}：skill_catalog_en.EN 里没有它的英文对照")
            continue
        if not e.get("name") or bool(e.get("summary")) != bool(s.summary):
            bad.append(f"{s.id}：英文对照缺 name / summary")
        if len(e.get("pre", ())) != len(s.pre) or len(e.get("fails", ())) != len(s.fails) or set(e.get("params", {})) != set(s.params):
            bad.append(f"{s.id}：英文对照的 pre / fails 条数或 params 的键和中文不一致")
        for k in ("applies", "verify", "evidence", "used_by"):
            if bool(e.get(k)) != bool(getattr(s, k)):
                bad.append(f"{s.id}：英文对照的 {k} 和中文一个有一个没有")
    bad += [f"skill_catalog_en.EN 里多了 {i}" for i in sorted(set(EN) - set(ids))]
    if {m: set(f) for m, f in HELPERS.items()} != {m: set(f) for m, f in HELPERS_EN.items()}:
        bad.append("HELPERS 和 skill_catalog_en.HELPERS_EN 的键不一致")
    if set(FAILURES) != set(FAILURES_EN):
        bad.append("core.subtask.FAILURES 和 skill_catalog_en.FAILURES_EN 的键不一致")
    listed = {fn for s in CATALOG if s.module == "skills" for fn in (s.plan, s.run) if fn} | set(HELPERS["skills"])
    bad += [f"skills.{n}() 没登记进技能目录" for n in sorted(set(_functions("skills")) - listed)]
    for lang, doc in DOCS.items():
        if not doc.is_file() or doc.read_text(encoding="utf-8") != render(lang):
            bad.append(f"docs/{doc.name} 不是最新的：跑 scripts/py -m r1task.real.skill_catalog --write")
    return bad


def render(lang: str = "zh") -> str:
    """生成技能目录文档。lang = "zh"（docs/skills.zh.md）或 "en"（docs/skills.md）。"""
    return _render_en() if lang == "en" else _render_zh()


def _render_zh() -> str:
    from r1task.core.subtask import FAILURES
    out = ["# 技能目录", "", "[English](skills.md) | 中文", "",
           "> 本文件由 `scripts/py -m r1task.real.skill_catalog --write` 生成，**不要手改**；改 `src/r1task/real/skill_catalog.py`"
           "（英文对照在 `skill_catalog_en.py`）。", "",
           "这台臂（R1-7a + Dex1-1 + 腕部相机）会做的每个动作、每种看法：做什么、什么时候用、前置条件、能调的参数、会怎么失败、"
           "怎么判成没成，以及**真机上验证到哪一步**。流程怎么把它们串起来见 [workflow.zh.md](workflow.zh.md)。", "",
           "状态：" + "　".join(STATUS.values()), ""]
    for kind, title in KIND.items():
        rows = [s for s in CATALOG if s.kind == kind]
        out += [f"## {title}", "", "| 技能 | 函数 | 用在 | 状态 |", "|---|---|---|---|"]
        for s in rows:
            fn = f"`{s.module}.{s.plan}` → `{s.run}`" if s.plan else f"`{s.module}.{s.run}`"
            out.append(f"| [{s.zh}](#{s.id}) `{s.id}` | {fn} | {s.applies or '—'} | {STATUS[s.status].split(' ')[0]} |")
        out.append("")
    out += ["## 逐条说明", ""]
    for s in CATALOG:
        out += [f"### {s.id}", "", f"**{s.zh}**（{KIND[s.kind]}）　{STATUS[s.status]}", "", s.summary, ""]
        out.append(f"- 代码：`src/r1task/real/{s.module}.py`　" + (f"规划 `{s.plan}()`　执行 `{s.run}()`" if s.plan else f"`{s.run}()`"))
        if s.applies:
            out.append(f"- 用在：{s.applies}")
        if s.used_by:
            out.append(f"- 谁调它：{s.used_by}")
        if s.pre:
            out += ["- 前置条件：", *[f"  - {p}" for p in s.pre]]
        if s.params:
            out += ["- 参数（`config/workflow.json`）：", *[f"  - `{k}`：{v}" for k, v in s.params.items()]]
        if s.fails:
            out += ["- 失败时的 `why`：", *[f"  - {w}" + ("" if w.startswith("（") else f" → `{fail_class(w)}`") for w in s.fails]]
        if s.verify and s.verify != "—":
            out.append(f"- 怎么判：{s.verify}")
        out += [f"- 依据：{s.evidence or '—'}", ""]
    out += ["## 辅助函数", "", "| 函数 | 作用 |", "|---|---|"]
    out += [f"| `{m}.{n}` | {d} |" for m, fs in HELPERS.items() for n, d in fs.items()]
    out += ["", "## 失败归因", "", "技能返回的 `why` 是给人看的一句话；统计和复盘按下面的类别聚合（`r1task.core.subtask.FAILURES`，"
            "`skill_catalog.fail_class(why)` 做映射）。", "", "| 类别 | 含义 | `why` 里出现这些字就归进来 |", "|---|---|---|"]
    for cls, zh in FAILURES.items():
        keys = "、".join(k for k, c in FAIL_CLASS if c == cls)
        out.append(f"| `{cls}` | {zh} | {keys or '—'} |")
    out += ["", "## 写一个新技能", "",
            "1. 在 `src/r1task/real/skills.py` 里写 `plan_xxx(P, …) -> dict | None`（只算不动；任何一段解不出来返回 None）和 "
            "`xxx(arm, P, plan, …) -> {\"ok\", \"why\"}`（只执行规划好的路，关键位置 `_snap()` 拍照）。",
            "2. 规划里把手和手里的东西对障碍过一遍：去夹用 `hand_hits`，关节空间的大动作用 `sweep_ok`。",
            "3. 在 `skill_catalog.py` 的 `CATALOG` 里登记（`status` 先写 `untested`），并在 `skill_catalog_en.py` 里补英文对照。",
            "4. 先离线：拿录制回放的画面 / 位置喂给规划函数（`scripts/offline/dry_plan.py`、`replay_vlm.py`）。",
            "5. 真机：`scripts/trial.sh <子任务> 1` 单项练，一次只验一个改动；做成了再改 `status` 和 `evidence`，"
            "值得别人知道的教训写进 `docs/lessons.zh.md`。",
            "6. `scripts/check.sh` 通过后提交。", ""]
    return "\n".join(out)


def _render_en() -> str:
    from r1task.core.subtask import FAILURES
    from .skill_catalog_en import EN, FAILURES_EN, HELPERS_EN
    mark = {k: v.split(" ")[0] for k, v in STATUS_EN.items()}
    out = ["# Skill catalog", "", "English | [中文](skills.zh.md)", "",
           "> Generated by `scripts/py -m r1task.real.skill_catalog --write`. **Do not edit by hand**: change "
           "`src/r1task/real/skill_catalog.py` (Chinese source) and `skill_catalog_en.py` (English text).", "",
           "Every motion and every way of looking that this arm (R1-7a + Dex1-1 + wrist camera) has: what it does, when it is used, "
           "preconditions, tunable parameters, how it fails, how success is judged, and **how far it has been verified on the real robot**. "
           "How a run chains them together is in [workflow.md](workflow.md).", "",
           "The `why` strings a skill returns are Chinese at runtime (logs, statistics and the retry rules match on them), "
           "so they are quoted verbatim here with an English gloss.", "",
           "Status: " + " · ".join(STATUS_EN.values()), ""]
    for kind, title in KIND_EN.items():
        rows = [s for s in CATALOG if s.kind == kind]
        out += [f"## {title}", "", "| Skill | Function | Used for | Status |", "|---|---|---|---|"]
        for s in rows:
            e = EN[s.id]
            fn = f"`{s.module}.{s.plan}` → `{s.run}`" if s.plan else f"`{s.module}.{s.run}`"
            out.append(f"| [{e['name']}](#{s.id}) `{s.id}` | {fn} | {e.get('applies') or '—'} | {mark[s.status]} |")
        out.append("")
    out += ["## Details", ""]
    for s in CATALOG:
        e = EN[s.id]
        out += [f"### {s.id}", "", f"**{e['name']}** ({KIND_EN[s.kind].lower()}) — {STATUS_EN[s.status]}", "", e.get("summary", ""), ""]
        out.append(f"- Code: `src/r1task/real/{s.module}.py` — " + (f"plan `{s.plan}()`, execute `{s.run}()`" if s.plan else f"`{s.run}()`"))
        if e.get("applies"):
            out.append(f"- Used for: {e['applies']}")
        if e.get("used_by"):
            out.append(f"- Called by: {e['used_by']}")
        if s.pre:
            out += ["- Preconditions:", *[f"  - {p}" for p in e["pre"]]]
        if s.params:
            out += ["- Parameters (`config/workflow.json`):", *[f"  - `{k}`: {e['params'][k]}" for k in s.params]]
        if s.fails:
            out.append("- `why` on failure:")
            for w, g in zip(s.fails, e["fails"]):
                out.append(f"  - {g}" if w.startswith("（") else f"  - `{w}` — {g} → `{fail_class(w)}`")
        if s.verify and s.verify != "—":
            out.append(f"- How it is judged: {e['verify']}")
        out += [f"- Evidence: {e.get('evidence') or '—'}", ""]
    out += ["## Helper functions", "", "| Function | Purpose |", "|---|---|"]
    out += [f"| `{m}.{n}` | {HELPERS_EN[m][n]} |" for m, fs in HELPERS.items() for n in fs]
    out += ["", "## Failure classes", "", "The `why` a skill returns is one sentence for a person; statistics and reviews aggregate by the classes below "
            "(`r1task.core.subtask.FAILURES`, mapped by `skill_catalog.fail_class(why)`).", "",
            "| Class | Meaning | A `why` containing any of these is counted here |", "|---|---|---|"]
    for cls in FAILURES:
        keys = ", ".join(f"`{k}`" for k, c in FAIL_CLASS if c == cls)
        out.append(f"| `{cls}` | {FAILURES_EN[cls]} | {keys or '—'} |")
    out += ["", "## Writing a new skill", "",
            "1. In `src/r1task/real/skills.py` write `plan_xxx(P, …) -> dict | None` (computes only; returns None as soon as any segment has no solution) "
            "and `xxx(arm, P, plan, …) -> {\"ok\", \"why\"}` (only executes the planned path; `_snap()` takes a wrist photo at the key points).",
            "2. In the plan, check the hand and whatever it holds against the obstacles: `hand_hits` for the grasp, `sweep_ok` for large joint-space moves.",
            "3. Register it in `CATALOG` in `skill_catalog.py` with `status` = `untested`, and add its English text to `skill_catalog_en.py`.",
            "4. Offline first: feed recorded frames and positions to the planner (`scripts/offline/dry_plan.py`, `replay_vlm.py`).",
            "5. On the robot: `scripts/trial.sh <subtask> 1`, one change per trial; update `status` and `evidence` once it works, "
            "and write lessons worth sharing into `docs/lessons.md`.",
            "6. Commit after `scripts/check.sh` passes.", ""]
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser(prog="python -m r1task.real.skill_catalog")
    ap.add_argument("--write", action="store_true", help="regenerate docs/skills.md and docs/skills.zh.md")
    ap.add_argument("--check", action="store_true", help="check the catalog against the code and both documents")
    a = ap.parse_args()
    if a.write:
        for lang, doc in DOCS.items():
            doc.write_text(render(lang), encoding="utf-8")
            print(f"已写 {doc.relative_to(ROOT)}（{len(CATALOG)} 条）")
    if a.check:
        bad = check()
        print("\n".join(bad) or "技能目录：没问题")
        sys.exit(1 if bad else 0)
    if not (a.write or a.check):
        for s in CATALOG:
            print(f"{STATUS[s.status].split(' ')[0]} {s.id:16s} {s.zh:14s} {s.module}.{s.run}")


if __name__ == "__main__":
    main()
