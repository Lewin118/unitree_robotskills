"""洗漱台整理场景包：把这个场景拆成能单独练的子任务，插进通用范式层（r1task.core）。
物品 / 原位 / 抓放参数仍在 config/workflow.json 和 state/memory/stage1.json；动作复用 r1task.agent.tools。"""
from __future__ import annotations

import numpy as np

from r1task.core.subtask import Pack, Subtask

ZH = {"toothpaste": "牙膏", "brush_black": "黑牙刷", "brush_cream": "米色牙刷", "handwash": "洗手液", "cleanser": "洗面奶",
      "cup_green": "绿杯", "cup_pink": "粉杯"}
CUP_OF = {"toothpaste": "cup_pink", "brush_black": "cup_pink", "brush_cream": "cup_green"}
CLEAR = 0.10          # 要抓的东西周围这么大范围内不能有别的躺着的东西
CUP_TOL = 0.06        # 杯子离原位超过它算「没摆好」。单项练习只要杯子立着、大致在原位就行（2.5 cm 太严：人手摆不了那么准，11-24 白跑一次）


def observe(focus=None, reuse_s: float = 0.0) -> dict:
    """看一眼（腕部相机扫一圈，机械臂会抬起来转三个方向），结果写回位置记忆和看板。"""
    from r1task.agent import tools
    from r1task.real.tidy import look
    with tools.arm_lock("observe"):
        return look(arm=tools.ROBOT.ensure(), focus=focus, reuse_s=reuse_s)


def _fail(why: str) -> str:
    for key, code in (("没看到", "perceive"), ("认", "perceive"), ("规划", "plan"), ("抓空", "grasp"), ("掉", "drop"), ("没到位", "collide"),
                      ("杯子倒", "collide"), ("没立住", "topple"), ("倒", "topple"), ("躺", "place")):
        if key in why:
            return code
    return "other"


def _check(item: str, others_ok: tuple[str, ...] = ()):
    """单物品子任务的起始条件：它躺着、看得到；它的杯子立在原位；周围没有别的躺着的东西。"""
    def check(seen: dict) -> list[str]:
        bad, it = [], seen["items"].get(item)
        if it is None:
            return [f"没看到{ZH[item]}"]
        if it["pose"] != "lying":
            bad.append(f"{ZH[item]}不是躺着的（{it['pose']}）")
        cup = CUP_OF.get(item)
        if cup:
            c = seen["cups"][cup]
            if not c["standing"]:
                bad.append(f"{ZH[cup]}没立着 / 没看到")
            elif np.linalg.norm(np.array(c["xy"]) - seen["home"][cup]) > CUP_TOL:
                d = (np.array(seen["home"][cup]) - c["xy"]) * 100
                bad.append(f"{ZH[cup]}不在原位：请往{'远离' if d[0] < 0 else '靠近'}机械臂方向挪 {abs(d[0]):.0f} cm、往画面{'下' if d[1] > 0 else '上'}方挪 {abs(d[1]):.0f} cm")
        for n, o in seen["items"].items():
            if n != item and n not in others_ok and o["pose"] == "lying" and np.linalg.norm(np.array(o["xy"]) - it["xy"]) < CLEAR + 0.08:
                bad.append(f"{ZH[n]}离{ZH[item]}太近，请拿开")
        return bad
    return check


def _run(item: str):
    def run(seen: dict) -> dict:
        from r1task.agent import tools
        r = tools.tidy_item(item, who=f"trial {item}")
        out = {"ok": bool(r.get("ok")), "why": str(r.get("why") or ""), "by": r.get("by"), "skill": r.get("skill")}
        if not out["ok"]:
            out["fail"] = _fail(out["why"])
        for k in ("score", "predicted", "cup_xy", "item_top", "verify_conf", "tilt", "d", "gap_mm"):     # 这一次用到的估计量：复盘 / 学习用
            if r.get(k) is not None:
                out[k] = r[k]
        if r.get("dist_cm") is not None:
            out["place_err_cm"] = r["dist_cm"]
        return out
    return run


def _guard(item: str):
    """连锁反应：做之前立着的杯子 / 在位的东西，做完还得立着、没被挪走。"""
    def guard(after: dict, before: dict) -> list[str]:
        broke = []
        for c, b in before["cups"].items():
            a = after["cups"].get(c, {})
            if not b["standing"] or b.get("remembered") or (b.get("conf") or 0) < 0.6:
                continue            # 做之前就没看清的（在画面角上、只拍到一部分）不拿来当「被弄坏」的证据（11-24 绿杯在画面角上，误报）
            if not a.get("standing"):
                if CUP_OF.get(item) == c:
                    continue        # 刚往这只杯里插了东西：从上面看杯子被挡住、认不出来是常事；它立没立着已经由复看（看图）判过了
                broke.append(f"{ZH[c]}不见了 / 倒了")
            elif (a.get("conf") or 0) >= 0.6 and np.linalg.norm(np.array(a["xy"]) - b["xy"]) > 0.03:
                # 只有定位有把握时才说它被挪了：杯里插了东西以后轮廓变了，位置拟合不准（11-24 把握 34% 的一次误报）
                broke.append(f"{ZH[c]}被挪了 {np.linalg.norm(np.array(a['xy']) - b['xy']) * 100:.0f} cm")
        cup_xy = [np.array(c["xy"]) for c in before["cups"].values()] + [np.array(before["home"][c]) for c in before["cups"]]
        for n, b in before["items"].items():
            a = after["items"].get(n)
            if n == item or b["pose"] != "standing":
                continue
            if any(np.linalg.norm(np.array(b["xy"]) - c) < 0.07 for c in cup_xy):
                continue            # 插在杯子里的：从上面看时认不稳（一会儿「立」一会儿「躺」/ 认不出），不当证据；杯里的状态由看图复看负责
            if a is not None and a["pose"] == "lying" and not a.get("cut"):
                broke.append(f"{ZH[n]}被碰倒")  # 要真看到它躺下了才算；「没看到」不算（11-25 第四次误报）
        return broke
    return guard


def _park() -> None:
    from r1task.agent import tools
    tools.park(who="trial")


PACK = Pack(name="bathroom", title="洗漱台整理（R1-7a 单臂）", observe=observe, park=_park)

for _id, _item, _setup, _note in (
        ("toothpaste_in", "toothpaste", "粉杯立在原位（空的、把手朝外）；牙膏躺在杯子正前方、尾巴朝外；台面上别的都拿走", ""),
        ("brush_b_in", "brush_black", "粉杯立在原位（空的）；黑牙刷躺在杯子正前方、刷柄朝外；别的都拿走", ""),
        ("brush_c_in", "brush_cream", "绿杯立在原位（空的）；米色牙刷躺在杯子正前方、刷柄朝外；别的都拿走", ""),
        ("handwash_up", "handwash", "洗手液躺在它原位前方 8~12 cm、泵头朝外；两只杯子立在原位；别的都拿走", ""),
        ("cleanser_up", "cleanser", "洗面奶躺在它原位前方 8~12 cm、盖子朝机械臂；两只杯子立在原位；别的都拿走",
         "11-26 起换臂型竖直放（skills.plan_upright），整轮里 6 轮都立住；盖子朝外时还不会调头"),
):
    PACK.add(Subtask(id=_id, title=f"{ZH[_item]}{'进杯' if _item in CUP_OF else '立回原位'}", setup=_setup, level=1, focus=(_item,),
                     check=_check(_item), run=_run(_item), guard=_guard(_item), note=_note))

# 二级：有交互的（杯里已经有东西 / 旁边有立着的东西）。先修达标了才开放。
PACK.add(Subtask(id="pink_second", title="粉杯里放第二件", level=2, needs=("toothpaste_in", "brush_b_in"),
                 setup="粉杯立在原位、里面已经插着牙膏；黑牙刷躺在杯子正前方；别的都拿走",
                 focus=("brush_black",), check=_check("brush_black", others_ok=("toothpaste",)), run=_run("brush_black"), guard=_guard("brush_black")))
PACK.add(Subtask(id="handwash_near", title="洗手液立到洗面奶旁", level=2, needs=("handwash_up", "cleanser_up"),
                 setup="两只杯子立在原位，洗面奶已经立在粉杯旁；洗手液躺在它原位前方、泵头朝外；别的都拿走",
                 focus=("handwash",), check=_check("handwash", others_ok=("cleanser",)), run=_run("handwash"), guard=_guard("handwash")))

PACK.sequences = {"cups": ["toothpaste_in", "pink_second", "brush_c_in"],
                  # 洗面奶的位置夹在洗手液和粉杯中间，两边各只有 5 cm：洗手液先立好的话手伸不进去，所以洗面奶在前（11-26）
                  "full": ["toothpaste_in", "pink_second", "brush_c_in", "cleanser_up", "handwash_near"]}
