"""tidy 的执行部分：逐件 看 → 规划整条路 → 做 → 复看。结果记在 state/tidy/log.jsonl（每次尝试一行，成功 / 失败和原因都留着）。"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import numpy as np

from .items import GAP_MM, HANDLING, INFO, ORDER
from .motion import Planner
from .pipeline import ensure_arm, park
from .scene import SCENE
from .skills import (into_cup, low_pose, move_cup, move_standing, plan_into_cup, plan_stand_at, plan_stand_up, plan_tilt_up, plan_turn, plan_upright, pull_closer,
                     stand_up, tilt_up,
                     turn_lying)
from . import judge
from . import belief as belief_mod
from . import scene_cam
from .tidy import OUT, cups_wrist, look, look_wrist, perception, tilt_in_scene
from .views import TABLE_Z
from .world import World, read_memory, say

SIDE_Q = np.array([1.35, 0.20, 0.0, 0.20, 0.0, -0.30, 0.0])     # 整条臂摆到台面左前角外：第三视角一点不挡
WRIST = lambda: perception() == "wrist"        # noqa: E731  只靠腕部相机 + 位置记忆（默认）
HOME_Q = np.zeros(7)   # 真正的零位（= test_arm_lowlevel --home）：小臂平伸在 20 cm 高，腕部相机看着那一排，第三视角也不被挡
HOT = 62          # 肘关节到这个温度就断力歇一会儿
FAST = False            # 整轮连做时置 True：开头扫一圈，之后每件直接用位置记忆，做完只对着目标看一眼（不再每件扫 2~3 圈）
SETTINGS: dict = {}     # config/workflow.json 的 settings（run 里填）；verify = llm 时复看交给 judge
_P = Planner()


def _log(row: dict) -> None:
    with open(OUT / "log.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps({"t": time.strftime("%F %T"), **row}, ensure_ascii=False, default=str) + "\n")


def _relook(arm, seen: dict, name: str, it: dict, at=None) -> dict:
    """对着一件躺着的东西单独再看一眼（一个视角，约 12 s；不扫整圈），看到了就更新位置记忆并返回新的，没看到返回原来的。
    at = 它现在大概的两头（刚搬过的话按搬的落点给）。"""
    top, bottom = (np.array(v, float) for v in (at or (it["top"], it["bottom"])))
    axv = (top - bottom) / (np.linalg.norm(top - bottom) + 1e-9)
    say("act", f"{INFO[name]['zh']}：动手前对着它再看一眼（之前只看到半截）" if at is None else f"{INFO[name]['zh']}：挪过了，对着新位置看一眼", stage="inspect")
    det, _ = belief_mod.look_at(arm, (top + bottom) / 2, identify=True, span=(top, top - axv * min(INFO[name]["h"], 0.16)))
    d = det.get(name)
    if d is None or d.get("pose") != "lying":
        return it
    if at is None and d.get("cut") and d.get("length", 0) < it.get("length", 0):
        return it                                           # 这一眼看到的还不如原来的多
    e = belief_mod.entry(name, d, seen["home"][name])
    seen["items"][name] = e
    belief_mod.cache_set(name, e)
    return e


def _avoid(seen: dict, held: dict, name: str, fix: dict | None = None) -> list:
    """去夹东西时手不能碰的圆柱 [(xy, 半径, 顶面 z[, 底面 z])]：两只杯子的杯身；里面有东西的，杯口以上再加一段更粗的（牙膏会斜靠出来）；别的立着的东西。
    fix = {杯子: 近看修正过的位置}。"""
    out = []
    for c, e in seen["cups"].items():
        xy = np.array((fix or {}).get(c, e["xy"]), float)
        full = bool(held.get(c)) or any(n2 != name and o.get("pose") == "standing" and np.linalg.norm(np.array(o["xy"]) - xy) < 0.06
                                        for n2, o in seen["items"].items())
        # 杯口半径 4.2 cm + 2 cm 余量；里面有东西的按 24 cm 高算（牙膏竖在里面，手不能从它头上压过去）。
        # 余量再大（试过 6.8 / 7.5）黑牙刷贴着杯子躺时就完全没有可行的夹法了
        out.append((xy, belief_mod.CUP_GEOM.get(c, {}).get("r_top", 0.042) + 0.015, TABLE_Z + (0.24 if full else 0.135)))    # 绿杯口小（3.4 cm），粉杯 4.2 cm
    for n2, o in seen["items"].items():
        if n2 != name and o.get("pose") == "standing" and all(np.linalg.norm(np.array(o["xy"]) - c[0]) > 0.06 for c in out):
            out.append((np.array(o["xy"], float), INFO[n2]["w"] / 2 + 0.02, TABLE_Z + INFO[n2]["h"] + 0.02))
    return out


def _move_spot(P: Planner, it: dict, name: str, h: dict, cxy, avoid: list, seen: dict):
    """「先挪开再夹」挪到哪：平移后朝向不变，在底座前面一圈候选点里挑 —— 两头都不压别的东西、朝外那头离杯子 / 立着的东西够远，
    并且从那里真的规划得出整条放入的路（带着手不碰杯子的检查）。离现在的位置近的优先；都不行返回 None。
    11-25 21:12：原来按固定几个点挑，没有合适的就退回「杯子正前方」，挪过去朝外那头离杯心才 4 cm，照样夹不了；
    第二次挪到了立着的洗面奶旁边，同样夹不了。"""
    bottom, top = np.array(it["bottom"], float), np.array(it["top"], float)
    axv = (top - bottom) / np.linalg.norm(top - bottom)
    L, c0 = INFO[name]["h"], (top + bottom) / 2
    lying = [(np.array(o["bottom"], float), np.array(o["top"], float)) for n2, o in seen["items"].items()
             if n2 != name and o.get("pose") == "lying" and o.get("top") is not None]
    cands = []
    for r in (0.19, 0.17, 0.21, 0.15, 0.23):
        for az in np.radians(np.arange(-70, 71, 10)):
            cand = np.array([-r * math.cos(az), r * math.sin(az)])
            seg = cand + np.outer(np.linspace(-0.5, 0.5, 7), axv) * L             # 物品身上的 7 个点
            t2 = seg[-1]
            if np.linalg.norm(seg, axis=1).min() < 0.125 or np.linalg.norm(t2) > 0.34 or np.linalg.norm(cand - c0) < 0.04:
                continue                                                     # 压到底座板 / 朝外那头够不着 / 等于没挪
            if any(np.linalg.norm(seg - xy, axis=1).min() < rad + 0.025 or np.linalg.norm(t2 - xy) < rad + 0.07 for xy, rad, *_ in avoid):
                continue                                                     # 压着立着的东西，或者朝外那头离它太近（手和腕部相机下不去）
            if any(np.linalg.norm(seg[:, None, :] - (a_ + np.outer(np.linspace(0, 1, 7), b_ - a_))[None], axis=2).min() < 0.05 for a_, b_ in lying):
                continue                                                     # 压到别的躺着的东西
            cands.append((float(np.linalg.norm(cand - c0)), cand))
    cands.sort(key=lambda x: x[0])
    for _, cand in cands[:8]:
        if plan_into_cup(P, cand - axv * L / 2, cand + axv * L / 2, L, cxy, 0.096, from_top=h["from_top"], grasp_z=h["grasp_z"],
                         hang=float(h.get("hang", 1.0)), avoid=avoid) is not None:
            return cand
    return None


def _stage_spot(P: Planner, it: dict, name: str, h: dict, cxy, avoid: list, seen: dict):
    """重新摆到哪：在底座前面找一个方位，让它沿半径朝外躺着、朝外那头离所有立着的东西都够远（手和腕部相机下得去），
    并且从那里确实规划得出「夹起 → 放进杯子」整条路、搬过去这一步也做得到。离现在位置近的优先；找不到返回 None。
    只在 -75°~+15° 里找：+y 那一侧（绿杯外面）现在摆着别的东西（绿植、方瓶），位置不知道，不往那边放。"""
    from .skills import relocate
    L = INFO[name]["h"]
    c0 = (np.array(it["top"], float) + np.array(it["bottom"], float)) / 2
    lying = [(np.array(o["bottom"], float), np.array(o["top"], float)) for n2, o in seen["items"].items()
             if n2 != name and o.get("pose") == "lying" and o.get("top") is not None]
    cands = []
    for r_far in (0.31, 0.29, 0.33):
        for az in np.radians(np.arange(-65, 16, 10)):
            u = np.array([-math.cos(az), math.sin(az)])
            far, cen, near = u * r_far, u * (r_far - L / 2), u * (r_far - L)
            if r_far - L < 0.11:
                continue                                                     # 靠底座那头压到底座板了
            seg = near + np.outer(np.linspace(0, 1, 7), far - near)
            if any(np.linalg.norm(seg - xy, axis=1).min() < rad + 0.025 or np.linalg.norm(far - xy) < rad + 0.07 for xy, rad, *_ in avoid):
                continue
            if any(np.linalg.norm(seg[:, None, :] - (a_ + np.outer(np.linspace(0, 1, 7), b_ - a_))[None], axis=2).min() < 0.05 for a_, b_ in lying):
                continue
            if np.linalg.norm(cen - c0) < 0.05:
                continue
            cands.append((float(np.linalg.norm(cen - c0)), cen, near, far))
    cands.sort(key=lambda x: x[0])
    for _, cen, near, far in cands[:4]:
        if plan_into_cup(P, near, far, L, cxy, 0.096, from_top=h["from_top"], grasp_z=h["grasp_z"], hang=float(h.get("hang", 1.0)), avoid=avoid) is None:
            continue
        if relocate(None, P, it["bottom"], it["top"], cen, grasp_z=h["grasp_z"], avoid=avoid, dry=True).get("ok"):
            return cen
    return None


def _push_aside(P: Planner, it: dict, name: str, avoid: list, seen: dict):
    """拨开：在离朝外端 7 cm 处、从侧面把它横着推 7 cm（它会绕靠底座那头转过去，朝外端挪开约 10 cm）。
    两边都试：拨过去之后朝外端不能压到别的东西，推的路上手不能碰杯子。返回 (推的规划, "左边" / "右边") 或 (None, None)。"""
    from .skills import plan_push
    bottom, top = np.array(it["bottom"], float), np.array(it["top"], float)
    axv = (top - bottom) / np.linalg.norm(top - bottom)
    nv = np.array([-axv[1], axv[0]])
    lying = [(np.array(o["bottom"], float), np.array(o["top"], float)) for n2, o in seen["items"].items()
             if n2 != name and o.get("pose") == "lying" and o.get("top") is not None]
    opts = []
    for sgn in (1.0, -1.0):
        a = top - axv * 0.07 - nv * sgn * 0.03
        b = a + nv * sgn * 0.10                                               # 先空走 3 cm 碰上它，再带着它走 7 cm
        end = top + nv * sgn * 0.10                                           # 拨完之后朝外端大概在这里
        room = min([np.linalg.norm(end - xy) - rad for xy, rad, *_ in avoid]
                   + [float(np.linalg.norm(end - (a_ + np.outer(np.linspace(0, 1, 7), b_ - a_)), axis=1).min()) for a_, b_ in lying] + [0.3])
        if room > 0.04:
            opts.append((room, sgn, a, b))
    for room, sgn, a, b in sorted(opts, key=lambda x: -x[0]):
        pp = plan_push(P, a, b, avoid)
        if pp is not None:
            return pp, ("右边" if (nv * sgn)[1] > 0 else "左边")
    return None, None


def _calibrated(pre: float, name: str | None = None, n: int = 12) -> tuple[float, str]:
    """预计成功率 = 这件物品最近 n 次进杯的实际成功率（加一平滑），再按这一次的把握评分比它平时高 / 低微调 ±10%，封顶 95%。
    以前是三件共用一个「实际 / 预计」比例（×1.4 左右）：牙膏、米色牙刷几乎每次都成，却只给 50~65%；黑牙刷一半成，却被抬到 52~65%。
    评分本身不是概率（「物品定位」在看图后端下固定 0.59），只能看相对高低。日志里存的仍是原始评分。返回 (预计成功率, 依据)。"""
    try:
        rows = [json.loads(l) for l in open(OUT / "log.jsonl", encoding="utf-8") if l.strip()]
    except OSError:
        return pre, "没有历史记录，按评分"
    rows = [r for r in rows if r.get("skill") == "into_cup" and r.get("predicted") is not None
            and not str(r.get("why", "")).startswith(("异常", "没看到", "规划不出来"))]
    mine = [r for r in rows if r.get("item") == name][-n:]
    if len(mine) < 4:                                   # 这件做得太少：退回全体的比例校正
        rows = rows[-20:]
        if len(rows) < 8:
            return pre, "历史太少，按评分"
        k = float(np.clip(np.mean([bool(r.get("ok")) for r in rows]) / max(np.mean([r["predicted"] for r in rows]), 0.05), 0.8, 1.5))
        return round(min(0.95, pre * k), 2), f"按最近 {len(rows)} 次进杯的整体成功率校正 ×{k:.2f}"
    ok = sum(bool(r.get("ok")) for r in mine)
    rate = (ok + 1) / (len(mine) + 2)
    f = float(np.clip(1 + 0.5 * (pre / max(np.mean([r["predicted"] for r in mine]), 0.05) - 1), 0.9, 1.1))
    zh = INFO[name]["zh"] if name in INFO else name
    tune = "" if abs(f - 1) < 0.02 else f"，这次评分比平时{'高' if f > 1 else '低'} → ×{f:.2f}"
    return round(min(0.95, rate * f), 2), f"{zh}最近 {len(mine)} 次成了 {ok} 次{tune}"


def _blocked(arm, spots) -> bool:
    """机械臂现在的姿态有没有挡住第三视角看 spots（台面上的几个点）。"""
    calib = scene_cam.load()
    q = arm.q
    a = scene_cam.project(calib, np.vstack([_P.arm_points(q), _P.gripper_points(q, 0.04)]))
    dense = np.vstack([a[i] + (a[i + 1] - a[i]) * t for i in range(len(a) - 1) for t in np.linspace(0, 1, 8)])
    s = scene_cam.project(calib, [[x, y, TABLE_Z + 0.05] for x, y in spots])
    return bool((np.linalg.norm(s[:, None] - dense[None], axis=2).min(1) < 110).any())


def _clear_view(arm, spots=None) -> None:
    """做完一步不回初始位：手已经抬起来了，只要没挡住第三视角要看的那几处（spots）就原地看；挡住了才回零位。
    只靠腕部相机时（默认）什么都不用让：接下来的「看」本身就是把手抬到扫描位。"""
    arm.payload_kg = 0
    if WRIST():
        return
    if spots is not None and len(spots) and not _blocked(arm, spots):
        time.sleep(0.5)
        return
    arm.move(HOME_Q, tol=0.08)
    time.sleep(0.8)


def _cool(arm):
    if arm.state()["temp"].max() < HOT:
        return arm
    rest = float(SETTINGS.get("rest_seconds", 240))
    say("info", f"电机 {int(arm.state()['temp'].max())}°C，断力歇 {rest / 60:.0f} 分钟", stage="execute")
    park(arm)
    time.sleep(rest)
    return ensure_arm()


CUP_R_TOP = {c: float(g["r_top_avoid"]) for c, g in SCENE["cups"].items()}        # config/scene.json


CUPS: dict = {}        # 腕部相机量到的杯子位置（_cups_home 填）；有就用它，不用第三视角的


def _cups_home(arm, P: Planner) -> None:
    """先把两只空杯子摆回记忆里的位置（捏杯壁提起来平移），后面的东西才有地方放、才排得成一排。位置用腕部相机量。"""
    home = {n: np.array(v) for n, v in look(arm=arm)["home"].items()}
    for cup in ("cup_green", "cup_pink"):
        for _ in range(1):
            c = cups_wrist(arm).get(cup)
            if c is None:
                break
            CUPS[cup] = c["xy"]
            d = float(np.linalg.norm(np.array(c["xy"]) - home[cup]))
            if d < 0.035:                               # 差 3 cm 以内就不折腾了：东西按杯子实际的位置放
                break
            say("act", f"{INFO[cup]['zh']}在 ({c['xy'][0]:.2f}, {c['xy'][1]:.2f})，离原位 {d * 100:.0f} cm：捏住靠里的杯壁，提起平移回原位", stage="execute")
            r = move_cup(arm, P, c["xy"], home[cup], r_top=CUP_R_TOP[cup], tag=cup)
            if not r.get("ok"):
                say("error", f"{INFO[cup]['zh']}没挪成 —— {r.get('why')}", stage="verify")
                break
    for cup, c in cups_wrist(arm).items():
        CUPS[cup] = c["xy"]
        say("observe", f"{INFO[cup]['zh']}现在在 ({c['xy'][0]:.3f}, {c['xy'][1]:.3f})，离原位 {np.linalg.norm(np.array(c['xy']) - home[cup]) * 100:.1f} cm", stage="verify")
    _clear_view(arm)


NEIGHBOUR = dict(SCENE["align_to"])       # 立着放的东西按哪只杯子对齐（11-25 绿杯和洗面奶换位后都对粉杯）


def _row_home(seen: dict, name: str) -> None:
    """立着放的东西的目标 = 旁边那只杯子现在的位置 + 记忆里两者的相对位置。杯子是粘住的、不一定正在记忆原位，
    这样四件仍排成一排、间距和记忆里一样（操作者 11-25：洗手液放得有点偏）。直接改 seen["home"][name]。"""
    cup = NEIGHBOUR.get(name)
    c = seen["cups"].get(cup) if cup else None
    if c is None or not c.get("standing") or seen["inside"].get(name):
        return
    t = np.array(c["xy"]) + (np.array(seen["home"][name]) - np.array(seen["home"][cup]))
    # 前后对齐（操作者 11-26：放得不齐）：这一排的前后位置（x）直接取旁边那只杯子的，不再带着记忆里各自的前后差
    # （记忆里洗面奶比粉杯靠后 1.1 cm —— 那是换位之前绿杯的位置）。杯子的位置用这一轮第一次近看的（空杯时最准），没有再用远看的
    first = belief_mod.track_first(cup)
    t[0] = float(first[0]) if first is not None else float(c["xy"][0])
    if first is not None:
        t[1] = float(first[1]) + float(seen["home"][name][1] - seen["home"][cup][1])
    seen["home"][name] = t.round(4).tolist()
    it = seen["items"].get(name)
    if it is not None:
        it["dist_to_home"] = round(float(np.linalg.norm(np.array(it["xy"]) - t)), 3)


def _fix_length(it: dict, length: float) -> dict:
    """腕部相机看躺着的东西，靠底座的那头常被手指挡掉一截：朝外端是看全了的，里端按实物长度推。"""
    top, bottom = np.array(it["top"]), np.array(it["bottom"])
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    return {**it, "bottom": (top - ax * length).round(4).tolist()}


def _placed(name: str, xy) -> None:
    """立着放好了：写回位置记忆，看板的记忆地图跟着更新（以前只有放进杯子的才写，洗面奶 / 洗手液放好后地图上还画着躺在原处）。"""
    try:
        from .belief import Belief
        Belief.load().placed(name, [float(v) for v in list(xy)[:2]], "standing")
    except Exception as e:                       # 只影响看板显示，不能让这一件判失败
        print(f"[tidy_run] 写回位置记忆失败：{e}", flush=True)


def do_item(arm, P: Planner, name: str, held: dict) -> dict:
    zh, h = INFO[name]["zh"], HANDLING[name]
    seen = look(arm=arm, focus=[name], reuse_s=3600 if FAST else 45)       # 刚扫过 / 整轮开头扫过就不再扫
    if FAST and name not in seen["items"]:              # 记忆里没有它（上一次没做成、不知道掉哪了）：这才重新扫
        seen = look(arm=arm, focus=[name])
    _row_home(seen, name)
    views = lambda s_: [Path(f).read_bytes() for f in s_.get("view_files", [])][:4] or None     # noqa: E731
    before = views(seen) if WRIST() else judge.frames().get("scene")
    it = seen["items"].get(name)
    if WRIST() and FAST and it is not None and it["pose"] == "lying" and it.get("cut") and (name.startswith("brush") or name == "handwash"):
        # 牙刷在开头那一圈里只看到半截（多半是被牙膏压着，或者贴着底座被手指挡着）：现在上面的东西可能已经拿走了，
        # 动手前对着它再看一眼。11-26：按「隔着牙膏估出来的位置」去夹，夹偏了，一提就掉
        it = _relook(arm, seen, name, it)
    if WRIST() and it is not None and it["pose"] == "lying" and it.get("cut"):
        it = seen["items"][name] = _fix_length(it, INFO[name]["h"])      # 里端没拍全：朝外端可信，里端按实物长度推
    # 第三视角不可信的三种情况 → 换腕部相机自己找：没看到；贴着画面边（只拍到半截）；躺着却比实物长三成（认成了别的东西，
    # 11-23 把立着的洗手液当成洗面奶去抓，撞上了）
    off = False
    if not WRIST() and it is not None and it["pose"] == "lying":
        uv = scene_cam.project(scene_cam.load(), [[*it["top"], TABLE_Z], [*it["bottom"], TABLE_Z]])
        off = bool((uv[:, 0] < 25).any() or (uv[:, 0] > 1255).any() or (uv[:, 1] < 25).any() or (uv[:, 1] > 660).any())
    if not WRIST() and name in ("cleanser", "handwash") and (it is None or off or (it["pose"] == "lying" and it["length"] > 1.3 * INFO[name]["h"])):
        say("observe", f"第三视角{'没看到' if it is None else '认得不对'}{zh}，用腕部相机找", stage="inspect")
        it = look_wrist(arm, name)
        if it is not None:
            it = _fix_length(it, h["stand_len"])
            say("observe", f"腕部相机：{zh}躺在 ({it['xy'][0]:.2f}, {it['xy'][1]:.2f})，该朝上的那头{'朝外' if it.get('head_out') else '朝里'}", stage="inspect")
    if it is None and not WRIST():                      # 可能正好被自己的夹爪挡着：手臂摆到一边再看一次
        arm.move(SIDE_Q)
        time.sleep(0.8)
        seen = look()
        _row_home(seen, name)
        before = judge.frames().get("scene")
        it = seen["items"].get(name)
    if it is None:
        return {"item": name, "ok": False, "why": "没看到"}
    cup = seen["inside"].get(name)
    if it["pose"] == "standing" and not cup:
        if it["dist_to_home"] < 0.03:
            return {"item": name, "ok": True, "why": "已经在原位"}
    elif it["pose"] != "lying":
        return {"item": name, "ok": True, "why": "不是躺着的，跳过"}
    if cup:                                             # —— 放进杯子 ——
        c = seen["cups"][cup]
        if cup in CUPS:
            c = {**c, "xy": CUPS[cup], "standing": True}
        if not c["standing"]:
            return {"item": name, "ok": False, "why": f"{INFO[cup]['zh']}没立着"}
        score = {"物品定位": round(float(it.get("score", 0.6)) * (0.7 if it.get("cut") else 1.0), 2), "杯子远看": c.get("conf")}
        if WRIST():                                     # 近看修正杯子位置（放不准的头号原因是杯子定位）
            tr = None                                    # 每次放之前都重新近看杯子：上一件放进去时可能把杯子带动了（11-25 18:15 牙膏把粉杯推走 5 cm，黑牙刷照旧位置放空）
            if tr is not None and np.linalg.norm(np.array(tr) - c["xy"]) > 0.015 and (c.get("conf") or 0) >= 0.6:
                tr = None                                # 和这次远看差得多、远看又有把握：杯子可能被碰过，重新近看
            if tr is not None:                           # 这一轮里已经近看过这只杯子（粘住的，不会动）：直接用
                rc = {"xy": tr, "conf": 0.85, "source": "沿用本轮之前近看的位置", "spread_cm": 0.0,
                      "shift_cm": round(float(np.linalg.norm(np.array(tr) - c["xy"])) * 100, 1)}
            else:
                rc = belief_mod.locate_cup(arm, cup, c["xy"], c.get("conf"))
            c = {**c, "xy": rc["xy"]}
            score["杯子融合"] = rc["conf"]
            say("observe", f"{INFO[cup]['zh']}定位：({rc['xy'][0]:.3f}, {rc['xy'][1]:.3f})，{rc['source']}；各路相差 {rc['spread_cm']} cm，比远看挪了 {rc['shift_cm']} cm",
                stage="inspect", confidence=rc["conf"])
            score.pop("杯子远看", None)                    # 远看只是初值，不进评分
        if WRIST() and score.get("杯子融合", 1.0) < 0.6:
            # 这一眼没看准（杯里有东西挡着时常见）：这一轮前面近看过、位置又和这次差不到 2.5 cm，就用前面的（杯子不会自己跑）
            tr = belief_mod.track_recent(cup)
            if tr is not None and np.linalg.norm(np.array(tr) - c["xy"]) < 0.025:
                say("think", f"{INFO[cup]['zh']}这一眼把握只有 {score['杯子融合']:.0%}，但和这一轮前面近看的位置只差 {np.linalg.norm(np.array(tr) - c['xy']) * 100:.1f} cm → 用前面几次的平均",
                    stage="reason", confidence=0.75)
                c = {**c, "xy": tr}
                score["杯子融合"] = 0.75
        if WRIST() and score.get("杯子融合", 1.0) < 0.6:
            # 杯子位置没把握就不放（11-24：用 0.3 把握的旧位置硬放，把杯子和里面的牙膏都撞歪了）
            say("think", f"{INFO[cup]['zh']}的位置把握只有 {score['杯子融合']:.0%}，不放：先要把杯子看清", stage="reason", confidence=score["杯子融合"])
            return {"item": name, "ok": False, "why": f"没看到：{INFO[cup]['zh']}定位把握不够（{score['杯子融合']:.0%}），没有动手", "score": score}
        cxy = np.array(c["xy"])
        # 杯里已经有东西（这一轮放的，或者看到有别的东西立在杯子位置上）：落点往底座一侧偏
        occupied = [n2 for n2, o in seen["items"].items() if n2 != name and o["pose"] == "standing"
                    and np.linalg.norm(np.array(o["xy"]) - cxy) < 0.06]
        if occupied and not held.get(cup):
            held[cup] = len(occupied)
            say("think", f"{INFO[cup]['zh']}里已经有{'、'.join(INFO[n2]['zh'] for n2 in occupied)}（靠外侧）→ {zh}的落点往近侧偏 1.2 cm", stage="reason")
        stop = 0.035
        if held.get(cup):
            # 杯里已经有东西（牙膏，下端在杯底中间偏近侧、上端斜靠在远侧杯沿）：落点往底座一侧偏 1.5 cm（加上规划里固定的 0.5 cm，
            # 离杯心 2 cm），并且下端停在离台面 5.5 cm 就松手 —— 11-26 录像：偏 1.2 cm、送到离台面 3.5 cm 时，牙刷下半截一路蹭着牙膏下去，
            # 被牙膏顶歪，松手后朝底座这边歪了 40 多度。停高一点，手里的牙刷离牙膏有 1 cm 多；松手后它自己落到近侧杯底，靠在近侧杯沿上
            cxy = cxy - cxy / np.linalg.norm(cxy) * 0.015
            stop = 0.055
        if h.get("aim_out"):
            # 夹点对准杯心外侧一点：软管在指间不一定垂到竖直，没垂到位时下端拖在夹点后面（靠底座一侧）。
            # 往外偏 aim_out 后，下端从「正好竖直」到「拖后 2×aim_out + 杯口余量」都还落在杯口里（11-25 牙膏斜 25° 把杯子顶走）
            cxy = cxy + cxy / np.linalg.norm(cxy) * float(h["aim_out"])
        avoid = _avoid(seen, held, name, {cup: c["xy"]})
        plan = plan_into_cup(P, it["bottom"], it["top"], INFO[name]["h"], cxy, 0.096, from_top=h["from_top"], grasp_z=h["grasp_z"],
                             hang=float(h.get("hang", 1.0)), avoid=avoid, stop=stop)
        tries = 0
        while plan is None and it["pose"] == "lying" and tries < 2:
            # 从它躺的地方放不进去（朝外那头扎在杯子 / 立着的东西旁边，手下不去；或者方向不顺）：不放弃，换个地方重新摆好再夹，最多折腾两回
            tries += 1
            from .skills import WHY, push, relocate
            why0 = "；".join(sorted({w.split("（")[0] for _, _, w in WHY})) or "路走不通"
            to = _stage_spot(P, it, name, h, cxy, avoid, seen)
            if to is not None:
                say("act", f"{zh}：从这里放不进{INFO[cup]['zh']}（{why0}）→ 夹住中段，搬到旁边空的地方 ({to[0]:.2f}, {to[1]:.2f}) 朝外摆正，再重新夹", stage="execute")
                pr = relocate(arm, P, it["bottom"], it["top"], to, force=h["force"], payload=h["payload"], grasp_z=h["grasp_z"], tag=name + "_rl",
                              avoid=avoid)
            else:
                # 没有能搬过去的空位：合拢夹爪把它朝外那头往旁边拨开（绕着靠底座那头转一个角度），离开杯子再夹
                pp, side = _push_aside(P, it, name, avoid, seen)
                if pp is None:
                    return {"item": name, "ok": False, "why": f"规划不出来：{why0}；旁边没有空位可以搬，也没有地方可以拨开，没有动手"}
                say("act", f"{zh}：从这里放不进{INFO[cup]['zh']}（{why0}），旁边也没有空位 → 合拢夹爪，把它朝外那头往{side}拨开 7 cm，再重新看", stage="execute")
                pr = push(arm, P, pp, tag=name + "_push")
            if not pr.get("ok"):
                say("info", f"{zh}：这一下没做成（{pr.get('why')}）", stage="execute")
            _clear_view(arm)
            # 挪过之后只对着新位置看一眼（约 12 s）；这一眼没找到才重新扫整圈
            u_ = to / np.linalg.norm(to) if to is not None else None
            it2 = None if to is None else _relook(arm, seen, name, {**it, "top": None}, at=(to + u_ * INFO[name]["h"] / 2, to - u_ * INFO[name]["h"] / 2))
            if it2 is None or it2.get("top") is None:
                seen = look(arm=arm, focus=[name])
                it2 = seen["items"].get(name)
            if it2 is None or it2.get("pose") != "lying":
                return {"item": name, "ok": False, "why": f"没看到：挪过之后找不到{zh}了"}
            it = _fix_length(it2, INFO[name]["h"]) if it2.get("cut") else it2
            avoid = _avoid(seen, held, name, {cup: c["xy"]})
            plan = plan_into_cup(P, it["bottom"], it["top"], INFO[name]["h"], cxy, 0.096, from_top=h["from_top"], grasp_z=h["grasp_z"],
                                 hang=float(h.get("hang", 1.0)), avoid=avoid, stop=stop)
        if plan is None:
            from .skills import WHY
            why0 = "；".join(sorted({w.split("（")[0] for _, _, w in WHY})) or "它离底座太近或横着"
            return {"item": name, "ok": False, "why": f"规划不出来：{why0}"}
        score["规划"] = round(max(0.3, 1.0 - plan["end_tilt"] / 45.0 - (0.2 if plan["into_cup_m"] < 0.06 else 0.0)), 2)
        pre = round(float(np.prod([v for v in score.values() if v is not None])), 2)
        min_plan = float(SETTINGS.get("min_plan_score", 0.5))
        if score["规划"] < min_plan:                    # 计划本身就差（松手时斜得厉害 / 进杯浅）：不做，说清楚缺什么
            say("think", f"{zh}进{INFO[cup]['zh']}：规划分只有 {score['规划']}（松手时要斜 {plan['end_tilt']}°、进杯口 {plan['into_cup_m'] * 100:.0f} cm），低于 {min_plan}，不动手",
                stage="reason", confidence=score["规划"])
            return {"item": name, "ok": False, "why": f"规划不出来：能做到的最好也要斜 {plan['end_tilt']}° 放、进杯 {plan['into_cup_m'] * 100:.0f} cm，把握不够，没有动手",
                    "score": score, "predicted": pre}
        pre_cal, basis = _calibrated(pre, name)
        say("think", f"{zh}进{INFO[cup]['zh']}：预计成功 {pre_cal:.0%}（{basis}；评分 " + " · ".join(f"{k} {v}" for k, v in score.items() if v is not None) + "）",
            stage="reason", confidence=pre_cal, **score)
        say("act", f"{zh} → {INFO[cup]['zh']}：夹朝外的一端，提起转竖，竖直放入（物品离竖直 {plan['tilt']}° → 送到底时 {plan['end_tilt']}°，进杯口 {plan['into_cup_m'] * 100:.0f} cm 松手）", stage="execute")
        r = into_cup(arm, P, plan, force=h["force"], payload=h["payload"], tag=name, touch_first=h["touch"], gap_mm=GAP_MM.get(name), hang_force=h.get("hang_force"))
        _clear_view(arm, [c["xy"], it["xy"]])
        if FAST:                                        # 只对着杯子看一眼
            det, shot = belief_mod.look_at(arm, cxy)
            after = {"items": {k: v for k, v in det.items() if not k.startswith("cup")}, "view_files": [shot],
                     "cups": {cup: {"standing": True, "xy": c["xy"]}}}
            before = None
        else:
            after = look(arm=arm)
        a_it = after["items"].get(name)
        # 进了杯子的东西在第三视角里还是长长一条（投到台面上的「长度」不变），不能凭 lying 判没放进去：看它的中心离杯子多远
        still = a_it is not None and a_it.get("pose") == "lying" and np.linalg.norm(np.array(a_it["xy"]) - c["xy"]) > 0.09
        # 杯子还立着、离做之前的位置不到 3 cm（之前拿「离记忆原位」比：杯子本来就不在原位时永远判成被挪了）
        cup_ok = after["cups"][cup]["standing"] and np.linalg.norm(np.array(after["cups"][cup]["xy"]) - c["xy"]) < 0.03
        ok = bool(r.get("ok")) and not still and cup_ok
        why = "" if ok else (r.get("why") or ("还躺在台面上" if still else "杯子倒了 / 被挪动了"))
        geo = {"ok": bool(ok), "why": why}
        if FAST and WRIST() and r.get("ok"):
            # 几何证据：复看这一眼里，它有没有一头落在杯口圈里（比「看起来横着还是竖着」可靠）
            inside, note = belief_mod.in_cup_evidence(8, name, cup)
            if inside is not None:
                geo = {"ok": bool(inside and cup_ok), "why": "" if inside else note, "strong": True, "note": note}
                say("observe", f"{zh}：{note} → 几何上{'在杯里' if inside else '不在杯里'}", stage="verify", confidence=0.85)
        v = judge.verify(name, "into_cup", geo, cup=cup, settings=SETTINGS, before=before, views=views(after) if WRIST() else None)
        belief_mod.cache_set(name, {"pose": "standing", "xy": [float(x) for x in cxy], "in_cup": True, "dist_to_home": 0.0} if v["ok"] else None)
        if v["ok"]:
            from .belief import Belief
            Belief.load().placed(name, c["xy"], "standing", in_cup=cup)
            held[cup] = held.get(cup, 0) + 1
        return {"item": name, "ok": v["ok"], "why": v["why"], "by": v["by"], "skill": "into_cup", "score": score, "predicted": pre,
                "cup_xy": cxy.round(4).tolist(), "item_top": it["top"], "verify_conf": (v.get("llm") or {}).get("confidence"), "tilt": plan["tilt"], "d": plan["d"], "gap_mm": r.get("gap_mm")}
    # —— 立在台面上的：先竖起来，再挪回原位 ——
    out = {"item": name, "skill": "stand_up+move_standing"}
    if it["pose"] == "lying":
        plan, pulled = None, False
        hangs = float(h.get("hang", 0.0)) >= 0.9
        if name == "cleanser" and it.get("head_out") is None:
            return {**out, "ok": False, "why": "没看到：分不清洗面奶哪头是盖子，没有动手"}
        if name == "cleanser" and it.get("head_out") is False and not hangs:
            wall = belief_mod.box_limit(seen.get("box"), it["top"])
            tp = None if wall is None else plan_tilt_up(P, it["bottom"], it["top"], wall, length=INFO[name]["h"], grasp_z=h["grasp_z"])
            if tp is not None and tp["push"] <= 0.03:     # 只在盖子本来就挨着纸盒时用：离得远要推 8 cm，推不实（11-25 16:53 失败）
                # 盖子朝外、正对纸盒（11-25 换位后）：不调头，靠纸盒扳起来 —— 盖子顶住纸盒当支点，盖子朝下立着背靠纸盒
                say("act", f"{zh}盖子朝外、前面就是纸盒（{wall * 100:.0f} cm）→ 夹住封尾，往外推 {tp['push'] * 100:.1f} cm 让盖子顶住纸盒，"
                           f"再绕盖子扳起来（夹爪俯角到 {tp['end_pitch']}°，剩下约 {tp['slip_deg']}° 在放松的指间转过去）", stage="execute")
                r = tilt_up(arm, P, tp, force=h["force"], slip_force=float(h.get("right_force", 0.15)), tag=name + "_tu")
                seen["home"][name] = r.get("stand_xy") or tp["stand_xy"]
                _clear_view(arm, [seen["home"][name]])
                det, shot = belief_mod.look_at(arm, seen["home"][name], identify=True)
                after = {"items": {k: v for k, v in det.items() if not k.startswith("cup")}, "view_files": [shot]}
                it2 = after["items"].get(name)
                g_ok = bool(r.get("ok")) and not (it2 is not None and it2["pose"] == "lying")
                v = judge.verify(name, "stand_up", {"ok": g_ok, "why": "" if g_ok else (r.get("why") or "没立住")}, settings=SETTINGS,
                                 views=views(after) if WRIST() else None)
                belief_mod.cache_set(name, {"pose": "standing", "xy": list(seen["home"][name]), "dist_to_home": 0.0} if v["ok"] else None)
                if v["ok"]:
                    _placed(name, seen["home"][name] if it2 is None else it2["xy"])
                return {**out, "skill": "tilt_up", "ok": v["ok"], "why": v["why"] or ("" if v["ok"] else "没立住"), "by": v["by"],
                        "push": tp["push"], "end_pitch": tp["end_pitch"], "wall": round(wall, 3)}
            return {**out, "ok": False, "why": "规划不出来：洗面奶盖子朝外躺着。这台臂只能把朝外的那头立成朝上，盖子朝外时立起来会是倒的；调头动作还没学会。"
                                              "请摆成盖子朝机械臂（封尾朝外）"}
        if hangs and it.get("head_out") is False:
            # 会在指间垂下来的东西不用调头：直接夹「该朝上的那头」（这时它朝着底座），提起来它自己垂成对的朝向。
            # 那一头的位置：从朝外端（看得全、可信）沿轴往回量实物长度。离底座太近夹不到（< 16 cm）就先整体往外推开再来。
            it = {**it, "top": it["bottom"], "bottom": it["top"], "head_out": True, "swapped": True}
            if float(np.linalg.norm(it["top"])) < 0.16:
                c0 = (np.array(it["top"]) + it["bottom"]) / 2
                to = c0 / np.linalg.norm(c0) * 0.25
                say("act", f"{zh}要夹的那头离底座只有 {np.linalg.norm(it['top']) * 100:.0f} cm，夹不到 → 先把它往外挪到 ({to[0]:.2f}, {to[1]:.2f})", stage="execute")
                pull_closer(arm, P, it["top"], it["bottom"], to, force=h["force"], payload=h["payload"], grasp_z=h["grasp_z"], tag=name + "_out")
                it2 = look(arm=arm, focus=[name])["items"].get(name)
                if it2 is None or it2.get("pose") != "lying":
                    return {**out, "ok": False, "why": "没看到：往外挪了之后找不到它了"}
                it2 = _fix_length(it2, INFO[name]["h"]) if it2.get("cut") else it2
                it = {**it2, "top": it2["bottom"], "bottom": it2["top"], "head_out": True, "swapped": True}
            say("think", f"{zh}该朝上的那头朝着机械臂：不调头，直接夹那一头提起来，让它自己垂正", stage="reason")
        for _ in range(4):                              # 调头 / 拉近之后重新看、重新规划，最多折腾三次
            if it.get("head_out") is False:
                tp = plan_turn(P, it["bottom"], it["top"], 180, grasp_z=h["grasp_z"])
                if tp is None:
                    return {**out, "ok": False, "why": "头朝着机械臂躺的，竖起来会倒立；调头也规划不出来"}
                say("act", f"{zh}：该朝上的那头朝着机械臂 → 夹中段提起，绕竖直轴转 {tp['deg']}°，放下再看", stage="execute")
                turn_lying(arm, P, tp, force=h["force"], payload=h["payload"], tag=name + "_turn")
            else:
                # 直接竖到原位（一气呵成）；到原位的路走不通再退回「原地竖起来、之后再挪」
                tgt, pulled_in, lim = belief_mod.keep_off_box(seen.get("box"), seen["home"][name], INFO[name]["w"] / 2)
                if pulled_in > 0.003:
                    say("think", f"{zh}的落点离纸盒边只有 {lim * 100:.1f} cm → 挪开 {pulled_in * 100:.1f} cm，到 ({tgt[0]:.3f}, {tgt[1]:.3f})", stage="reason")
                    seen["home"][name] = tgt.round(4).tolist()
                plan = plan_stand_at(P, it["bottom"], it["top"], h["stand_len"], seen["home"][name], from_top=h["from_top"],
                                     grasp_z=h["grasp_z"], plows=h.get("plows", (18, 22, 26, 30)), hang=float(h.get("hang", 0.0)),
                                     box=seen.get("box"), lead=float(h.get("lead", 0.0)), side=float(h.get("side", 0.0)),
                                     lower=float(h.get("lower", 0.0)))
                for back in ((0.03, 0.05, 0.07) if (plan is None and seen.get("box")) else ()):
                    # 怎么放夹爪都会碰纸盒：落点往底座这边收一点再试（宁可不在一条线上，也不碰纸盒）
                    t2 = np.array(seen["home"][name]) * (1 - back / np.linalg.norm(seen["home"][name]))
                    plan = plan_stand_at(P, it["bottom"], it["top"], h["stand_len"], t2, from_top=h["from_top"], grasp_z=h["grasp_z"],
                                         plows=h.get("plows", (18, 22, 26, 30)), hang=float(h.get("hang", 0.0)), box=seen.get("box"))
                    if plan is not None:
                        say("think", f"{zh}在原位放会让夹爪碰到纸盒 → 落点往回收 {back * 100:.0f} cm", stage="reason")
                        seen["home"][name] = t2.round(4).tolist()
                        break
                if plan is None and pulled:
                    plan = plan_stand_up(P, it["bottom"], it["top"], h["stand_len"], from_top=h["from_top"], drs=(0.0, 0.03, -0.03, 0.06, 0.09),
                                         grasp_z=h["grasp_z"], plows=h.get("plows", (18, 22, 26, 30)))
                if plan is not None and h.get("upright"):
                    # 夹死的东西（洗面奶）：换臂型，竖直对准落脚点再直着往下放。旁边立着的东西挡手（洗手液先立好了）时找不到解，退回原来的斜放 + 转正
                    av_u = _avoid(seen, held, name)
                    upr = plan_upright(P, plan, seen["home"][name], av_u)
                    ncup = seen["cups"].get(NEIGHBOUR.get(name) or "") or {}
                    if upr is None and plan.get("side") and ncup.get("xy") is not None:
                        # 侧向补偿让手更贴近旁边的杯子，过不了碰撞检查：落点沿着这一排往远离杯子的方向让 0.5 / 1 / 1.5 cm（前后位置不变）；
                        # 还不行就不补侧向（和之前一样）
                        home0 = np.array(seen["home"][name], float)
                        sgn = 1.0 if home0[1] > ncup["xy"][1] else -1.0
                        for dy, sd in ((0.005, plan["side"]), (0.010, plan["side"]), (0.015, plan["side"]), (0.0, 0.0)):
                            f2 = home0 + [0.0, sgn * dy]
                            p2 = plan_stand_at(P, it["bottom"], it["top"], h["stand_len"], f2, from_top=h["from_top"], grasp_z=h["grasp_z"],
                                               plows=h.get("plows", (18, 22, 26, 30)), hang=float(h.get("hang", 0.0)), box=seen.get("box"),
                                               lead=float(h.get("lead", 0.0)), side=sd, lower=float(h.get("lower", 0.0)))
                            u2 = None if p2 is None else plan_upright(P, p2, f2, av_u)
                            if u2 is not None:
                                plan, upr = p2, u2
                                seen["home"][name] = f2.round(4).tolist()
                                if dy:
                                    say("think", f"{zh}：照原落点放，松手时张开的手指离{INFO[NEIGHBOUR[name]]['zh']}不到安全距离 → 落点沿这一排让开 {dy * 100:.1f} cm", stage="reason")
                                break
                    if upr is not None:
                        plan["upright"] = upr
                        say("think", f"{zh}：换成肘朝侧面的臂型，物品离竖直 {upr['tilt']}°，竖直对准落脚点后直着往下放（整条路已过碰撞检查：台面、两侧墙、杯子和立着的东西）", stage="reason")
                        break
                    say("think", f"{zh}：竖直放的路被旁边立着的东西挡住了，退回斜着触台再转正", stage="reason")
                if plan is not None and plan["arc_ok"] and (plan["tilt"] <= (45 if h.get("right", True) else 32) or pulled):   # 会转正的不用为了角度先拉近（操作者 11-25：第一次夹起来就能放）
                    break                               # 拉近过一次就不再挑：剩下的角度交给 place_upright 转正
                c = (np.array(it["top"]) + it["bottom"]) / 2
                to = c / np.linalg.norm(c) * 0.24
                others = [np.array(o["xy"]) for n2, o in seen["items"].items() if n2 != name and o.get("pose") == "lying"]
                others += [np.array(cc["xy"]) for cc in seen["cups"].values()]
                for a in (0.0, 0.25, -0.25, 0.5, -0.5):                # 落点 12 cm 内有别的东西就沿圆周挪开（11-23 把洗手液拉到了黑牙刷上）
                    ca, sa = math.cos(a), math.sin(a)
                    t2 = np.array([ca * to[0] - sa * to[1], sa * to[0] + ca * to[1]])
                    if all(np.linalg.norm(t2 - o) > 0.12 for o in others):
                        to = t2
                        break
                say("act", f"{zh}：离得太远，好的抓取角度够不到 → 先夹住拉近到 ({to[0]:.2f}, {to[1]:.2f}) 再看", stage="execute")
                if pulled:
                    break
                pulled = True
                if not pull_closer(arm, P, it["bottom"], it["top"], to, force=h["force"], payload=h["payload"], grasp_z=h["grasp_z"], tag=name + "_pc").get("ok"):
                    break
                plan = None
            _clear_view(arm)                            # 挪过之后重新看：先第三视角，认不到再用腕部相机
            it2 = look(arm=arm, focus=[name])["items"].get(name)
            if it2 is None or it2.get("pose") != "lying":
                it2 = look_wrist(arm, name)
                it2 = None if it2 is None else _fix_length(it2, h["stand_len"])
            if it2 is None:
                break
            it = it2
        if plan is None:
            return {**out, "ok": False, "why": "竖起来的整条路规划不出来"}
        say("act", f"{zh}：顶抓靠朝外端 → 提起 → 转竖 → 平移到 ({seen['home'][name][0]:.2f}, {seen['home'][name][1]:.2f}) 上方 → "
            + ("竖直对准 → 直着放到台面 → 松手 → 水平后撤" if plan.get("upright") else "竖直放到台面 → 松手" if plan.get("hang", 0) >= 0.9
               else f"慢放触台（还斜 {plan['tilt']}°）→ 绕落脚点转正 → 慢慢松手"), stage="execute")
        r = stand_up(arm, P, plan, force=h["force"], payload=h["payload"], tag=name, right=h.get("right", True), hang_force=h.get("hang_force"), right_force=float(h.get("right_force", 0.3)),
                     measure=None if WRIST() else (lambda foot: tilt_in_scene(name, foot)))
        _clear_view(arm, [r["stand_xy"]] if r.get("stand_xy") else None)
        geo = None
        if FAST and WRIST() and name == "cleanser" and r.get("ok"):
            # 洗面奶：换两个位置各看一眼，用视差定立没立住（从上往下拍，立着的软管看起来和躺着的一样，看图会判错）
            sc = belief_mod.stand_check(arm, name)
            after = {"items": {}, "view_files": sc["files"]}
            before = None
            if sc["pose"] is not None:
                note = (f"两个视角里它的上端投到台面上差 {sc['disc'] * 100:.1f} cm（躺着的东西差不到 2.5 cm，立着的超过 4.5 cm）→ "
                        + ("是立着的" if sc["pose"] == "standing" else "是躺着的"))
                say("observe", f"{zh}：{note}", stage="verify", confidence=0.9)
                geo = {"ok": sc["pose"] == "standing", "why": "" if sc["pose"] == "standing" else "没立住（两个视角的视差）", "strong": True, "note": note}
                if sc["pose"] == "standing":
                    after["items"][name] = {"pose": "standing", "xy": sc["xy"],
                                            "dist_to_home": round(float(np.linalg.norm(np.array(sc["xy"]) - seen["home"][name])), 3)}
        elif FAST:
            det, shot = belief_mod.look_at(arm, seen["home"][name], identify=True)
            after = {"items": {k: v for k, v in det.items() if not k.startswith("cup")}, "view_files": [shot]}
            before = None
        else:
            after = look(arm=arm)
        it = after["items"].get(name)
        g_ok = bool(r.get("ok")) and not (it is not None and it["pose"] == "lying")
        if geo is None:
            geo = {"ok": bool(g_ok), "why": "" if g_ok else (r.get("why") or "没立住")}
        v = judge.verify(name, "stand_up", geo, settings=SETTINGS, before=before, views=views(after) if WRIST() else None)
        if v["ok"] and it is not None and it["pose"] == "standing":
            out["dist_cm"] = round(float(np.linalg.norm(np.array(it["xy"]) - seen["home"][name])) * 100, 1)
        out["by"] = v["by"]
        if not v["ok"]:
            belief_mod.cache_set(name, None)            # 没立住：它现在在哪不知道了，重试之前必须重新看（11-26：重试时照着开头的位置去夹，夹了个空）
            return {**out, "ok": False, "why": v["why"] or "没立住", "stage": "stand_up"}
        belief_mod.cache_set(name, None if not v["ok"] else
                             {"pose": "standing", "xy": list(seen["home"][name]) if it is None else it["xy"], "dist_to_home": 0.0})
        _placed(name, seen["home"][name] if it is None else it["xy"])
        if "foot" in plan:                              # 是直接竖到原位的：不用再挪
            say("observe", f"{zh}立在原位了", stage="verify")
            return {**out, "skill": "stand_at", "ok": True, "why": "", "tilt": plan["tilt"], "seen_tilt": r.get("seen_tilt")}
        if it is None or it["pose"] != "standing":
            # 立着的瓶子在第三视角里还认不稳（11-23）：台面上已经找不到躺着的它 = 立住了，但位置没法核实，这一轮先不挪
            say("observe", f"{zh}立住了（台面上已经没有躺着的它）；立着的位置认不准，先不挪回原位", stage="verify")
            return {**out, "ok": True, "why": "立住了，没挪回原位（立着时的位置认不准）"}
        say("observe", f"{zh}立住了，离原位 {it['dist_to_home'] * 100:.0f} cm", stage="verify")
    if it["dist_to_home"] > 0.03:
        m = h["move"]
        say("act", f"{zh}：斜抓上部，提起平移回原位，触台放下", stage="execute")
        r = move_standing(arm, P, it["xy"], m["z_top"], m["width"], seen["home"][name], force=h["force"], below_top=m["below_top"],
                          payload=h["payload"], tag=name + "_mv", retreat=m["retreat"])
        _clear_view(arm)
        after = look(arm=arm)
        it2 = after["items"].get(name)
        g_ok = bool(r.get("ok")) and it2 is not None and it2["pose"] == "standing"
        v = judge.verify(name, "move_standing", {"ok": bool(g_ok), "why": "" if g_ok else (r.get("why") or "挪的时候倒了")}, settings=SETTINGS, before=before,
                         views=views(after) if WRIST() else None)
        out["by"] = v["by"]
        if not v["ok"]:
            return {**out, "ok": False, "why": v["why"] or "挪的时候倒了", "stage": "move"}
        if it2 is not None:
            out["dist_cm"] = round(it2["dist_to_home"] * 100, 1)
        _placed(name, seen["home"][name] if it2 is None else it2["xy"])
    return {**out, "ok": True, "why": ""}


def configure(wf: dict | None = None) -> tuple[dict, list[str], int]:
    """把 config/workflow.json 灌进各模块（物品参数、设置），返回 (工作流, 启用的顺序, 重试次数)。LangGraph 图和 tidy run 都用它。"""
    global HOT
    from . import workflow
    wf = wf or workflow.load()
    bad = workflow.validate(wf)
    if bad:
        raise SystemExit("config/workflow.json 有问题：" + "；".join(bad))
    for n, it in wf["items"].items():               # 工作流里的参数盖过代码里的默认值
        if n in HANDLING:
            HANDLING[n].update({k: (tuple(v) if isinstance(v, list) else v) for k, v in it.items()
                                if k in ("grasp_z", "from_top", "force", "payload", "touch", "plows", "right", "stand_len", "hang", "hang_force", "right_force", "aim_out", "upright", "lead", "lower", "side")})
            if "gap_mm" in it:
                GAP_MM[n] = tuple(it["gap_mm"])
    HOT = wf["settings"].get("rest_temp_c", HOT)
    SETTINGS.clear()
    SETTINGS.update(wf["settings"])
    order = [n for n in wf["order"] if wf["items"][n].get("enabled", True)]
    return wf, order, int(wf["settings"].get("retries", 1))


def plan_steps(names: list[str]) -> list[dict]:
    return [{"step": k + 1, "item": n, "lesson": "-", "status": "todo", "why": "",
             "action": "放进杯子" if "brush" in n or n == "toothpaste" else "竖到原位"} for k, n in enumerate(names)]


def run(names=None) -> list[dict]:
    read_memory()                                        # 没有记忆地图就在动手前停下，报怎么生成
    wf, order, retries = configure()
    say("info", f"工作流 v{wf.get('version')}：顺序 {' → '.join(INFO[n]['zh'] for n in order)}，失败重试 {retries} 次，复看 = {'模型看图（拿不准问人）' if SETTINGS.get('verify') == 'llm' else '几何'}", stage="reason")
    names = [n for n in (names or order) if n in HANDLING]
    P = Planner()
    w = World.load()
    w.plan = plan_steps(names)
    w.goal = "阶段二：整理"
    w.publish()
    arm = ensure_arm()
    arm.set_speed(float(SETTINGS.get("speed", 0.25)))     # 峰值关节速度 rad/s：工作流里调
    held, results = {}, []
    try:
        _clear_view(arm)
        _cups_home(arm, P)
        queue, again = [(k + 1, n) for k, n in enumerate(names)], set()
        while queue:
            step, name = queue.pop(0)
            k = step - 1
            arm = _cool(arm)
            w.step(k + 1, "doing")
            r = {}
            for attempt in range(1, retries + 2):       # 没成就重新看一眼再来一次（位置变了、夹滑了都靠这个兜）
                try:
                    r = do_item(arm, P, name, held)
                except Exception as e:                  # 一件出错不能让整轮停在半空
                    import traceback
                    traceback.print_exc()
                    r = {"item": name, "ok": False, "why": f"异常：{e}"}
                    if "FOC" in str(e) or "反馈" in str(e):
                        raise
                    try:
                        _clear_view(arm)
                    except Exception:
                        pass
                r["attempt"] = attempt
                if r["ok"] or any(k in str(r["why"]) for k in ("杯子", "没立着", "倒立", "规划不出来")):
                    break
                say("info", f"{INFO[name]['zh']}第 1 次没成（{r['why']}），重新看一眼再试", stage="verify")
                _log(r)
                arm = _cool(arm)
            # 没看到 / 规划不出来的，等别的东西挪走以后排到最后再来一次（被别的东西压着、挡着的情况）
            if not r["ok"] and name not in again and any(x in str(r["why"]) for x in ("没看到", "规划不出来")) and queue:
                again.add(name)
                queue.append((step, name))
                say("info", f"{INFO[name]['zh']}这会儿做不了（{r['why']}），排到最后再试", stage="reason")
                w.step(k + 1, "todo")
                continue
            results.append(r)
            _log(r)
            w.step(k + 1, "done" if r["ok"] else "failed", f"{INFO[name]['zh']}：{'完成' if r['ok'] else '没成 —— ' + str(r['why'])}")
            print(r, flush=True)
    finally:
        try:
            park(arm)
        except Exception as e:
            print("收回失败:", e)
    done = sum(r["ok"] for r in results)
    w.goal = f"整理结束：{done} / {len(results)} 件完成"
    w.publish()
    say("done", w.goal, stage="verify")
    return results
