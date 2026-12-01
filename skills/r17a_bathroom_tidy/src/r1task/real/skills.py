"""动作技能库。每个技能做一件事，分成两半：

    plan_xxx(P, …) -> dict | None      只算不动。整条路（去夹 → 提起 → 搬 → 放 → 后撤）任何一段解不出来就返回 None，
                                       并在 WHY 里留下每个夹法卡在哪一步；手和手里的东西对障碍的检查也在这里做。
    xxx(arm, P, plan, …) -> dict       只执行规划好的路。返回 {"ok": bool, "why": str, …}；ok 只表示动作做完了，
                                       成没成由复看决定（belief / judge）。关键位置 _snap() 拍一张腕部照片到 state/skill/。

坐标都在 base_link 系（物品在 -x 一侧，z 朝上，台面 z = views.TABLE_Z），长度单位米，角度除注明外是度。
`avoid` = 不能碰的圆柱 [(xy, 半径, 顶面 z[, 底面 z]), …]，由 tidy_run._avoid 给。

技能清单、前置条件、参数、失败方式、真机验证状态：docs/skills.zh.md（由 skill_catalog.py 生成，新技能要在那里登记）。
真机上试过什么、哪里失败、为什么：docs/lessons.zh.md。
"""
from __future__ import annotations

import math
import shutil
import time
from pathlib import Path

import numpy as np

from .motion import Planner, probe_down
from .scene import SCENE
from .views import TABLE_Z
from .world import say

SHOTS = Path("state/skill")
#: 夹口合到这以下才算抓空：软管的封尾被夹扁后只有 2~5 mm，按 6 mm 判会把「夹着」当成「掉了」（11-20）
EMPTY_GAP = 0.0012
BOX_H = 0.075           # 纸盒高度（估的，没量过）


def _snap(tag: str) -> None:
    SHOTS.mkdir(parents=True, exist_ok=True)
    shutil.copy("frames/wrist.jpg", SHOTS / f"{tag}.jpg")


def low_pose(q) -> np.ndarray:
    return np.array([q[0], 0.20, 0.0, 0.20, 0.0, -0.30, 0.0])


def plan_stand_at(P: Planner, bottom_xy, top_xy, length: float, foot_xy, from_top=(0.035, 0.05, 0.06), grasp_z: float = 0.019,
                  plows=(18, 22, 26, 30), clear: float = 0.12, hang: float = 0.0, box=None, lead: float = 0.0, side: float = 0.0,
                  lower: float = 0.0) -> dict | None:
    """躺着的东西直接竖到指定落脚点 foot_xy（一气呵成：抓 → 提 → 空中转竖 → 平移过去 → 下放），不再「先原地竖起来、再挪一次」。
    搬运时物品下端离台面 clear（越过杯子）。返回的计划和 plan_stand_up 同格式，stand_up() 直接执行。"""
    bottom, top, foot = np.asarray(bottom_xy, float), np.asarray(top_xy, float), np.asarray(foot_xy, float)
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    def yawf(xy):
        # 两指连线只要垂直于物品轴就行，工具朝 ax 还是 −ax 都一样：取离「从底座朝外」近的那个。
        # 这样朝上端在里侧（朝着底座）的东西也能直接夹（配合 hang：夹住该朝上的那头提起来，它自己垂成对的朝向）
        y = (math.atan2(ax[1], ax[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi
        return y - math.copysign(math.pi, y) if abs(y) > math.pi / 2 else y
    best = None
    for d in from_top:
        g_xy, L = top - d * ax, length - d
        for pitch in (85, 80, 75, 70, 65):
            q_g = P.reach([*g_xy, grasp_z + 0.0006 * max(0, 80 - pitch)], pitch, yawf(g_xy))
            if q_g is None:
                continue
            p_g, R = P.tcp(q_g)
            q_pre = next((qq for qq in (P.solve(p_g - R[:, 0] * back_, R, q_g) for back_ in (0.06, 0.04, 0.025)) if qq is not None), None)   # 俯角大时退 6 cm 解不出，退短一点也行
            up = P.line(q_g, p_g + [0, 0, 0.05], step=0.01)
            app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
            if up is None or app is None:
                continue
            for plow in plows:
                tilt = math.radians((plow + 90 - pitch) * (1.0 - hang))    # hang = 1：物品在指间垂着，下端就在夹点正下方（洗手液，11-24 侧面录像）
                z_touch = TABLE_Z + L * math.cos(tilt)
                z_hi = z_touch + clear
                rot = P.line(up[-1], [*g_xy, z_hi], R1=P.tool_frame(g_xy, plow, yawf(g_xy)), step=0.01)
                if rot is None:
                    continue
                # 斜着放的东西，夹点在落脚点外侧 L·sin(tilt)（洗面奶约 6 cm），再加指尖 3 cm：朝纸盒方向放就会伸进纸盒里
                # （11-25 操作者：夹爪往后太多，碰到箱子）。所以先试正对着放，碰纸盒就换成斜着 / 横着从侧面放（工具朝向偏 yaw）
                for yaw in (0.0, 0.3, -0.3, 0.6, -0.6, 1.0, -1.0, 1.4, -1.4):
                    R1 = P.tool_frame(foot, plow, yaw)
                    u = np.array([R1[0, 0], R1[1, 0]]) / np.hypot(R1[0, 0], R1[1, 0])
                    # lead：东西的下端实际落在夹点前方（沿夹爪朝向）多远。提起、转竖的过程中它在指间会滞后一个角度，
                    # 下端比「正下方」靠前 3~4 cm（11-26 回放量的：洗手液落点比目标远 4 cm，洗面奶 2.5 cm）→ 夹点往回收这么多
                    # side：下端落在夹点左边（沿夹爪朝向看，+ = 左）多远，同样从回放量出来
                    tgt = foot + u * (L * math.sin(tilt) - lead) - np.array([-u[1], u[0]]) * side
                    carry = P.line(rot[-1], [*tgt, z_hi], R1=R1, step=0.012)
                    if carry is None:
                        continue
                    down = P.line(carry[-1], [*tgt, z_touch + 0.03], step=0.006)
                    # 最后这一段要放到多低，在这里就验证走得通（lower = 比按长度算的再低多少）。11-26：执行时临时再往下加 1.2 cm，
                    # 超出了这里验证过的范围，有两轮解不出来 → 一点都没往下放，洗手液从 4.5 cm 高处松手，落点偏 2~3 cm
                    touch = None if down is None else P.line(down[-1], [*tgt, z_touch - max(0.006, lower)], step=0.002)
                    if touch is None or P.lowest(touch[-1], 0.04) < TABLE_Z + 0.004:
                        continue
                    if box is not None and len(box) >= 5:
                        from .belief import box_limit
                        pts = np.vstack([P.gripper_points(touch[-1], 0.03), P.palm_points(touch[-1])])
                        hit = False
                        for X in pts[pts[:, 2] < TABLE_Z + BOX_H + 0.01]:        # 只算比纸盒顶低的点（指尖）；掌根从纸盒上方过
                            lim = box_limit(box, X[:2])
                            if lim is not None and float(np.linalg.norm(X[:2])) > lim - 0.008:
                                hit = True
                                break
                        if hit:
                            continue
                    arc = P.line(touch[-1], [*foot, TABLE_Z + L + 0.001], step=0.01)
                    cand = {"d": d, "L": L, "pitch": pitch, "plow": plow, "dr": 0.0, "yaw": yaw, "q_g": q_g, "q_pre": q_pre, "arc_ok": arc is not None,
                            "app": app, "up": up, "rot": rot + carry + down, "g_xy": g_xy, "ax": ax, "tilt": round(math.degrees(tilt)),
                            "foot": foot, "hang": hang, "lead": lead, "side": side, "lower": lower}
                    key = (arc is None, cand["tilt"])          # 先要转正的弧走得通，再挑物品斜得最少的
                    if best is None or key < best[0]:
                        best = (key, cand)
                    break
                if best is not None and not best[0][0]:
                    break                                   # 这个抓取俯角下 plow 从小到大，第一个走得通的就是最小的
    return None if best is None else best[1]


#: 台面两侧的墙（11-26 从腕部画面量的）：侧墙 y ≈ −0.295，后墙 x ≈ −0.63。手臂任何一点都不许越过这两条线（留 5 cm）
WALL_Y_MIN, WALL_X_MIN = float(SCENE["walls"]["y_min"]), float(SCENE["walls"]["x_min"])      # config/scene.json
#: 一排东西后面新放的白色方台 + 绿筐（11-26 11:00 从腕部画面量的）：正面贴台的那条边过 (-0.405, -0.218) 和 (-0.451, 0.066)，高 20 cm 左右。
#: 写成半平面 n·p ≥ c（留 3 cm），只管 z < 台面 + 0.28 的点。它离洗手液 / 洗面奶的落位有 10 cm
BLOCKS = [(tuple(b["normal"]), float(b["offset"]), float(b["height"])) for b in SCENE["blocks"]]       # config/scene.json


def sweep_ok(P: Planner, qa, qb, avoid=None, o_dir=None, L: float = 0.0, n: int = 30, floor: float = 0.05, arm_extra: float = 0.04) -> bool:
    """关节空间从 qa 直线插到 qb，一路上安不安全：手臂 / 夹爪 / 手里的东西都离台面够高、不进墙、不碰 avoid 里的东西。
    o_dir = 手里东西从夹点伸出去的方向（工具系），L = 伸出去多长。"""
    qa, qb = np.asarray(qa, float), np.asarray(qb, float)
    for t in np.linspace(0.0, 1.0, n):
        q = qa + (qb - qa) * t
        p, R = P.tcp(q)
        arm_pts = P.arm_points(q)
        hand = np.vstack([P.gripper_points(q, 0.04), P.palm_points(q)])
        pts = np.vstack([arm_pts, hand])
        if hand[:, 2].min() < TABLE_Z + floor or arm_pts[:, 2].min() < TABLE_Z + floor + arm_extra:      # 臂上的点是连杆中心，连杆自己还有 3.5 cm 粗
            return False
        if pts[:, 1].min() < WALL_Y_MIN or pts[:, 0].min() < WALL_X_MIN:
            return False
        if any((pts[pts[:, 2] < TABLE_Z + zmax][:, :2] @ np.array(n_) < c_).any() for n_, c_, zmax in BLOCKS):
            return False
        item = np.zeros((0, 3)) if o_dir is None else np.array([p + R @ o_dir * L * f for f in (0.5, 1.0)])
        if len(item) and item[:, 2].min() < TABLE_Z + 0.03:
            return False
        if avoid and hand_hits(P, q, avoid):
            return False
        for xy, r, top, *_ in (avoid or []):
            for X, pad in ((arm_pts, 0.05), (item, 0.01)):
                low = X[X[:, 2] < top + pad] if len(X) else X
                if len(low) and (np.linalg.norm(low[:, :2] - np.asarray(xy, float), axis=1) < r + pad).any():
                    return False
    return True


def plan_upright(P: Planner, plan: dict, foot_xy, avoid=None, clear: float = 0.10) -> dict | None:
    """夹死的东西（洗面奶）真正竖直着放。
    平常的臂型（肘朝上）在夹点高 11 cm 的地方工具最多放平到俯 20°，加上抓取时工具不是正朝下，物品要斜 25~40°，只能斜着触台再靠打滑转正，
    成不成看运气（11-25 / 11-26 约一半）。换一种臂型就做得到：大臂滚转 J3 ≈ 80~100°、小臂滚转 J5 ≈ −75~−90°，整条臂摊在一个接近水平的面里
    （肘伸到底座侧面），工具可以放平甚至上翘 —— 物品竖直对准落脚点，再直着往下放（操作者 11-26）。
    整条路：提高 → 关节空间换臂型到落脚点上方 → 直着下放 → 松手 → 水平后撤 → 抬起 → 换回平常的臂型。每一段都过安全检查。"""
    from .link import LIMITS
    foot = np.asarray(foot_xy, float)
    q_g, L, ax = plan["q_g"], plan["L"], np.asarray(plan["ax"], float)
    p_g, R_g = P.tcp(q_g)
    o_cap = R_g.T @ np.array([*(-ax), 0.0])                 # 夹点 → 朝下那头（盖子）的方向，工具系
    q_up = plan["up"][-1]
    p_up, _ = P.tcp(q_up)
    lift = next((seg for seg in (P.line(q_up, p_up + [0, 0, dz], step=0.015) for dz in (0.14, 0.10, 0.06)) if seg is not None), [q_up])
    q_from = lift[-1]
    az = math.atan2(foot[1], -foot[0])
    hi = np.array([az, 0.9, 0.0, 0.9, 0.0, -0.6, 0.0])      # 放完回到的平常臂型（抬高的俯视位）
    best = None
    for yaw in (0.0, -0.3, 0.3, -0.6, 0.6, 0.9, -0.9):
        for plow in np.arange(plan["pitch"] - 96.0, plan["pitch"] - 83.0, 2.0):
            R1 = P.tool_frame(foot, plow, yaw)
            dv = R1 @ o_cap
            tilt = math.degrees(math.acos(float(np.clip(-dv[2], -1.0, 1.0))))
            if tilt > 3.0:
                continue
            u = np.array([R1[0, 0], R1[1, 0]]) / np.hypot(R1[0, 0], R1[1, 0])
            tcp_lo = np.array([*(foot - dv[:2] * L - u * float(plan.get("lead", 0.0)) - np.array([-u[1], u[0]]) * float(plan.get("side", 0.0))),
                               TABLE_Z - L * dv[2] + 0.001])
            tcp_hi = tcp_lo + [0, 0, clear]
            seeds = [np.array([az + 1.6, j2, j3, 0.5, -1.57, 0.3, 1.2]) for j3 in (1.3, 1.7, 0.9) for j2 in (0.3, 0.7, 1.1)]
            seeds += [np.array([az + 1.4, j2, j3, 0.4, 1.57, 0.5, -1.2]) for j3 in (1.3, 1.5) for j2 in (2.5, 2.9)]     # 另一族：大臂从后上方绕过来
            for seed in seeds:
                if True:
                    q = P.solve(tcp_hi, R1, seed)
                    if q is None or (q < LIMITS[:, 0] + 0.08).any() or (q > LIMITS[:, 1] - 0.08).any():
                        continue
                    down = P.line(q, tcp_lo, step=0.006)
                    back = None if down is None else P.line(down[-1], tcp_lo - [*(u * 0.08), 0.0], step=0.01)
                    up2 = None if back is None else P.line(back[-1], P.tcp(back[-1])[0] + [0, 0, 0.12], step=0.02)
                    if up2 is None:
                        continue
                    # 最后往下放、后撤这一小段贴着台面走：臂（连杆中心）离台面 ≥ 6 cm、掌根 ≥ 4 cm 就行
                    if not all(sweep_ok(P, a_, b_, avoid, n=2, floor=0.04, arm_extra=0.02) for a_, b_ in zip([*down, *back], [*down[1:], *back, up2[-1]])):
                        continue
                    if not sweep_ok(P, q_from, q, avoid, o_cap, L) or not sweep_ok(P, up2[-1], hi, avoid):
                        continue
                    cost = float(np.abs(q - q_from).max())
                    if best is None or cost < best[0]:
                        best = (cost, {"lift": lift, "trans": [q_from + (q - q_from) * t for t in np.linspace(0, 1, 9)[1:]], "down": down, "back": back,
                                       "up": up2, "home": [up2[-1] + (hi - up2[-1]) * t for t in np.linspace(0, 1, 9)[1:]],
                                       "yaw": yaw, "plow": float(plow), "tilt": round(tilt, 1), "foot": foot.round(4).tolist(), "dq": round(cost, 2)})
    return None if best is None else best[1]


def place_vertical(arm, P: Planner, up: dict, tag: str = "pv", dry: float = 0.0) -> dict:
    """执行 plan_upright：手里已经夹着东西、提起了 5 cm。dry > 0 = 空跑（不夹东西），下放时离台面留 dry 米。"""
    speed = arm.speed
    arm.follow(up["lift"])
    arm.follow(up["trans"], tol=0.08)                       # 换臂型：关节空间直线，末端到位后会重新修一次重力补偿
    _snap(f"{tag}_1over")
    down = up["down"][: max(1, len(up["down"]) - int(round(dry / 0.006)))] if dry else up["down"]
    arm.set_speed(min(speed, 0.10))                        # 最后这一段慢慢放
    try:
        arm.follow(down, trim=False, tol=0.12)
    finally:
        arm.set_speed(speed)
    time.sleep(0.3)
    _snap(f"{tag}_2down")
    arm.payload_kg = 0
    arm.grip(0.078, speed=1.2)                            # 慢慢松开
    time.sleep(0.6)
    _snap(f"{tag}_3open")
    arm.follow([down[-1], *up["back"]] if dry else up["back"])
    arm.follow(up["up"])
    arm.follow(up["home"], tol=0.08)
    return {"ok": True, "stand_xy": up["foot"], "tilt": up["tilt"]}


def plan_stand_up(P: Planner, bottom_xy, top_xy, length: float, from_top=(0.035, 0.05, 0.06),
                  drs=(0.0, 0.03, -0.03, 0.06), grasp_z: float = 0.019, plows=(18, 22, 26, 30)) -> dict | None:
    """躺着的细长物（bottom 端朝底座、top 端朝外）竖起来的完整计划。
    顶抓靠 top 端 → 提 5 cm → 绕两指连线把工具从俯 75~80° 转到 18~30°（物品跟着从水平转到离竖直同样的角度）→ 下探。"""
    bottom, top = np.asarray(bottom_xy, float), np.asarray(top_xy, float)
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    yawf = lambda xy: (math.atan2(ax[1], ax[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi
    fallback = None
    for d in from_top:
        g_xy, L = top - d * ax, length - d
        for pitch in (85, 80, 75, 70, 65):
            q_g = P.reach([*g_xy, grasp_z + 0.0006 * max(0, 80 - pitch)], pitch, yawf(g_xy))
            if q_g is None:
                continue
            p_g, R = P.tcp(q_g)
            q_pre = P.solve(p_g - R[:, 0] * 0.06, R, q_g)
            up = P.line(q_g, p_g + [0, 0, 0.05], step=0.01)
            app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
            if up is None or app is None:
                continue
            best = None
            for plow in plows:
                tilt = math.radians(plow + 90 - pitch)      # 物品离竖直的角度：抓时工具差 (90−pitch) 没朝正下，放时工具还俯着 plow
                for dr in drs:
                    tgt = g_xy + dr * ax
                    p1 = np.array([*tgt, TABLE_Z + L * math.cos(tilt) + 0.03])
                    rot = P.line(up[-1], p1, R1=P.tool_frame(tgt, plow, yawf(tgt)), step=0.01)
                    if rot is None:
                        continue
                    down = P.line(rot[-1], p1 - [0, 0, 0.036], step=0.002)      # 只要能放到触台（p1 在触台高度上方 3 cm）；再往下这个俯角解不出来
                    if down is None:
                        continue
                    # 触台后要沿弧把它转正（place_upright）：这段弧也得走得通，走不通的落点排在后面
                    pt, Rt = P.tcp(down[-1])
                    u = np.array([Rt[0, 0], Rt[1, 0]]) / np.hypot(Rt[0, 0], Rt[1, 0])
                    foot = pt[:2] - u * L * math.sin(tilt)
                    arc = P.line(down[-1], [*foot, TABLE_Z + L + 0.001], step=0.01)
                    cand = {"d": d, "L": L, "pitch": pitch, "plow": plow, "dr": dr, "q_g": q_g, "q_pre": q_pre, "arc_ok": arc is not None,
                            "app": app, "up": up, "rot": rot, "g_xy": g_xy, "ax": ax, "tilt": round(math.degrees(tilt))}
                    if arc is not None:
                        return cand
                    best = best or cand
            if best is not None:
                fallback = fallback or best
    return fallback
    return None


def stand_up(arm, P: Planner, plan: dict, force: float = 0.5, payload: float = 0.12, tag: str = "su", right: bool = True,
             measure=None, hang_force: float | None = None, right_force: float = 0.3) -> dict:  # noqa: C901
    """执行 plan_stand_up 的计划。返回 {ok, why, ...}；ok 只表示动作做完了，立没立住要再看。"""
    arm.grip(0.078)
    arm.move(low_pose(plan["q_pre"]))
    arm.move(plan["q_pre"])
    arm.follow(plan["app"])
    time.sleep(0.2)
    _snap(f"{tag}_1at")
    gap = arm.grasp(force=force)
    _snap(f"{tag}_2closed")
    if gap < EMPTY_GAP:
        arm.grip(0.078)
        return {"ok": False, "why": "抓空（夹口合到 0）"}
    arm.payload_kg = payload
    arm.follow(plan["up"])
    if arm.gap < EMPTY_GAP:
        arm.payload_kg = 0
        return {"ok": False, "why": "提起时掉了"}
    if plan.get("upright"):                               # 竖直对准再往下放（换臂型）
        return place_vertical(arm, P, plan["upright"], tag=tag)
    arm.follow(plan["rot"])
    time.sleep(0.3)
    _snap(f"{tag}_3rot")
    if hang_force is not None and arm.gap >= EMPTY_GAP:  # 让它垂直：夹力一级一级放松，每级上下轻晃一下，让重的那头（盖子）绕两指连线转下去
        q0 = arm.q
        p0, R0 = P.tcp(q0)
        f = force
        while True:
            f = max(hang_force, f - 0.07)
            arm.squeeze(f)
            for dz in (0.012, 0.0):
                qq = P.solve(p0 + [0, 0, dz], R0, q0)
                if qq is not None:
                    arm.move(qq, settle_s=0.05, trim=False, tol=0.1)
            time.sleep(0.3)
            if f <= hang_force or arm.gap < EMPTY_GAP:
                break
        time.sleep(0.4)
        _snap(f"{tag}_3hang")
    if arm.gap < EMPTY_GAP:                              # 路上滑掉了：别空着手把后面的动作做完（11-25 洗手液）
        arm.payload_kg = 0
        arm.grip(0.078)
        return {"ok": False, "why": "路上掉了（夹口合到 0）"}
    return place_upright(arm, P, plan, force=force, tag=tag, right=right, measure=measure, right_force=right_force)


def place_upright(arm, P: Planner, plan: dict, force: float = 0.5, tag: str = "su", right: bool = True, measure=None,
                  right_force: float = 0.3) -> dict:
    """竖直放置：手里斜夹着一件东西（top 端朝上）→ 下探到触台 → 以落脚点为轴把它转正（修残差）→ 松开 → 后撤。

    物品离竖直的角度 = 工具俯角 + (90° − 抓取时的俯角)：抓的时候工具不是正朝下（只做得到 75~85°），
    放的时候工具又放不平（夹点高 11 cm 处最小俯角 20°），两头加起来有 25~35°，朝外斜 —— 不修就松手必倒（11-23 洗面奶）。
    修法：放松夹力，夹点沿着以落脚点为圆心的弧往回（朝底座）走，底被台面顶住，物品在两指之间转正。"""
    speed = arm.speed
    arm.set_speed(0.06)
    hit = None
    hang = float(plan.get("hang", 0.0))
    if hang >= 0.9:
        # 垂着的东西：已经是竖直的，不用触台探测（它在指间会转，顶不出力来）也不用转正 —— 直着放到离台面 3 mm，松手
        q0 = arm.q
        p0, _ = P.tcp(q0)
        # lower：再往下多放这么多再松手（垂着的东西在指间是斜的，竖直方向比按长度算的短；操作者 11-26：放的时候再低一点）
        seg = None
        for less in (0.0, 0.006, 0.012, 0.02, 0.03):        # 放到最低解不出来就少放一点，不能一点都不往下放就松手
            seg = P.line(q0, [p0[0], p0[1], TABLE_Z + plan["L"] + 0.003 - float(plan.get("lower", 0.0)) + less], step=0.003)
            if seg:
                break
        if seg:
            arm.follow(seg, trim=False, tol=0.12)
        hit, right = True, False
    for depth in (() if hang >= 0.9 else (0.10, 0.08, 0.06, 0.045, 0.036)):  # 往下能走多深看当时的臂型：解不出来就少走一点
        try:
            hit = probe_down(arm, P, max_down=depth, step=0.002, retract=False, thresh_nm=0.8, log=lambda *_: None)
            break
        except RuntimeError as e:
            if "探测路径" not in str(e):
                raise
    _snap(f"{tag}_4down")
    q = arm.q
    p, R = P.tcp(q)
    u = np.array([R[0, 0], R[1, 0], 0.0])
    u /= np.linalg.norm(u)
    tool = math.degrees(math.asin(-R[2, 0]))
    tilt = (tool + (90.0 - plan.get("pitch", 90.0))) * (1.0 - hang)     # 物品离竖直的角度（朝外斜）；垂着的 = 0
    Lg = ((p[2] - TABLE_Z) / math.cos(math.radians(tilt))) if hit else plan["L"]        # 夹点到落脚点的距离
    foot = p[:2] - u[:2] * Lg * math.sin(math.radians(tilt))
    left = tilt
    if right:
        # 转正时的夹力：底已经被台面托住，夹力只要够把它扶住。夹得紧（0.3）软管转不动、被压弯（11-23 / 11-25 洗面奶）；
        # 放到 right_force（洗面奶 0.12，接近夹爪自己的摩擦）让它能在指间转
        arm.squeeze(right_force)
        # 多转 3°：软管有回弹，松手后会往原来斜的方向（朝外）弹回去一点
        for th in [float(t) for t in np.arange(tilt - 4.0, -2.9, -4.0)] + [-3.0]:
            tgt = np.array([*(foot + u[:2] * Lg * math.sin(math.radians(th))), TABLE_Z + Lg * math.cos(math.radians(th)) + 0.001])
            seg = P.line(q, tgt, step=0.004)
            for more in (4, 8, 12, 16):                      # 腕俯仰顶到限位就让工具多俯一点（物品反正是在指间转，工具的俯角不用保持）
                if seg is not None:
                    break
                seg = P.line(q, tgt, R1=P.tool_frame(tgt[:2], tool + more, math.atan2(u[1], u[0]) - math.atan2(tgt[1], tgt[0])), step=0.004)
            if seg is None:
                break
            for qq in seg:
                arm.move(qq, settle_s=0.05, trim=False, tol=0.12)
            q, left = seg[-1], th
            if arm.gap < EMPTY_GAP:                          # 转的时候从指间滑掉了
                break
    # 闭环：竖直说的是物品，不是夹爪。上面的角度是按「物品和夹爪刚性相连」推出来的，物品在指间滑过、软管弯了都会不准，
    # 所以松手前让相机量一下物品本身还斜多少（measure(落脚点) → 朝外为正的度数），再沿弧补，最多补两次。
    seen_tilt = []
    for _ in range(2 if (right and measure is not None) else 0):
        time.sleep(0.4)
        t = measure(foot)
        seen_tilt.append(None if t is None else round(float(t), 1))
        if t is None or abs(t) < 5:
            break
        p_now, _ = P.tcp(q)
        r_now = float((p_now[:2] - foot) @ u[:2])                       # 夹点现在在落脚点外侧多远
        th_now = math.degrees(math.atan2(r_now, p_now[2] - TABLE_Z))
        th_new = th_now - max(-12.0, min(12.0, float(t)))
        tgt = np.array([*(foot + u[:2] * Lg * math.sin(math.radians(th_new))), TABLE_Z + Lg * math.cos(math.radians(th_new)) + 0.001])
        seg = P.line(q, tgt, step=0.004)
        if seg is None:
            break
        for qq in seg:
            arm.move(qq, settle_s=0.05, trim=False, tol=0.12)
        q = seg[-1]
    right = left < tilt - 1
    time.sleep(0.3)
    _snap(f"{tag}_5righted")
    arm.payload_kg = 0
    arm.grip(0.078, speed=1.0)      # 慢慢松开
    time.sleep(1.0)
    _snap(f"{tag}_6open")
    arm.set_speed(speed)
    # 后撤分两段、每段拍照（倒了能看出是哪一步碰的）：先沿工具轴退 4 cm 让两指离开，再竖直抬 8 cm。
    # 不要从这里直接关节插值回收：伸着的臂往回折时指尖会先往外下方划一下，把刚立好的东西扫倒（11-20 洗面奶）。
    q = arm.q
    p, R = P.tcp(q)
    back = P.line(q, p - R[:, 0] * 0.04, step=0.01)
    arm.follow(back or [])
    time.sleep(0.3)
    _snap(f"{tag}_7back")
    q = arm.q
    p, R = P.tcp(q)
    up = P.line(q, p + [0, 0, 0.08], step=0.015) or P.line(q, p + [0, 0, 0.05], step=0.015)
    arm.follow(up or [])
    time.sleep(0.3)
    _snap(f"{tag}_8up")
    back = back if up else None
    return {"ok": True, "touched": hit is not None, "L": round(float(Lg), 3), "tilt": round(tilt), "tilt_left": round(left), "righted": right, "seen_tilt": seen_tilt,
            "retreated": back is not None, "stand_xy": foot.round(3).tolist()}


set_down_upright = place_upright


def hand_hits(P: Planner, q, avoid, half_open: float = 0.04) -> bool:
    """夹爪（两指 + 掌根 + 腕部相机盒）在这个姿态下有没有伸进 avoid 里的圆柱 —— 杯子、杯里立着的东西、立着的瓶子。
    avoid = [(xy, 半径, 顶面 z[, 底面 z]), …]。只查角点会漏掉「圆柱从一个面的中间顶进来」，所以掌根 / 相机盒的角点两两取中点一起查。
    11-25：黑牙刷的刷头离粉杯 4 cm，俯 80° 去夹时朝外的腕部相机盒直接顶在杯子上（之前的规划只查了手里的物品碰不碰杯子，没查手自己）。"""
    if not avoid:
        return False
    palm = P.palm_points(q)
    i, j = np.triu_indices(len(palm), 1)
    pts = np.vstack([P.gripper_points(q, half_open), palm, (palm[i] + palm[j]) / 2])
    for xy, r, top, *lo in avoid:                      # 第四项可选：圆柱的下沿（杯口以上才有的东西，比如斜靠出来的牙膏）
        low = pts[(pts[:, 2] < top) & (pts[:, 2] > (lo[0] if lo else -1.0))]
        if len(low) and (np.linalg.norm(low[:, :2] - np.asarray(xy, float), axis=1) < r).any():
            return True
    return False


def pull_closer(arm, P: Planner, bottom_xy, top_xy, to_xy, force: float = 0.5, payload: float = 0.12, grasp_z: float = 0.019,
                tag: str = "pc", avoid=None) -> dict:
    """躺着的东西离得太远（朝外端够不到好的抓取俯角）：夹住够得着的一段，提起 4 cm，平移到 to_xy（物品中心落在那里，朝向不变），放平松开。
    之后要重新看一眼再抓 —— 这一步不保证精度。"""
    bottom, top, to_xy = np.asarray(bottom_xy, float), np.asarray(top_xy, float), np.asarray(to_xy, float)
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    c, length = (top + bottom) / 2, float(np.linalg.norm(top - bottom))
    yawf = lambda xy: (math.atan2(ax[1], ax[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi
    for frac in (0.5, 0.35, 0.65, 0.25):
        g_xy = bottom + ax * length * frac
        for pitch in (80, 75, 70, 65, 85, 90):          # 离底座近（< 20 cm）只有接近垂直才够得着（11-25）
            q_g = P.reach([*g_xy, grasp_z], pitch, yawf(g_xy))
            if q_g is None:
                continue
            p_g, R = P.tcp(q_g)
            q_pre = P.solve(p_g - R[:, 0] * 0.06, R, q_g)
            app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
            up = P.line(q_g, p_g + [0, 0, 0.04], step=0.01)
            mv = None if up is None else P.line(up[-1], p_g + [*(to_xy - c), 0.04], step=0.01)
            dn = None if mv is None else P.line(mv[-1], p_g + [*(to_xy - c), 0.003], step=0.005)
            if app is None or dn is None:
                continue
            if avoid and any(hand_hits(P, qq, avoid) for qq in [q_pre, *app, *up]):
                continue                                # 手（含腕部相机）会碰到杯子 / 立着的东西：换一个夹点
            arm.grip(0.078)
            arm.move(low_pose(q_pre))
            arm.move(q_pre)
            arm.follow(app)
            if arm.grasp(force=force) < EMPTY_GAP:
                arm.grip(0.078)
                return {"ok": False, "why": "抓空（夹口合到 0）"}
            arm.payload_kg = payload
            arm.follow([*up, *mv, *dn])
            arm.payload_kg = 0
            arm.grip(0.078, speed=1.5)
            p1, R1 = P.tcp(arm.q)
            arm.follow(P.line(arm.q, p1 + [0, 0, 0.08], step=0.02) or [])
            _snap(f"{tag}_done")
            return {"ok": True, "frac": frac, "pitch": pitch}
    return {"ok": False, "why": "够得着的地方都抓不了"}


def relocate(arm, P: Planner, bottom_xy, top_xy, to_xy, force: float = 0.5, payload: float = 0.05, grasp_z: float = 0.019,
             tag: str = "rl", avoid=None, dry: bool = False) -> dict:
    """换个地方重新摆：夹住中段提起来，搬到 to_xy 并转成「沿半径朝外」放下（朝外的还是原来朝外的那头，物品中心落在 to_xy）。
    和 pull_closer 的区别是带转向：东西朝外那头扎在一排立着的东西中间时（11-25 黑牙刷：左边洗面奶、右边粉杯，各只有 5 cm），
    光平移挪不出夹的空间，得连方向一起换到没有东西的那一侧。dry=True 只检查做不做得到。之后要重新看一眼再夹。"""
    bottom, top, to = np.asarray(bottom_xy, float), np.asarray(top_xy, float), np.asarray(to_xy, float)
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    L, u = float(np.linalg.norm(top - bottom)), to / np.linalg.norm(to)
    yawf = lambda xy: (math.atan2(ax[1], ax[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi   # noqa: E731
    for frac in (0.5, 0.4, 0.6, 0.3):
        g = bottom + ax * L * frac
        for pitch in (80, 75, 70, 85):
            q_g = P.reach([*g, grasp_z], pitch, yawf(g))
            if q_g is None:
                continue
            p_g, R = P.tcp(q_g)
            q_pre = P.solve(p_g - R[:, 0] * 0.06, R, q_g)
            app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
            up = P.line(q_g, p_g + [0, 0, 0.07], step=0.01)
            if app is None or up is None:
                continue
            if avoid and any(hand_hits(P, qq, avoid) for qq in [q_pre, *app, *up]):
                continue
            g_to = to + u * (frac - 0.5) * L                     # 夹点落在这里，物品中心就在 to
            mv = P.line(up[-1], np.array([*g_to, p_g[2] + 0.07]), R1=P.tool_frame(g_to, pitch, 0.0), step=0.015)
            dn = None if mv is None else P.line(mv[-1], np.array([*g_to, p_g[2] + 0.003]), step=0.005)
            if dn is None:
                continue
            if avoid and any(hand_hits(P, qq, avoid, half_open=0.0) for qq in [*mv[::2], *dn]):
                continue
            if dry:
                return {"ok": True, "frac": frac, "pitch": pitch}
            arm.grip(0.078)
            arm.move(low_pose(q_pre))
            arm.move(q_pre, settle_s=0.05)
            arm.follow(app)
            if arm.grasp(force=force) < EMPTY_GAP:
                arm.grip(0.078)
                return {"ok": False, "why": "抓空（夹口合到 0）"}
            arm.payload_kg = payload
            arm.follow([*up, *mv, *dn])
            arm.payload_kg = 0
            arm.grip(0.078, speed=1.5)
            p1, _ = P.tcp(arm.q)
            arm.follow(P.line(arm.q, p1 + [0, 0, 0.08], step=0.02) or [])
            _snap(f"{tag}_done")
            return {"ok": True, "frac": frac, "pitch": pitch}
    return {"ok": False, "why": "中段夹不到，或者搬过去的路走不通"}


def plan_push(P: Planner, a_xy, b_xy, avoid=None, z: float = 0.016) -> dict | None:
    """把合拢的夹爪当一根手指用：指尖贴着台面从 a 平推到 b（推的方向和夹爪朝向无关，横着推就是用两指的侧面去拨）。
    不用夹、不用提，东西贴着杯子 / 挤在一起夹不了的时候拿它来拨开（操作者 11-25：不要只会夹，合拢后的夹爪也能推、能压）。
    返回 {"q_pre", "down", "slide", "up", "pitch"}；路上手会碰到 avoid 里的东西、或者够不着，返回 None。"""
    a, b = np.asarray(a_xy, float), np.asarray(b_xy, float)
    for pitch in (70, 60, 50, 78):
        q_a = P.reach([*a, z], pitch)
        if q_a is None:
            continue
        p_a, R = P.tcp(q_a)
        q_pre = P.solve(p_a + [0, 0, 0.07], R, q_a)
        down = None if q_pre is None else P.line(q_pre, p_a, step=0.01)
        slide = P.line(q_a, np.array([*b, z]), step=0.006)
        up = None if slide is None else P.line(slide[-1], np.array([*b, z + 0.08]), step=0.02)
        if down is None or up is None:
            continue
        if avoid and any(hand_hits(P, q, avoid, half_open=0.0) for q in [*down, *slide, *up]):
            continue
        return {"q_pre": q_pre, "down": down, "slide": slide, "up": up, "pitch": pitch}
    return None


def push(arm, P: Planner, plan: dict, tag: str = "push") -> dict:
    arm.payload_kg = 0
    arm.grip(0.002, force=0.3)                        # 合拢（空夹，力小一点）
    arm.move(low_pose(plan["q_pre"]))
    arm.move(plan["q_pre"], settle_s=0.05)
    arm.follow(plan["down"])
    _snap(f"{tag}_1down")
    speed = arm.speed
    arm.set_speed(min(speed, 0.12))                   # 慢慢推：快了东西会被弹开而不是被带着走
    try:
        arm.follow(plan["slide"], trim=False, tol=0.12)
    finally:
        arm.set_speed(speed)
    _snap(f"{tag}_2pushed")
    arm.follow(plan["up"])
    arm.grip(0.078)
    return {"ok": True}


def plan_turn(P: Planner, bottom_xy, top_xy, want_deg: float, grasp_z: float = 0.019, spots=()) -> dict | None:
    """躺着的东西原地调头的一步：夹中段 → 提 7 cm → 绕竖直轴转（一次最多转得动 90° 左右）→ 放平。
    want_deg 带符号（逆时针为正，俯视）；返回转得最多的那个方案。要转 180° 就做两次，中间重新看。"""
    bottom, top = np.asarray(bottom_xy, float), np.asarray(top_xy, float)
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    c = (top + bottom) / 2
    yawf = lambda xy: (math.atan2(ax[1], ax[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi
    Rz = lambda a: np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    sgn, best = (1 if want_deg > 0 else -1), None
    for pitch in (80, 75, 70):
        q_g = P.reach([*c, grasp_z], pitch, yawf(c))
        if q_g is None:
            continue
        p_g, R = P.tcp(q_g)
        q_pre = P.solve(p_g - R[:, 0] * 0.06, R, q_g)
        app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
        up = P.line(q_g, p_g + [0, 0, 0.07], step=0.01)
        if app is None or up is None:
            continue
        for spot in (c, *spots):                        # 转的地方：原地，或者换到别处（原地转不动 / 放不下时）
            hi = np.array([*spot, p_g[2] + 0.07])
            q, rot, done = up[-1], [], 0
            for k in range(1, int(abs(want_deg) // 30) + 1):
                seg = P.line(q, hi, R1=Rz(sgn * k * math.pi / 6) @ R, step=0.01, max_jump=0.6)
                if seg is None:
                    break
                dn = P.line(seg[-1], hi - [0, 0, 0.066], step=0.005)
                rot, q = rot + seg, seg[-1]
                if dn is not None and (best is None or 30 * k > abs(best["deg"])):
                    best = {"deg": sgn * 30 * k, "pitch": pitch, "q_pre": q_pre, "app": app, "up": up, "rot": list(rot), "down": dn, "spot": np.asarray(spot)}
            if best is not None and abs(best["deg"]) >= min(abs(want_deg), 90):
                return best
    return best


def turn_lying(arm, P: Planner, plan: dict, force: float = 0.5, payload: float = 0.12, tag: str = "turn") -> dict:
    arm.grip(0.078)
    arm.move(low_pose(plan["q_pre"]))
    arm.move(plan["q_pre"])
    arm.follow(plan["app"])
    if arm.grasp(force=force) < EMPTY_GAP:
        arm.grip(0.078)
        return {"ok": False, "why": "抓空（夹口合到 0）"}
    arm.payload_kg = payload
    arm.follow([*plan["up"], *plan["rot"], *plan["down"]])
    arm.payload_kg = 0
    arm.grip(0.078, speed=1.5)
    p, _ = P.tcp(arm.q)
    arm.follow(P.line(arm.q, p + [0, 0, 0.08], step=0.02) or [])
    _snap(f"{tag}_done")
    return {"ok": True, "deg": plan["deg"]}


def drag_cup(arm, P: Planner, cup_xy, to_xy, r_in: float = 0.026, tag: str = "cup") -> dict:
    """空杯子挪位置：合拢的指尖伸进杯里（离杯底 3 cm），贴着内壁把杯子在台面上拖到 to_xy，再竖直抽出来。
    杯口比夹爪开口大，夹不住；低处推内壁，杯子只滑不倒。"""
    from .motion import TCP_X, TIP_X
    cup, to = np.asarray(cup_xy, float), np.asarray(to_xy, float)
    d = to - cup
    dist = float(np.linalg.norm(d))
    if dist < 0.012:
        return {"ok": True, "moved": 0.0}
    d /= dist
    tip_r = 0.012
    for pitch in (75, 80, 70, 65, 60):
        R = P.tool_frame(cup, pitch)
        back = R[:, 0] * (TIP_X - TCP_X)                   # 指尖在 TCP 前面这么多
        tip_z = TABLE_Z + 0.032
        p_in = np.array([*cup, tip_z]) - back
        q_top = P.reach(p_in + [0, 0, 0.13], pitch)
        if q_top is None:
            continue
        down = P.line(q_top, p_in, step=0.01)
        end = np.array([*(to + d * (r_in - tip_r)), tip_z]) - back
        drag = None if down is None else P.line(down[-1], end, step=0.006)
        out = None if drag is None else P.line(drag[-1], end - np.array([*d, 0]) * (r_in - tip_r) * 0.8, step=0.005)
        up = None if out is None else P.line(out[-1], P.tcp(out[-1])[0] + [0, 0, 0.13], step=0.015)
        if up is None:
            continue
        arm.grip(0.0)
        arm.move(q_top)
        speed = arm.speed
        arm.set_speed(0.07)
        arm.follow([*down, *drag, *out])
        arm.set_speed(speed)
        arm.follow(up)
        _snap(f"{tag}_dragged")
        return {"ok": True, "moved": round(dist, 3), "pitch": pitch}
    return {"ok": False, "why": "拖杯子的路规划不出来"}


def move_cup(arm, P: Planner, cup_xy, to_xy, r_top: float = 0.035, rim_z: float = 0.096, force: float = 0.4, tag: str = "cup") -> dict:
    """空杯子挪位置：从上面捏住靠底座一侧的杯壁（一指在杯里、一指在杯外），提起 3 cm，平移到 to_xy，放下松开。
    杯口比夹爪开口大，整只夹不住；捏杯壁稳，位置误差 2 cm 以内都能捏到。"""
    cup, to = np.asarray(cup_xy, float), np.asarray(to_xy, float)
    if np.linalg.norm(to - cup) < 0.012:
        return {"ok": True, "moved": 0.0}
    u = cup / np.linalg.norm(cup)
    g = cup - u * r_top
    z = TABLE_Z + (rim_z - TABLE_Z) * 0.8
    for pitch in (85, 80, 75, 70):
        for yo in (-math.pi / 2, math.pi / 2):
            q = P.reach([*g, z], pitch, yo)
            if q is None:
                continue
            p, R = P.tcp(q)
            q_pre = next((qq for qq in (P.solve(p + [0, 0, h], R, q) for h in (0.075, 0.065)) if qq is not None), None)
            app = None if q_pre is None else P.line(q_pre, p, step=0.01)
            up = P.line(q, p + [0, 0, 0.03], step=0.01)
            mv = None if up is None else P.line(up[-1], p + [*(to - cup), 0.03], step=0.01)
            dn = None if mv is None else P.line(mv[-1], p + [*(to - cup), 0.002], step=0.005)
            out = None if dn is None else P.line(dn[-1], p + [*(to - cup), 0.075], step=0.015)
            if app is None or out is None:
                continue
            arm.grip(0.055)
            arm.move(low_pose(q_pre))
            arm.move(q_pre)
            try:
                arm.follow(app)
            except RuntimeError:                            # 指尖压在杯沿上下不去：位置估偏了，退回去
                arm.move(q_pre)
                return {"ok": False, "why": "指尖压到杯沿（杯子位置估偏了）"}
            if arm.grasp(force=force) < EMPTY_GAP:
                arm.grip(0.055)
                arm.follow(app[::-1])
                return {"ok": False, "why": "没捏到杯壁"}
            _snap(f"{tag}_1pinch")
            arm.follow([*up, *mv, *dn])
            arm.grip(0.055, speed=1.5)
            arm.follow(out)
            _snap(f"{tag}_2placed")
            return {"ok": True, "moved": round(float(np.linalg.norm(to - cup)), 3), "pitch": pitch}
    return {"ok": False, "why": "挪杯子的路规划不出来"}


def move_standing(arm, P: Planner, xy, z_top: float, width: float, target_xy, force: float = 0.5, below_top: float = 0.03,
                  payload: float = 0.15, carry_up: float = 0.05, tag: str = "mv", retreat: str = "axis") -> dict:
    """立着的物品挪到 target_xy（第 1 / 10 课）：斜抓顶部 → 提起 → 平移 → 触台 → 松开 → 退 4 cm 再抬起。"""
    # 抓、提、平移、放下四段用同一个俯角，整条一起搜：只在抓的位置挑俯角的话，到了目标处常常放不下去（11-22 洗手液）
    xy, target_xy = np.asarray(xy, float), np.asarray(target_xy, float)
    z_g = max(z_top - below_top, TABLE_Z + 0.035)
    g = None
    for pitch in (35, 45, 28, 55, 22):
        for yaw in (0.0, 0.25, -0.25):
            q_g = P.reach([*xy, z_g], pitch, yaw)
            if q_g is None:
                continue
            p_g, R = P.tcp(q_g)
            for back in (0.08, 0.06, 0.045):
                q_pre = P.solve(p_g - R[:, 0] * back, R, q_g)
                app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
                if app:
                    break
            else:
                continue
            lift = P.line(q_g, p_g + [0, 0, carry_up], step=0.01)
            if lift is None:
                continue
            tgt = np.array([*target_xy, z_g + carry_up])
            carry = P.line(lift[-1], tgt, R1=P.tool_frame(target_xy, pitch, yaw), step=0.015)
            if carry is None or P.line(carry[-1], tgt - [0, 0, carry_up - 0.005], step=0.002) is None:
                continue
            g = {"pre": q_pre, "approach": app, "grasp": q_g, "lift": lift, "open_gap": min(width + 0.028, 0.078), "pitch": pitch, "yaw": yaw}
            break
        if g:
            break
    if g is None:
        return {"ok": False, "why": "抓 → 提 → 平移 → 放下 没有一个俯角能整条走通"}
    arm.grip(g["open_gap"])
    arm.move(low_pose(g["pre"]))
    arm.move(g["pre"])
    arm.follow(g["approach"])
    _snap(f"{tag}_1at")
    gap = arm.grasp(force=force)
    if gap < EMPTY_GAP:
        arm.grip(0.078)
        return {"ok": False, "why": "抓空"}
    arm.payload_kg = payload
    arm.follow(g["lift"] + carry)
    _snap(f"{tag}_2over")
    if arm.gap < EMPTY_GAP:
        arm.payload_kg = 0
        return {"ok": False, "why": "路上掉了"}
    speed = arm.speed
    arm.set_speed(0.06)
    hit = None
    for depth in (carry_up + 0.015, carry_up + 0.005, carry_up - 0.005):
        try:
            hit = probe_down(arm, P, max_down=depth, step=0.002, retract=False, thresh_nm=0.8, log=lambda *_: None)
            break
        except RuntimeError as e:
            if "探测路径" not in str(e):
                raise
    arm.payload_kg = 0
    arm.grip(g["open_gap"])
    time.sleep(0.5)
    _snap(f"{tag}_3open")
    arm.set_speed(speed)
    q = arm.q
    p, R = P.tcp(q)
    if retreat == "back":           # 头比颈宽的（泵头瓶）：先水平往回退 8 cm，沿工具轴退会把它兜起来带走
        u = np.array([p[0], p[1], 0.0]) / np.linalg.norm(p[:2])
        path = P.line(q, p - u * 0.08, step=0.01) or P.line(q, p - u * 0.05, step=0.01)
    else:
        path = P.line(q, p - R[:, 0] * 0.04, step=0.01)
    arm.follow(path or [])
    q = arm.q
    p, R = P.tcp(q)
    arm.follow(P.line(q, p + [0, 0, 0.08], step=0.015) or P.line(q, p + [0, 0, 0.05], step=0.015) or [])
    _snap(f"{tag}_4up")
    return {"ok": True, "touched": hit is not None, "pitch": g["pitch"], "gap_mm": round(gap * 1000, 1)}


WHY: list = []


def plan_into_cup(P: Planner, bottom_xy, top_xy, length: float, cup_xy, cup_rim_z: float, from_top=(0.03, 0.045, 0.06),
                  grasp_z: float = 0.019, lean: float = 0.0, hang: float = 1.0, avoid=None, stop: float = 0.035) -> dict | None:
    """躺着的细长物（top 端朝外）插进立着的杯子：顶抓靠 top 端 → 提起 → 转成斜立（top 朝上）→ 移到杯口上方 → 放下去 → 松手 → 抬走。
    整条路一次规划完，任何一段解不出来就返回 None。"""
    bottom, top, cup = np.asarray(bottom_xy, float), np.asarray(top_xy, float), np.asarray(cup_xy, float)
    ax = (top - bottom) / np.linalg.norm(top - bottom)
    WHY.clear()                                             # 每个夹法是卡在哪一步的（规划不出来时拿来说清楚原因）
    yawf = lambda xy, d: (math.atan2(d[1], d[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi
    for d in from_top:
        g_xy, L = top - d * ax, length - d
        for pitch in (80, 75, 70):
            q_g = P.reach([*g_xy, grasp_z + 0.0006 * (80 - pitch)], pitch, yawf(g_xy, ax))
            if q_g is None:
                WHY.append((d, pitch, "够不着夹点"))
                continue
            p_g, R = P.tcp(q_g)
            q_pre = P.solve(p_g - R[:, 0] * 0.06, R, q_g)
            up = P.line(q_g, p_g + [0, 0, 0.06], step=0.01)
            app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
            if up is None or app is None:
                WHY.append((d, pitch, "下探 / 提起的直线走不通"))
                continue
            if avoid and any(hand_hits(P, qq, avoid) for qq in [q_pre, *app, *up]):
                WHY.append((d, pitch, "去夹时手会碰到杯子 / 立着的东西"))
                continue                                # 去夹的时候手（含腕部相机）会碰到杯子 / 立着的东西
            # 要竖直着放进去（操作者 11-22 指出）：物品沿工具的 z 轴，工具放平（俯角 ≈ 0）物品就是竖直的。
            # 工具放平只有 TCP 在高处才做得到（z ≥ 0.20 左右），正好是杯口上方；越往下能做到的最小俯角越大，
            # 所以竖直往下放到解不出来为止，下端已经在杯里几厘米，在那里松手让它竖直落到杯底。
            # 之前斜 20° 放：杆身先压到远侧杯沿把空杯子撬翻；放到底再往回扶正：杯子被拖倒。
            # 竖直说的是物品：抓的时候工具俯角是 pitch（不是 90°），物品相对工具就偏了 off = 90 − pitch；
            # 物品离竖直 t 度 ⇔ 工具俯角 = t − off（负的 = 工具朝上翘，TCP 在 0.25 m 以上才做得到 −10° 左右）。
            # 11-23 试过按这个把工具上翘来补：牙膏直接甩出了杯子（比不补更差），已撤回，off 只留作记录。
            # 11-24 重写：按「物品下端」而不是按夹点来规划。之前假设「工具俯角 = 物品倾角、下端在夹点正下方偏 L·sin(t)」，
            # 其实抓的时候工具俯角是 70~80°（不是 90°），物品在手里另外斜了 10~20°：重放日志算出来，到杯口上方时下端
            # 离杯心朝底座偏 4~6 cm（杯口半径才 4.2 cm，正卡在近侧杯沿上），夹点最后停在杯心外侧 6 cm ——
            # 操作者看到的「机械臂一直往杯子后面走、插歪、把杯子带歪」就是它。
            # 现在：物品在工具系里的方向 o_tool 由抓取位姿精确算出；任一位姿下 下端 = TCP − R·o_tool·L。
            # 让下端沿杯心（略偏近侧）上方的竖直线往下走，工具俯角每步取「能解出来的最小值」（物品最接近竖直），
            # 并检查杆身在杯口高度处没有压到远侧杯沿。
            o_tool = R.T @ np.array([*ax, 0.0])                # 朝上端方向（工具系）
            u = cup / np.linalg.norm(cup)
            heading = math.atan2(u[1], u[0])
            Rt = lambda t: P.tool_frame(cup, t)                # noqa: E731  朝着杯子方向、俯 t 度
            # hang：物品在两指之间会不会绕指垫连线转动、垂下来。0 = 夹死（方向跟着工具走），1 = 完全垂直挂着。
            # 牙膏实测接近 1（11-24：按「夹死」算把夹点往外多挪了 4 cm，牙膏整支越过杯子落到了纸盒上；
            # 回头看 8 次的结果，都符合「下端基本在夹点正下方」）。
            def odir(t):
                v = (1.0 - hang) * (Rt(t) @ o_tool) + hang * np.array([0.0, 0.0, 1.0])
                return v / np.linalg.norm(v)
            tilt_of = lambda t: math.degrees(math.acos(float(np.clip(odir(t)[2], -1, 1))))    # noqa: E731
            foot_xy = cup - u * 0.005                           # 下端落点：杯心往近侧 0.5 cm
            r_top = 0.040
            tcp_for = lambda foot, t: np.asarray(foot) + odir(t) * L                                    # noqa: E731

            def clear(foot_z, t) -> bool:
                """杆身在杯口高度处离杯心的外向偏移不超过 杯口半径 − 1.2 cm。"""
                if foot_z >= cup_rim_z:
                    return True
                dvec = odir(t)
                off_r = float((foot_xy - cup) @ u) + (cup_rim_z - foot_z) * float(dvec[:2] @ u) / max(float(dvec[2]), 0.2)
                return abs(off_r) < r_top - 0.012

            for t0 in (-10, -5, 0, 5, 10, 15, 20):             # 杯口上方：工具能放多平（甚至上翘）放多平
                over = tcp_for([*foot_xy, cup_rim_z + 0.035], t0)
                tilt = round(tilt_of(t0))
                rot = lift = carry = None
                def hits_cup(path) -> bool:
                    """手里的物品在这段路上会不会扫到杯子（或杯里的东西）：物品从夹点往下的那一截，按「垂挂」和「夹死」两种姿态各取几个点，
                    落进「杯口半径 + 3 cm、杯口上方 2 cm 以下」的圆柱就算碰。11-24 黑牙刷躺在杯子正前方，转竖时边转边往外挪，下端直接打到杯子。"""
                    for qq in path[::2] + [path[-1]]:
                        pp, RR = P.tcp(qq)
                        for dvec in (np.array([0.0, 0.0, 1.0]), RR @ o_tool):
                            for f in (0.4, 0.7, 1.0):
                                pt = pp - dvec * L * f
                                if pt[2] < cup_rim_z + 0.02 and np.linalg.norm(pt[:2] - cup) < r_top + 0.03:
                                    return True
                        tip = pp + (RR @ o_tool) * d            # 夹点外面露出来的那一截（朝着杯子的那头）：转的时候不能蹭到杯壁
                        if tip[2] < cup_rim_z + 0.02 and np.linalg.norm(tip[:2] - cup) < r_top + 0.008:
                            return True
                    return False

                # 转竖的位置：先试原地 / 往回（离杯子远），再试往外挪；每个都要过「不扫杯子」检查。
                # 最后几个是「先直着提到比杯口还高，再在高处边往外挪边转竖」：东西贴着杯子躺、夹点只能往回退的时候（黑牙刷刷头离杯壁 2 cm，
                # 11-26），低处往回转解不出来（离底座太近）、往外转又会扫到杯子，只有先提高这一条路 —— 这样就能原地直接拿，不用先搬开
                z_top = max(TABLE_Z + L + 0.05, cup_rim_z + 0.04 + L)
                for dr, rt, high in ((0.0, 22, 0), (-0.03, 22, 0), (0.0, 35, 0), (-0.06, 25, 0), (0.02, 22, 0), (0.06, 22, 0), (0.10, 25, 0),
                                     (0.06, 35, 0), (0.12, 35, 0), (0.0, 40, 1), (0.03, 40, 1), (0.0, 50, 1), (0.03, 30, 1)):
                    r_xy = g_xy + dr * ax
                    if high:                             # 一条直线：边往上提边把工具放平（直着提到 24 cm 高、俯角不变是解不出来的）
                        rot = P.line(up[-1], np.array([*r_xy, z_top]), R1=P.tool_frame(r_xy, rt, yawf(r_xy, ax)), step=0.01)
                    else:
                        rot = P.line(up[-1], np.array([*r_xy, TABLE_Z + L + 0.05]), R1=P.tool_frame(r_xy, rt, yawf(r_xy, ax)), step=0.01)
                    if rot is None or hits_cup(rot) or (avoid and any(hand_hits(P, qq, avoid) for qq in rot[::2])):
                        rot = None
                        continue
                    lift = P.line(rot[-1], np.array([*P.tcp(rot[-1])[0][:2], max(over[2], cup_rim_z + L + 0.035)]), step=0.015)   # 先抬到下端高过杯口再平移
                    carry = None if lift is None else P.line(lift[-1], over, R1=Rt(t0), step=0.015)
                    if carry is not None and (hits_cup(lift) or hits_cup(carry)):
                        carry = None
                    if carry is None and lift is not None and not hits_cup(lift):
                        # 直线搬不过去（它和杯子不在一个方位上，差几十度）：先收到离底座 20 cm（一排立着的东西都在 25 cm 以外），
                        # 整条臂绕底座转到杯子那个方位（只动 J1，手里的东西姿态不变），再直线到杯口上方
                        p_l, _ = P.tcp(lift[-1])
                        az0, azc = math.atan2(p_l[1], -p_l[0]), math.atan2(cup[1], -cup[0])
                        inn = P.line(lift[-1], np.array([-0.20 * math.cos(az0), 0.20 * math.sin(az0), p_l[2]]), step=0.015)
                        if inn is not None:
                            arc = [inn[-1] + np.array([dj, 0, 0, 0, 0, 0, 0.0]) for dj in np.linspace(0.0, azc - az0, max(2, int(abs(azc - az0) / 0.06) + 1))[1:]]
                            car2 = P.line(arc[-1], over, R1=Rt(t0), step=0.015) if arc else None
                            if car2 is not None and not hits_cup(car2):
                                carry = [*inn, *arc, *car2]
                    if carry is not None:
                        break
                if carry is None:
                    WHY.append((d, pitch, f"转竖 / 搬到杯口上方走不通（杯口上方俯 {t0}°）"))
                    continue
                down, q, into, t_now = [], carry[-1], 0.0, t0
                # 从杯口上方 3.5 cm 到离杯底 3.5 cm。原来送到离杯底 1.2 cm：夹点 / 物品长度差一两厘米，下端就先顶到杯底，
                # 手还在往下压 → 把杯子顶歪、推走（11-25 两轮牙膏都是这样）。留 3.5 cm 让它自己落下去
                full = cup_rim_z - TABLE_Z - stop + 0.035        # stop：下端停在离台面多高（杯里有东西时停高一点，别蹭着它往下压）
                for k in range(1, int(full / 0.006) + 1):
                    foot_z = cup_rim_z + 0.035 - 0.006 * k
                    qn = None
                    for t in (t_now, t_now + 2, t_now + 4, t_now + 6):
                        if not clear(foot_z, t):
                            break                               # 再斜就压到远侧杯沿了：到此为止
                        qn = P.solve(tcp_for([*foot_xy, foot_z], t), Rt(t), q)
                        # 夹爪自己不能下到杯口：指尖最低点要比杯口高 1.5 cm（11-24 黑牙刷：下半截只有 12 cm ≈ 杯高，
                        # 按「送到离杯底 1.2 cm」走，夹爪直接插进杯口把杯子压倒。侧面相机录像里看得很清楚）
                        if qn is not None and P.lowest(qn, 0.02) < cup_rim_z + 0.015:
                            qn = None
                            break
                        if qn is not None and np.abs(qn - q).max() <= 0.25:
                            t_now = t
                            break
                        qn = None
                    if qn is None:
                        break
                    down.append(qn)
                    q, into = qn, 0.006 * k - 0.035
                if into < 0.040:                                    # 下端至少要进杯口 4 cm 才松手
                    WHY.append((d, pitch, f"只能进杯口 {into * 100:.1f} cm（杯口上方俯 {t0}°）"))
                    continue
                t_end_obj = round(tilt_of(t_now))
                p_end = P.tcp(q)[0]
                away = P.line(q, p_end - np.array([*u, 0]) * 0.035, step=0.01) or P.line(q, p_end - np.array([*u, 0]) * 0.02 + [0, 0, 0.02], step=0.01)
                if away is None:
                    continue
                up2 = P.line(away[-1], P.tcp(away[-1])[0] + [0, 0, 0.08], step=0.015)
                return {"d": d, "L": L, "pitch": pitch, "tilt": tilt, "q_pre": q_pre, "app": app, "up": up, "rot": rot, "lift": lift,
                        "carry": carry, "down": down, "away": away + (up2 or []), "g_xy": g_xy, "over": over,
                        "into_cup_m": round(into, 3), "drop_m": round(full - 0.035 - into, 3), "end_tilt": t_end_obj, "tool_pitch_end": t_now,
                        "foot_xy": foot_xy.round(4).tolist()}
    return None


def into_cup(arm, P: Planner, plan: dict, force: float = 0.5, payload: float = 0.05, tag: str = "ic", touch_first: bool = False,
             gap_mm=None, hang_force: float | None = None) -> dict:
    arm.grip(0.078)
    arm.move(low_pose(plan["q_pre"]))
    arm.move(plan["q_pre"])
    arm.follow(plan["app"])
    if touch_first:                 # 很薄的东西（牙刷）：指尖先探到台面，再抬 2 mm 合拢
        sp = arm.speed
        arm.set_speed(0.06)
        try:
            hit = probe_down(arm, P, max_down=0.02, step=0.002, retract=False, thresh_nm=0.8, log=lambda *_: None)
        except RuntimeError:
            hit = None
        q = arm.q
        p, _ = P.tcp(q)
        for qq in P.line(q, p + [0, 0, 0.003 if hit else 0.0], step=0.003) or []:
            arm.move(qq, settle_s=0.05, trim=False, tol=0.12)
        arm.set_speed(sp)
    time.sleep(0.2)
    _snap(f"{tag}_1at")
    gap = arm.grasp(force=force)
    _snap(f"{tag}_2closed")
    lo, hi = gap_mm or (0, 99)
    if gap < EMPTY_GAP or not (lo <= gap * 1000 <= hi):
        arm.grip(0.078)
        arm.move(plan["q_pre"])
        return {"ok": False, "why": "抓空" if gap < EMPTY_GAP else f"夹口 {gap * 1000:.0f} mm 不像是它（夹错 / 夹歪）", "gap": gap}
    arm.payload_kg = payload
    arm.move(plan["up"][0], settle_s=0.05)
    arm.follow(plan["up"][1:])
    if arm.gap < EMPTY_GAP:
        arm.payload_kg = 0
        return {"ok": False, "why": "提起时掉了"}
    _snap(f"{tag}_3up")
    arm.follow(plan["rot"])
    _snap(f"{tag}_4rot")
    if hang_force is not None:
        # 让它垂下来：转竖之后把夹力放到 hang_force（刚好夹得住、又能在指垫间转），轻轻上下晃一下帮它转到竖直。
        # 牙刷用 0.5 夹着是死的、斜着 25~35° 进杯会翻出来（11-24）。牙膏 0.5 夹着有时垂、有时不垂（11-25 斜 25° 进杯把杯子顶走）→ 也放松晃一下。
        arm.squeeze(hang_force)
        q0 = arm.q
        p0, _ = P.tcp(q0)
        for dz in (0.012, 0.0, 0.012, 0.0):
            qq = P.solve(p0 + [0, 0, dz], P.tcp(q0)[1], q0)
            if qq is not None:
                arm.move(qq, settle_s=0.05, trim=False, tol=0.1)
        time.sleep(0.4)
        _snap(f"{tag}_4hang")
        if arm.gap < EMPTY_GAP:
            arm.payload_kg = 0
            return {"ok": False, "why": "放松夹力时掉了"}
        if payload >= 0.1:
            arm.squeeze(force)      # 重的（牙膏）：垂正之后重新夹紧再搬，路上不滑
    arm.follow(plan["lift"] + plan["carry"])
    time.sleep(0.4)
    _snap(f"{tag}_5over")
    if arm.gap < EMPTY_GAP:
        arm.payload_kg = 0
        return {"ok": False, "why": "路上掉了"}
    arm.follow(plan["down"])
    _snap(f"{tag}_6down")
    if hang_force is None:
        arm.squeeze(0.3)            # 松一点，让它能在指间转
    for q in plan.get("right", []):
        arm.move(q, settle_s=0.05, trim=False, tol=0.12)
    time.sleep(0.3)
    _snap(f"{tag}_6righted")
    arm.payload_kg = 0
    arm.grip(0.078, speed=1.5)      # 慢慢松开
    time.sleep(0.8)
    _snap(f"{tag}_7open")
    arm.follow(plan["away"])
    _snap(f"{tag}_8away")
    return {"ok": True, "gap_mm": round(gap * 1000, 1)}


def plan_tilt_up(P: Planner, inner_xy, cap_xy, wall_r: float | None, length: float = 0.135, d: float = 0.02, grasp_z: float = 0.019,
                 over: float = 3.0) -> dict | None:
    """靠墙扳起来（11-25，洗面奶盖子朝外躺在纸盒前）：夹住朝着底座的那头（封尾），先把它往外推到盖子顶住纸盒，
    再让夹点沿着以盖子为圆心的弧抬起来 —— 盖子被台面和纸盒卡住不会滑，软管被扳成盖子朝下立着、背靠纸盒。
    夹爪俯角跟着物品转，转到这台臂能做到的最小俯角（约 20°）为止，剩下的角度让物品在放松的指间转过去。
    之前「斜着触台再转正」不行的两个原因在这里都不存在：不需要夹爪上翘；脚不会滑（有纸盒挡着）。"""
    inner, cap = np.asarray(inner_xy, float), np.asarray(cap_xy, float)
    ax = (cap - inner) / np.linalg.norm(cap - inner)                     # 朝外
    cap = inner + ax * length
    push = 0.0
    if wall_r is not None:
        push = max(0.0, min(0.08, wall_r - float(cap @ ax) / max(float(ax @ (cap / np.linalg.norm(cap))), 0.5) + 0.004))
        push = max(0.0, min(0.08, wall_r - float(np.linalg.norm(cap)) + 0.006))      # 多推 6 mm，保证顶实
    yaw = lambda xy: (math.atan2(ax[1], ax[0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi   # noqa: E731
    g = inner + ax * d
    Lg = length - d - 0.012                                               # 夹点到支点（盖子靠外的下沿往里 1.2 cm）
    for pitch in (75, 70, 80, 65):
        q_g = P.reach([*g, grasp_z], pitch, yaw(g))
        if q_g is None:
            continue
        p_g, R = P.tcp(q_g)
        q_pre = next((qq for qq in (P.solve(p_g - R[:, 0] * b_, R, q_g) for b_ in (0.06, 0.04)) if qq is not None), None)
        app = None if q_pre is None else P.line(q_pre, p_g, step=0.01)
        slide = P.line(q_g, p_g + [*(ax * push), 0.0], step=0.005) if push > 0.002 else [q_g]
        if app is None or slide is None:
            continue
        pivot = g + ax * (push + Lg)
        arc, q, ok, pit_min = [], slide[-1], True, None
        for th in [*np.arange(6.0, 90.1, 6.0), 90.0 + over]:
            c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
            pt = np.array([*(pivot - ax * Lg * c), TABLE_Z + 0.012 + Lg * s_])
            seg = None
            for pit in ([pitch - th] if pitch - th > 30 else []) + [30, 26, 22, 20, 34, 38, 44]:
                if pit > pitch - th + 1e-6 and pitch - th > 30:
                    continue
                seg = P.line(q, pt, R1=P.tool_frame(pt[:2], pit, yaw(pt[:2])), step=0.006)
                if seg is not None:
                    pit_min = pit
                    break
            if seg is None:
                ok = False
                break
            arc += seg
            q = seg[-1]
        if not ok:
            continue
        p_e, R_e = P.tcp(q)
        back = P.line(q, p_e - R_e[:, 0] * 0.05 + [0, 0, 0.01], step=0.01)
        up = None if back is None else P.line(back[-1], P.tcp(back[-1])[0] + [0, 0, 0.08], step=0.02)
        if back is None:
            continue
        return {"pitch": pitch, "q_pre": q_pre, "app": app, "slide": slide, "arc": arc, "back": back + (up or []), "push": push, "Lg": Lg,
                "pivot": pivot, "end_pitch": pit_min, "slip_deg": round(90 - (pitch - pit_min)), "stand_xy": (pivot - ax * 0.008).round(4).tolist()}
    return None


def tilt_up(arm, P: Planner, plan: dict, force: float = 0.5, slip_force: float = 0.15, tag: str = "tu") -> dict:
    arm.grip(0.078)
    arm.move(low_pose(plan["q_pre"]))
    arm.move(plan["q_pre"])
    arm.follow(plan["app"])
    _snap(f"{tag}_1at")
    if arm.grasp(force=force) < EMPTY_GAP:
        arm.grip(0.078)
        return {"ok": False, "why": "抓空（夹口合到 0）"}
    speed = arm.speed
    arm.set_speed(0.08)
    for q in plan["slide"][1:]:                            # 往外推到盖子顶住纸盒：慢，不修正（顶住了就别再加力）
        arm.move(q, settle_s=0.05, trim=False, tol=0.15)
    _snap(f"{tag}_2pushed")
    arm.squeeze(slip_force)                               # 放松：物品要能在指间转
    n = len(plan["arc"])
    for k, q in enumerate(plan["arc"]):
        arm.move(q, settle_s=0.03, trim=False, tol=0.15)
        if k in (n // 3, 2 * n // 3):
            _snap(f"{tag}_3arc{k * 3 // n}")
        if arm.gap < EMPTY_GAP:
            arm.set_speed(speed)
            arm.grip(0.078)
            return {"ok": False, "why": "扳的时候从指间滑掉了"}
    time.sleep(0.4)
    _snap(f"{tag}_4up")
    arm.grip(0.078, speed=1.0)
    time.sleep(0.8)
    _snap(f"{tag}_5open")
    arm.set_speed(speed)
    arm.follow(plan["back"])
    _snap(f"{tag}_6back")
    return {"ok": True, "stand_xy": plan["stand_xy"]}
