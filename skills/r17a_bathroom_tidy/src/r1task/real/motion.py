"""真机运动基元：TCP 直线、整臂对台面 / 物品的间隙检查、轻触探测。坐标都在 base_link。"""
from __future__ import annotations

import math

import numpy as np

from ..common import kin
from .link import KP

#: 夹爪外形（dex1_base_link 系，量自网格）：指尖在 x = 0.143，指垫中部 = TCP（x = 0.110）；
#: 手指在 z 方向高 ±0.02，指垫处每根指厚约 14 mm（外沿 = 单指离中线的距离 + 14 mm）；
#: 掌根（基座 + 指根滑块）x 到 0.07、宽 ±0.04、高 ±0.031；腕部相机在掌根上面：x 0.05..0.09，z 0.03..0.065
TIP_X, FINGER_ROOT_X, FINGER_HALF_Z, FINGER_THICK = 0.1433, 0.075, 0.020, 0.014
PALM_X, PALM_HALF_Y, PALM_HALF_Z = 0.070, 0.040, 0.031
CAM_BOX = ((0.050, 0.090), (-0.020, 0.020), (0.030, 0.065))
TCP_X = 0.110


class Planner:
    def __init__(self):
        self.ik = kin.PoseIk(kin.URDF, "tcp")
        self.lim = self.ik.lim
        self.chains = {n: kin.Chain(kin.URDF, n) for n in ("Link3", "Link4", "Link5", "Link6", "Link7", "dex1_base_link")}

    def tcp(self, q):
        return self.ik.fk1(np.asarray(q, float))

    def solve(self, p, R, q0, tol_p: float = 2e-3, tol_r: float = 0.02):
        """沿用 q0 所在的分支解 TCP 位姿；到不了 / 贴限位返回 None。"""
        q, pe, re = self.ik.solve_pose(p, R, q0=q0, seeds=1)
        if q is None or pe > tol_p or re > tol_r:
            return None
        if np.any(q < self.lim[:, 0] + 0.055) or np.any(q > self.lim[:, 1] - 0.055):
            return None
        return q

    def line(self, q0, p1, R1=None, step: float = 0.01, max_jump: float = 0.25):
        """TCP 从 q0 的位姿直线走到 p1（姿态线性过渡到 R1，默认不变）的关节序列；走不通返回 None。"""
        p0, R0 = self.tcp(q0)
        p1 = np.asarray(p1, float)
        n = max(1, int(math.ceil(np.linalg.norm(p1 - p0) / step)))
        if R1 is not None:
            n = max(n, int(math.ceil(np.linalg.norm(kin._rot_err(R0, R1)) / 0.08)))
        qs, q = [], np.asarray(q0, float)
        for k in range(1, n + 1):
            t = k / n
            R = R0 if R1 is None else _slerp(R0, R1, t)
            qn = self.solve(p0 + (p1 - p0) * t, R, q)
            if qn is None or np.abs(qn - q).max() > max_jump:
                return None
            qs.append(qn)
            q = qn
        return qs

    def tool_frame(self, xy, pitch_deg: float, yaw_off: float = 0.0) -> np.ndarray:
        """工具姿态：水平方向从底座指向 xy（再偏 yaw_off），向下俯 pitch_deg；两指水平开合。"""
        a = math.atan2(xy[1], xy[0]) + yaw_off
        u = np.array([math.cos(a), math.sin(a), 0.0])
        c, s_ = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
        return kin.frame(c * u + [0, 0, -s_], [-u[1], u[0], 0.0])

    def reach(self, p, pitch_deg: float, yaw_off: float = 0.0, q0=None):
        """TCP 到 p、俯角 pitch_deg 的关节角。种子用「伸出去」的平面臂型，各个位姿都落在同一个分支上。"""
        p = np.asarray(p, float)
        R = self.tool_frame(p[:2], pitch_deg, yaw_off)
        seeds = ([np.asarray(q0, float)] if q0 is not None else []) + \
            [np.array([math.atan2(p[1], -p[0]), j2, 0.0, j4, 0.0, j6, 0.0])
             for j2, j4, j6 in ((1.5, 0.5, 0.4), (1.2, 0.9, 0.0), (0.8, 0.9, -0.4), (1.8, 0.3, 0.6))]
        for seed in seeds:
            q = self.solve(p, R, seed)
            if q is not None and abs(q[2]) < 0.6 and abs(q[4]) < 0.9:      # 不要小臂拧过去的解
                return q
        if abs(yaw_off) > 0.6:
            # 工具要横过来（物品横躺在底座跟前）：只能靠小臂滚转 J5 + 腕滚转 J7 拧过去，放开上面的限制
            for j2, j4, j6 in ((1.2, 0.3, 0.3), (1.5, 0.5, 0.4), (0.9, 0.2, 0.0), (1.8, 0.6, 0.5)):
                q = self.solve(p, R, np.array([math.atan2(p[1], -p[0]), j2, 0.0, j4, 0.0, j6, 0.9 * yaw_off]))
                if q is not None and abs(q[2]) < 0.6:
                    return q
        return None

    def sweep_clear(self, qa, qb, floor: float, step: float = 0.04) -> float:
        """关节插值 qa → qb 途中，夹爪 / 小臂离 floor 最近的距离（负的就是会碰）。"""
        n = max(2, int(np.abs(np.asarray(qb) - qa).max() / step) + 1)
        low = 9.0
        for t in np.linspace(0, 1, n):
            q = qa + (np.asarray(qb) - qa) * t
            low = min(low, self.lowest(q, 0.04), float(self.palm_points(q)[:, 2].min()),
                      float(self.arm_points(q)[:, 2].min()) - 0.03)
        return low - floor

    # -- 外形 ----------------------------------------------------------------
    def _dex(self, q):
        p, R = self.chains["dex1_base_link"].fk(np.asarray(q, float)[None])
        return p[0], R[0]

    def gripper_points(self, q, half_open: float = 0.0) -> np.ndarray:
        """两指外轮廓上的点（世界系）：指根 / 指垫 / 指尖 × 内外沿 × 上下沿，half_open = 单指离中线的距离。"""
        p, R = self._dex(q)
        ys = (half_open, half_open + FINGER_THICK)
        local = np.array([[x, sy * y, sz * FINGER_HALF_Z] for x in (FINGER_ROOT_X, TCP_X, TIP_X)
                          for y in ys for sy in (-1, 1) for sz in (-1, 1)])
        return p + local @ R.T

    def palm_points(self, q) -> np.ndarray:
        """掌根和腕部相机的角点：被抓的物品也不能碰到这些。"""
        p, R = self._dex(q)
        local = [[x, y, z] for x in (0.0, PALM_X) for y in (-PALM_HALF_Y, 0.0, PALM_HALF_Y) for z in (-PALM_HALF_Z, PALM_HALF_Z)]
        local += [[x, y, z] for x in CAM_BOX[0] for y in CAM_BOX[1] for z in CAM_BOX[2]]
        return p + np.array(local) @ R.T

    def arm_points(self, q) -> np.ndarray:
        q = np.asarray(q, float)[None]
        pts = [c.fk(q[:, :len(c.active)])[0][0] for c in self.chains.values()]
        pts = pts[:-1]                      # 掌根另算（palm_points）
        return np.array(pts + [(a + b) / 2 for a, b in zip(pts[:-1], pts[1:])])

    def lowest(self, q, half_open: float = 0.0) -> float:
        return float(self.gripper_points(q, half_open)[:, 2].min())


def _slerp(R0, R1, t):
    r = kin._rot_err(R0, R1)
    a = np.linalg.norm(r)
    if a < 1e-9:
        return R0
    k = r / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return (np.eye(3) + math.sin(a * t) * K + (1 - math.cos(a * t)) * (K @ K)) @ R0


def probe_down(arm, planner: Planner, max_down: float = 0.12, step: float = 0.002, thresh_nm: float = 1.0,
               log=print, retract: bool = True) -> dict | None:
    """从当前位姿竖直往下一小步一小步走，直到关节力矩相对重力模型的偏差突变（碰到东西）为止。

    返回接触时夹爪最低点的高度；走完 max_down 没碰到返回 None。结束后抬回起点
    （retract=False 就停在接触的地方 —— 把手里的东西放到台面上用）。
    thresh_nm 要高过关节小步走时的粘滑（kp 25 时实测 J2 约 0.4 Nm）；1.0 Nm 约合指尖 5 N。"""
    q_start = arm.q
    p0, R0 = planner.tcp(q_start)
    qs = planner.line(q_start, p0 - [0, 0, max_down], step=step)
    if qs is None:
        raise RuntimeError("探测路径解不出来")
    base, hit, hist = [], None, []
    for k, q in enumerate(qs):
        arm.move(q, settle_s=0.15, trim=False, tol=0.12)
        s = arm.state()
        arm.gravity.payload = arm.payload_kg
        # 力矩相对重力模型的偏差 + 跟踪误差，只看 J2 / J4 / J6（竖直面里出力的三个）。
        # 两者都有稳态偏差（重力模型不准），所以只看相对前几步基线的变化。
        sig = np.concatenate([(s["tau"] - arm.gravity.torque(s["q"]))[[1, 3, 5]], (s["q"] - q)[[1, 3, 5]]])
        if k < 6:
            base.append(sig)
            continue
        d = sig - np.mean(base, 0)
        if np.abs(d[:3]).max() > thresh_nm or np.abs(d[3:]).max() > thresh_nm / KP:
            hit = {"z_low": planner.lowest(s["q"]), "tcp": planner.tcp(s["q"])[0].tolist(), "dtau": d[:3].round(2).tolist(),
                   "derr": d[3:].round(4).tolist(), "step": k}
            log(f"接触：第 {k} 步，力矩变化 {d[:3].round(2)}，跟踪误差变化 {d[3:].round(3)}，夹爪最低点 z = {hit['z_low']:+.4f}")
            break
        hist.append((round(planner.lowest(s['q']), 4), *d[:3].round(2)))
    if retract:
        back = planner.line(arm.q, p0, step=0.01)
        for q in (back or [q_start]):
            arm.move(q, settle_s=0.05, trim=False, tol=0.12)
    if hit is not None:
        hit["trace"] = hist[-25:]
    return hit


# ---------------------------------------------------------------------------
# 障碍和抓取
# ---------------------------------------------------------------------------

class Obstacles:
    """台面 + 物品（竖直圆柱：中心 xy、半径、顶高）。"""

    def __init__(self, table_z: float, items: dict | None = None):
        self.table_z = table_z
        self.cyl = {}
        for name, it in (items or {}).items():
            self.cyl[name] = (np.array(it["xyz"][:2]), max(it.get("width", 0.04), 0.02) / 2, it.get("z_top", 0.2))

    def clearance(self, pts: np.ndarray, skip=(), table_margin: float = 0.0) -> float:
        """这些点离台面 / 各圆柱最近的距离（m，负 = 穿进去了）。"""
        c = float(pts[:, 2].min()) - self.table_z - table_margin
        for name, (xy, r, top) in self.cyl.items():
            if name in skip:
                continue
            d = np.linalg.norm(pts[:, :2] - xy, axis=1) - r
            over = pts[:, 2] - top
            c = min(c, float(np.where(over > 0, np.hypot(np.maximum(d, 0), over), d).min()))
        return c


def path_clearance(planner: Planner, obs: Obstacles, qs, half_open: float, skip=(), arm_margin: float = 0.04) -> float:
    """一串关节角（相邻之间再插值）途中的最小间隙。

    两指不算 skip 里的物品（要夹的那件在两指之间）；掌根 / 相机对所有物品都算；手臂连杆按半径 arm_margin 算。"""
    low = 9.0
    qs = [np.asarray(q, float) for q in qs]
    if len(qs) == 1:
        qs = qs * 2
    for qa, qb in zip(qs[:-1], qs[1:]):
        n = max(2, int(np.abs(qb - qa).max() / 0.04) + 1)
        for t in np.linspace(0, 1, n):
            q = qa + (qb - qa) * t
            low = min(low, obs.clearance(planner.gripper_points(q, half_open), skip),
                      obs.clearance(planner.palm_points(q)), obs.clearance(planner.arm_points(q)) - arm_margin)
    return low


#: 斜着夹立着的物品：夹点在物品顶面往下这么多。工具俯着的时候，夹点以上的那截物品朝掌根 / 相机方向伸，
#: 留长了会顶到相机（相机在指根上方 4.7 cm）。
GRASP_BELOW_TOP = 0.030


def plan_side_grasp(planner: Planner, obs: Obstacles, name: str, xy, z_top: float, width: float,
                    back: float = 0.09, lift: float = 0.05, below_top: float = GRASP_BELOW_TOP, log=None) -> dict | None:
    """立着的物品：工具斜向下、两指水平夹住靠近顶部的地方。在俯角 × 进近方位里挑间隙最大的可行解。

    返回 {pre, approach[], grasp, lift[], open_gap, clearance, pitch, yaw}。进近 = 沿工具轴从后上方直线插到位。"""
    xy = np.asarray(xy, float)
    open_gap = min(width + 0.028, 0.078)
    half = open_gap / 2
    z_grasp = max(z_top - below_top, obs.table_z + 0.035)
    best = None
    for pitch in (25, 35, 45, 18, 55):
        for yaw in (0.0, 0.25, -0.25, 0.5, -0.5):
            R = planner.tool_frame(xy, pitch, yaw)
            p_g = np.array([xy[0], xy[1], z_grasp])
            q_g = planner.reach(p_g, pitch, yaw)
            if q_g is None:
                continue
            q_pre = planner.solve(p_g - R[:, 0] * back, R, q_g)
            if q_pre is None:
                continue
            approach = planner.line(q_pre, p_g, step=0.01)
            up = planner.line(q_g, p_g + [0, 0, lift], step=0.01)
            if approach is None or up is None:
                continue
            c_in = path_clearance(planner, obs, [q_pre, *approach], half, skip=(name,))
            c_up = path_clearance(planner, obs, [q_g, *up], half, skip=(name,))
            c = min(c_in, c_up)
            if log:
                log(f"  俯角 {pitch} 方位 {yaw:+.2f}: 进近间隙 {c_in * 100:.1f} cm，抬起 {c_up * 100:.1f} cm")
            if best is None or c > best["clearance"]:
                best = {"pre": q_pre, "approach": approach, "grasp": q_g, "lift": up, "open_gap": open_gap,
                        "clearance": c, "pitch": pitch, "yaw": yaw, "R": R, "p_grasp": p_g}
    return best
