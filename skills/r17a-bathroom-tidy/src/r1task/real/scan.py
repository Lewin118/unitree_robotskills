"""扫描：平面臂型（J3=J5=J7=0）三档高度 × J1 三个方位，外加一组只转腕的视角；每个视角拍一张并记下相机位姿。

    python -m r1task.real.scan state/scan/s1
"""
from __future__ import annotations

import sys

import numpy as np

from .link import RealArm
from .views import Views

#: (J2, J4, J6)：相机高 0.24 / 0.32 / 0.35 m，俯角 46 / 49 / 55 度，都停在物品区这一侧
TIERS = {"low": (0.20, 0.20, -0.30), "mid": (0.50, 0.65, -0.50), "high": (0.80, 0.95, -0.60)}
PANS = (-0.35, 0.0, 0.35)
from .link import REST_Q as REST  # noqa: E402  折叠静止位


#: 在 mid 居中位姿上只转腕（J5 小臂滚转、J6 俯仰、J7 腕滚转）和只转底座：相机几乎原地转，
#: 画面位移只取决于焦距 —— 标定时用来把焦距和安装俯仰分开。
MID = np.array([0.0, 0.50, 0.0, 0.65, 0.0, -0.50, 0.0])
TURNS = {"j7p": (6, 0.40), "j7n": (6, -0.40), "j6p": (5, 0.22), "j6n": (5, -0.20), "j5p": (4, 0.40), "j5n": (4, -0.40),
         "j1p": (0, 0.65), "j1n": (0, -0.65)}


def poses(turns: bool = True) -> list[tuple[str, np.ndarray]]:
    out = []
    for k, (tier, (j2, j4, j6)) in enumerate(TIERS.items()):
        for pan in (PANS if k % 2 == 0 else PANS[::-1]):       # 蛇形，相邻视角挨着
            side = "c" if pan == 0 else ("l" if pan < 0 else "r")       # 画面里相机偏左 / 居中 / 偏右
            out.append((f"{tier}_{side}", np.array([pan, j2, 0.0, j4, 0.0, j6, 0.0])))
        if tier == "mid" and turns:
            for name, (joint, d) in TURNS.items():
                q = MID.copy()
                q[joint] += d
                out.append((f"turn_{name}", q))
    return out


def run(out: str, speed: float = 0.15, turns: bool = True) -> None:
    arm, views = RealArm(speed=speed), Views()
    arm.grip(0.0)                   # 合上夹爪：张着的两指会挡掉画面下半
    start = arm.q
    q = start.copy()
    for name, goal in poses(turns):
        if not (views.clear(goal) and views.path_clear(q, goal)):
            print(f"{name}: 路径不够安全，跳过")
            continue
        q = arm.move(goal)
        m = arm.shot(f"{out}/{name}")
        print(f"{name}: q {np.round(q, 3)} 相机 {np.round(m['cam_p'], 3)}", flush=True)
    for goal in (np.array([0.0, 0.20, 0.0, 0.20, 0.0, -0.30, 0.0]), REST):
        arm.move(goal)
    print("回到静止位姿", np.round(arm.q, 3))


def near_poses(z: float = 0.17, pitch: float = 55.0) -> list[tuple[str, np.ndarray]]:
    """近场俯视：TCP 在台面上方约 19 cm、工具俯 55 度，相机几乎垂直往下看（相机比工具再俯 30 度）。
    东西被挪到底座跟前时，远眺的那组视角只能在画面底边、夹爪后面看到它们。"""
    from .motion import Planner
    P = Planner()
    out = []
    for k, r in enumerate((0.21, 0.31)):
        angs = (-0.8, -0.4, 0.0, 0.4, 0.8)
        for a in (angs if k % 2 == 0 else angs[::-1]):
            q = None
            for pt in (pitch, pitch - 5, pitch - 10, pitch - 15):      # 近处够不到那么陡，退而求其次
                q = P.reach([-r * np.cos(a), r * np.sin(a), z], pt)
                if q is not None:
                    break
            if q is not None:
                out.append((f"near{int(r * 100)}_{'lcr'[int(np.sign(a)) + 1]}{abs(int(a * 10))}", q))
    return out


def run_near(out: str, speed: float = 0.15) -> None:
    from .motion import Planner
    P = Planner()
    from .world import say
    say("act", "近场俯视扫描：相机在台面上方约 25 cm 往下看，两圈 × 五个方位", stage="explore", 存到=out)
    arm = RealArm(speed=speed)
    arm.grip(0.0)
    q = arm.q
    low = np.array([0.0, 0.20, 0.0, 0.20, 0.0, -0.30, 0.0])
    arm.move(low)
    q = low
    for name, goal in near_poses():
        via = np.array([goal[0], 0.20, 0.0, 0.20, 0.0, -0.30, 0.0]) if abs(goal[0] - q[0]) > 0.5 else None
        c = P.sweep_clear(q, goal, floor=-0.022)
        if c < 0.10:                # 没建图：途中夹爪离台面至少 10 cm（倒扣的杯子 11 cm 高，躺着的最高 8 cm）
            print(f"{name}: 途中离台面只有 {c * 100:.0f} cm，跳过")
            continue
        q = arm.move(goal)
        m = arm.shot(f"{out}/{name}")
        print(f"{name}: 相机 {np.round(m['cam_p'], 3)}", flush=True)
    arm.move(np.array([q[0], 0.20, 0.0, 0.20, 0.0, -0.30, 0.0]))
    arm.move(low)
    arm.move(REST, tol=0.08)
    arm.gripper_off()


def glance(out: str, spots, z: float = 0.17, pitch: float = 50.0, speed: float = 0.15, arm=None, tag: str = "g") -> list[dict]:
    """到几个点上方俯视各拍一张（spots = [(x, y)]：TCP 的水平位置，相机看到的是它前方约 5 cm 一带）。
    每做完一个动作用它看一眼结果；返回的每项带图和相机位姿，能直接喂给 look.find_parts(views=...)。"""
    from .motion import Planner
    P = Planner()
    arm = arm or RealArm(speed=speed)
    views = []
    for k, (x, y) in enumerate(spots):
        q = None
        for pt in (pitch, pitch - 8, pitch - 16, pitch + 8):
            q = P.reach([x, y, z], pt)
            if q is not None:
                break
        if q is None:
            print(f"glance: ({x:.2f}, {y:.2f}) 够不到")
            continue
        if P.sweep_clear(arm.q, q, floor=-0.022) < 0.09:
            arm.move(np.array([arm.q[0], 0.20, 0.0, 0.20, 0.0, -0.30, 0.0]))
        arm.move(q)
        m = arm.shot(f"{out}/{tag}{k}")
        views.append({"name": f"{tag}{k}", "img": __import__("cv2").cvtColor(m["img"], __import__("cv2").COLOR_RGB2BGR),
                      "q": np.array(m["q"]), "p": np.array(m["cam_p"]), "R": np.array(m["cam_R"])})
    return views


def load_glance(folder) -> list[dict]:
    """读回 glance() 存下的视角。"""
    import json
    from pathlib import Path

    import cv2
    out = []
    for f in sorted(Path(folder).glob("*.json")):
        m = json.loads(f.read_text())
        out.append({"name": f.stem, "img": cv2.imread(str(f.with_suffix(".jpg"))), "q": np.array(m["q"]),
                    "p": np.array(m["cam_p"]), "R": np.array(m["cam_R"])})
    return out


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[2] == "near":
        run_near(sys.argv[1])
    else:
        run(sys.argv[1] if len(sys.argv) > 1 else "state/scan/s1")
