"""找每件物品的夹力：夹住 → 抬 2 cm → 看腕部相机里物品有没有跟着夹爪走，从小力往上一级一级加。

    python -m r1task.real.grip_calib cleanser [--below-top 0.03] [--xy x y] [--z-top z] [--width w]

夹着的物品相对相机不动；打滑的话物品留在台面上，在画面里往下移。判据是两指之间那块画面抬起前后的平移量。
结果追加到 state/grip_calib.json。
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np

from .link import RealArm
from .motion import Obstacles, Planner, plan_side_grasp
from .scan import REST
from .views import TABLE_Z

LADDER = (0.25, 0.35, 0.50, 0.70, 0.95)
ROI = (slice(60, 300), slice(200, 440))        # 两指之间、指尖以上的那块画面
OUT = Path("state/grip_calib.json")


def shift(a, b) -> tuple[float, float]:
    """两帧的 ROI 之间的平移（px）和相关峰值。"""
    ga = cv2.cvtColor(a, cv2.COLOR_RGB2GRAY)[ROI].astype(np.float32)
    gb = cv2.cvtColor(b, cv2.COLOR_RGB2GRAY)[ROI].astype(np.float32)
    (dx, dy), resp = cv2.phaseCorrelate(ga, gb, cv2.createHanningWindow(ga.shape[::-1], cv2.CV_32F))
    return float(np.hypot(dx, dy)), float(resp)


def run(name: str, xy, z_top: float, width: float, below_top: float, lift_m: float = 0.02, speed: float = 0.12,
        body_top: float | None = None, max_force: float = 1.0, retreat: str = "axis") -> dict:
    items = json.loads(Path("state/memory/stage1.json").read_text())["items"]
    P, arm = Planner(), RealArm(speed=speed)
    obs = Obstacles(TABLE_Z, items)
    if body_top is not None:        # 瓶身到这里为止，再往上是细的泵头：掌根 / 相机只需要让开瓶身
        c = obs.cyl[name]
        obs.cyl[name] = (c[0], c[1], body_top)
    g = plan_side_grasp(P, obs, name, xy, z_top, width, below_top=below_top, lift=0.03)
    if g is None or g["clearance"] < 0.0:
        raise SystemExit(f"{name}: 没有可行的抓取（间隙 {None if g is None else round(g['clearance'], 3)}）")
    print(f"{name}: 俯角 {g['pitch']} 方位 {g['yaw']:+.2f} 夹点 z {g['p_grasp'][2]:+.3f} 间隙 {g['clearance'] * 100:.1f} cm 张开 {g['open_gap'] * 1000:.0f} mm")
    low = np.array([g["pre"][0], 0.20, 0, 0.20, 0, -0.30, 0])
    shots = Path(f"state/grip_calib/{name}")
    shots.mkdir(parents=True, exist_ok=True)

    def snap(tag):
        img = arm.grab()
        cv2.imwrite(str(shots / f"{tag}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        return img

    arm.grip(g["open_gap"])
    arm.move(low)
    arm.move(g["pre"])
    for q in g["approach"]:
        arm.move(q, settle_s=0.05)
    n_up = max(1, round(lift_m / 0.01))
    rows, chosen = [], None
    for k, force in enumerate([f for f in LADDER if f <= max_force]):
        gap = arm.grasp(force=force) if k == 0 else arm.squeeze(force)
        if gap < 0.004:
            print("  抓空了（夹口到 0）")
            break
        time.sleep(0.3)
        a = snap(f"f{force:.2f}_down")
        for q in g["lift"][:n_up]:
            arm.move(q, settle_s=0.05)
        time.sleep(0.5)
        b = snap(f"f{force:.2f}_up")
        d, resp = shift(a, b)
        gap_up = arm.gap
        held = d < 10.0 and resp > 0.15
        rows.append({"force": force, "gap_mm": round(gap * 1000, 1), "gap_up_mm": round(gap_up * 1000, 1),
                     "shift_px": round(d, 1), "corr": round(resp, 2), "held": bool(held)})
        print(f"  夹力 {force:.2f}: 夹口 {gap * 1000:.1f} mm，抬起后 {gap_up * 1000:.1f} mm，画面平移 {d:.1f} px（相关 {resp:.2f}）→ {'提起来了' if held else '打滑'}", flush=True)
        for q in g["lift"][:n_up - 1][::-1] + [g["grasp"]]:
            arm.move(q, settle_s=0.05)
        time.sleep(0.3)
        if held and chosen is None:
            chosen = force
            break
    arm.grip(g["open_gap"])
    if retreat == "back":
        # 头比颈宽的东西（泵头）：沿工具轴往后上方退会把它兜起来带走，先水平后撤让两指离开再抬
        p, _ = P.tcp(arm.q)
        u = np.array([p[0], p[1], 0.0]) / np.linalg.norm(p[:2])
        for q in P.line(arm.q, p - u * 0.08, step=0.01) or []:
            arm.move(q, settle_s=0.05)
        arm.move(g["pre"])
    else:
        for q in g["approach"][::-1][1:] + [g["pre"]]:
            arm.move(q, settle_s=0.05)
    arm.move(low)
    arm.move(REST, tol=0.08)
    arm.grip(0.0)
    arm.gripper_off()
    res = {"name": name, "min_force": chosen, "ladder": rows, "below_top": below_top, "pitch": g["pitch"],
           "z_grasp": round(float(g["p_grasp"][2]), 3), "t": time.strftime("%F %T")}
    allres = json.loads(OUT.read_text()) if OUT.is_file() else []
    OUT.write_text(json.dumps(allres + [res], indent=1, ensure_ascii=False))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("--below-top", type=float, default=0.03)
    ap.add_argument("--xy", type=float, nargs=2)
    ap.add_argument("--z-top", type=float)
    ap.add_argument("--width", type=float)
    ap.add_argument("--body-top", type=float)
    ap.add_argument("--max-force", type=float, default=1.0)
    ap.add_argument("--retreat", choices=["axis", "back"], default="axis")
    a = ap.parse_args()
    it = json.loads(Path("state/memory/stage1.json").read_text())["items"][a.name]
    r = run(a.name, a.xy or it["xyz"][:2], a.z_top if a.z_top is not None else it["z_top"],
            a.width or it["width"], a.below_top, body_top=a.body_top, max_force=a.max_force, retreat=a.retreat)
    print("最小能提起的夹力:", r["min_force"])
