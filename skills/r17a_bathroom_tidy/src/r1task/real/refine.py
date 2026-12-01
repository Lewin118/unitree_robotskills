"""记忆地图的精修：底面圆心、空间关系，以及用第三视角做的独立核对。

    python -m r1task.real.refine [扫描目录]          # 默认用 state/memory/stage1.json 里记的那次扫描

为什么要精修：掩码质心求交给的是「看得见的那部分表面」的中心，被夹爪挡掉一块、或者杯里插着东西时会偏 1~3 cm。
立着的物品，掩码的下沿就是它的底贴着台面的那条边，而台面高度是指尖量过的 —— 把下沿投到台面上、多个视角合起来拟合一个圆，
得到的是物品底面的圆心和半径，这才是「它立在哪」。
空间关系（谁在谁里面、左右顺序、相邻间隙、离纸盒多远）单独存一份：还原时照着关系摆，比照着绝对坐标更宽容也更贴近人的要求。
第三视角只用来核对（同样的办法在它的画面上再做一遍，比较两边的圆心），不参与结果。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

from .calibrate import gripper_mask, load_views
from .camera import Camera
from .items import BASE_R, INFO, PROMPTS, STANDING
from .memory_map import assign, candidates, sighting
from .views import TABLE_Z
from .world import MEMORY


def sightings(folder):
    """→ (views, cam, grip_free, {物品: [(视角, 观测)]}, {视角名: {物品: mask}})"""
    views = load_views(folder)
    cam = Camera.load()
    grip_free = gripper_mask(views) > 0
    cands = candidates(views, str(Path(folder).parent / (Path(folder).name + "_masks.pkl")))
    per_item, per_view = {}, {}
    for v in views:
        got = assign(cands[v["name"]], cv2.cvtColor(v["img"], cv2.COLOR_BGR2RGB), grip_free)
        per_view[v["name"]] = {n: m for n, (_, m) in got.items()}
        for name, (score, m) in got.items():
            per_item.setdefault(name, []).append((v, sighting(name, score, m, grip_free, m.shape)))
    return views, cam, grip_free, per_item, per_view


def bottom_pixels(mask, blocked) -> np.ndarray:
    """掩码每一列最靠下的像素（去掉两侧各 12% —— 那里是侧面的轮廓不是底边；去掉正下方被别的东西挡着 / 出画的列）。"""
    cols = np.nonzero(mask.any(0))[0]
    if len(cols) < 12:
        return np.zeros((0, 2))
    lo, hi = np.percentile(cols, [12, 88])
    h = mask.shape[0]
    out = []
    for u in cols:
        if u < lo or u > hi:
            continue
        v = int(np.nonzero(mask[:, u])[0].max())
        if v + 4 >= h or blocked[v + 2:v + 5, u].any():
            continue
        out.append((u, v + 0.5))
    return np.array(out, float) if out else np.zeros((0, 2))


def fit_circle(pts: np.ndarray, toward: np.ndarray, r_prior: float, r_lim=(0.012, 0.05), fixed: bool = False) -> dict | None:
    """台面上的一段弧 → 圆。弧只有朝相机的那一半，半径拟合不稳时退回用先验半径、只解圆心。toward = 从相机指向物品的水平方向。"""
    if len(pts) < 12:
        return None
    keep = np.ones(len(pts), bool)
    c, r = None, r_prior
    for _ in range(4):
        P = pts[keep]
        A = np.column_stack([2 * P, np.ones(len(P))])
        a, b, k = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
        c, r = np.array([a, b]), math.sqrt(max(k + a * a + b * b, 1e-9))
        ang = np.unwrap(np.sort(np.arctan2(P[:, 1] - c[1], P[:, 0] - c[0])))
        span = float(np.degrees(ang.max() - ang.min())) if len(ang) else 0.0
        free = (not fixed) and r_lim[0] <= r <= r_lim[1] and span >= 100
        if not free:                                    # 半径不可信：固定成先验值
            r = r_prior
            c0 = P.mean(0) + toward * r * 0.7
            c = least_squares(lambda x: np.linalg.norm(P - x, axis=1) - r, c0, loss="soft_l1", f_scale=0.003).x
        d = np.abs(np.linalg.norm(pts - c, axis=1) - r)
        new = d < max(0.004, 2.5 * np.median(d[keep]))
        if (new == keep).all():
            break
        keep = new
    d = np.abs(np.linalg.norm(pts[keep] - c, axis=1) - r)
    return {"xy": c, "r": float(r), "rms": float(np.sqrt(np.mean(d ** 2))), "n": int(keep.sum()), "span": round(span), "r_fitted": bool(free)}


def footprints(per_item, per_view, cam, grip_free, mem) -> dict:
    out = {}
    for name in STANDING:
        pts, cams = [], []
        for v, s in per_item.get(name, []):
            others = np.zeros_like(grip_free)
            for n2, m2 in per_view[v["name"]].items():
                if n2 != name:
                    others |= m2
            px = bottom_pixels(s["mask"], ~grip_free | others)
            if len(px) < 6:
                continue
            pts.append(cam.to_plane(v["p"], v["R"], px, TABLE_Z)[:, :2])
            cams.append(v["p"][:2])
        if not pts:
            continue
        P = np.vstack(pts)
        toward = P.mean(0) - np.mean(cams, 0)
        toward /= np.linalg.norm(toward)
        w = mem[name].get("width") or INFO[name]["w"]
        if name not in BASE_R:                          # 底不是圆的（洗手液是扁的、洗面奶立在盖上）：不拟合，用质心求交的结果
            continue
        f = fit_circle(P, toward, r_prior=BASE_R[name], fixed=True)
        if f and f["rms"] < 0.005:
            f["views"] = len(pts)
            out[name] = f
    return out


# -- 第三视角：只做核对 ---------------------------------------------------------

def scene_to_plane(calib: dict, uv: np.ndarray, z: float) -> np.ndarray:
    K, dist = np.array(calib["K"]), np.array(calib["dist"])
    R = cv2.Rodrigues(np.array(calib["rvec"]))[0]
    t = np.array(calib["tvec"])
    n = cv2.undistortPoints(uv.reshape(-1, 1, 2).astype(np.float64), K, dist).reshape(-1, 2)
    d = np.column_stack([n, np.ones(len(n))]) @ R              # 相机系方向 → base（R^T · d）
    o = -R.T @ t
    k = (z - o[2]) / d[:, 2]
    return o + d * k[:, None]


def scene_footprints(mem: dict) -> dict:
    from dashboard.frame_io import read_frame

    from . import scene_cam
    from .seg_server import segment_remote
    calib = scene_cam.load()
    data = read_frame(Path("frames/scene.jpg"))
    tmp = Path("/tmp/_scene_now.jpg")
    tmp.write_bytes(data)
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    cands = segment_remote(tmp, shape=img.shape[:2])
    free = np.ones(img.shape[:2], bool)
    got = assign(cands, cv2.cvtColor(img, cv2.COLOR_BGR2RGB), free)
    o = -cv2.Rodrigues(np.array(calib["rvec"]))[0].T @ np.array(calib["tvec"])
    out = {}
    for name in STANDING:
        if name not in got:
            continue
        others = np.zeros_like(free)
        for n2, (_, m2) in got.items():
            if n2 != name:
                others |= m2
        px = bottom_pixels(got[name][1], others)
        if len(px) < 8:
            continue
        P = scene_to_plane(calib, px, TABLE_Z)[:, :2]
        toward = P.mean(0) - o[:2]
        toward /= np.linalg.norm(toward)
        w = mem[name].get("width") or INFO[name]["w"]
        f = fit_circle(P, toward, r_prior=BASE_R.get(name, mem[name].get("base_r") or w / 2), fixed=True)
        if f and f["rms"] < 0.006:
            out[name] = f
    return out


# -- 空间关系 -------------------------------------------------------------------

def box_front(views, cam) -> float | None:
    """纸盒正面贴着台面的那条边的 x（几个视角的中位数）。"""
    from .look import find_parts
    xs = []
    for r in find_parts(None, ["cardboard box"], TABLE_Z, views=views):
        if r["area"] > 15000:
            xs.append(np.percentile(r["pts"][:, 0], 99))
    return float(np.median(xs)) if len(xs) >= 3 else None


def relations(items: dict, box_x: float | None) -> dict:
    stand = sorted([n for n in STANDING if n in items], key=lambda n: items[n]["base_xy"][1])
    rel = {"order_left_to_right": stand, "gaps": [], "inside": {}, "box_front_x": None if box_x is None else round(box_x, 3), "to_box": {}}
    for a, b in zip(stand[:-1], stand[1:]):
        ca, cb = np.array(items[a]["base_xy"]), np.array(items[b]["base_xy"])
        d = float(np.linalg.norm(cb - ca))
        rel["gaps"].append({"a": a, "b": b, "centre": round(d, 3), "edge": round(d - items[a]["base_r"] - items[b]["base_r"], 3)})
    ys = np.array([items[n]["base_xy"][1] for n in stand])
    xs = np.array([items[n]["base_xy"][0] for n in stand])
    if len(stand) >= 3:
        k, x0 = np.polyfit(ys, xs, 1)
        rel["row"] = {"x_at_y0": round(float(x0), 3), "slope": round(float(k), 3),
                      "off_line": {n: round(float(items[n]["base_xy"][0] - (x0 + k * items[n]["base_xy"][1])), 3) for n in stand}}
    for n in stand:
        if box_x is not None:
            rel["to_box"][n] = round(float(items[n]["base_xy"][0] - items[n]["base_r"] - box_x), 3)      # 物品后沿到纸盒正面
    for n, it in items.items():
        cup = it.get("inside")
        if not cup or cup not in items:
            continue
        c = np.array(items[cup]["base_xy"])
        top = np.array((it.get("hull") or {}).get("top_xy") or it["xyz"][:2])
        lean = top - c
        ang = math.degrees(math.atan2(lean[1], lean[0]))
        side = ("朝外（纸盒）" if abs(ang) > 135 else "朝机械臂" if abs(ang) < 45 else "朝右" if ang > 0 else "朝左")
        rel["inside"][n] = {"cup": cup, "top_offset": lean.round(3).tolist(), "leans": side if np.linalg.norm(lean) > 0.012 else "基本竖直",
                            "top_z": it.get("z_top")}
    for cup in ("cup_green", "cup_pink"):
        if cup in items:
            items[cup]["holds"] = sorted(n for n, r in rel["inside"].items() if r["cup"] == cup)
    return rel


def describe(mem: dict) -> list[str]:
    """空间关系的白话版（给看板和人看）。"""
    it, rel = mem["items"], mem["relations"]
    zh = lambda n: INFO[n]["zh"]
    out = ["从左到右：" + " → ".join(zh(n) for n in rel["order_left_to_right"])]
    for g in rel["gaps"]:
        out.append(f"{zh(g['a'])} 和 {zh(g['b'])}：中心相距 {g['centre'] * 100:.1f} cm，边到边 {g['edge'] * 100:.1f} cm")
    for cup in ("cup_green", "cup_pink"):
        if cup in it:
            out.append(f"{zh(cup)}里：" + ("、".join(f"{zh(n)}（{rel['inside'][n]['leans']}）" for n in it[cup].get("holds", [])) or "空的"))
    if rel.get("box_front_x") is not None:
        out.append("离纸盒正面：" + "，".join(f"{zh(n)} {d * 100:.1f} cm" for n, d in rel["to_box"].items()))
    if "row" in rel:
        out.append(f"四件排成一排（x ≈ {rel['row']['x_at_y0']:.3f}），最不齐的偏 {max(abs(v) for v in rel['row']['off_line'].values()) * 100:.1f} cm")
    return out


def run(folder: str | None = None, check_scene: bool = True) -> dict:
    mem = json.loads(MEMORY.read_text())
    folder = folder or mem["scan"].split("（")[0]
    views, cam, grip_free, per_item, per_view = sightings(folder)
    fp = footprints(per_item, per_view, cam, grip_free, mem["items"])
    for name, it in mem["items"].items():
        f = fp.get(name)
        if f:
            it.update({"base_xy": f["xy"].round(4).tolist(), "base_r": round(f["r"], 4), "base_rms": round(f["rms"], 4),
                       "base_n": f["n"], "base_views": f["views"], "base_span": f["span"], "base_r_fitted": f["r_fitted"],
                       "centroid_to_base": round(float(np.linalg.norm(f["xy"] - it["xyz"][:2])), 3)})
        elif name in STANDING:
            it.update({"base_xy": [round(v, 4) for v in it["xyz"][:2]], "base_r": round(it.get("width", 0.05) / 2, 4), "base_rms": None,
                       "base_views": len(it["views"]), "base_n": None, "base_span": None, "base_r_fitted": False, "centroid_to_base": 0.0})
    for name, it in mem["items"].items():               # 杯里的东西：位置跟杯子走
        if it.get("inside") in mem["items"]:
            it["base_xy"] = mem["items"][it["inside"]]["base_xy"]
    mem["relations"] = relations(mem["items"], box_front(views, cam))
    if check_scene:
        try:
            sf = scene_footprints(mem["items"])
            mem["scene_check"] = {n: {"xy": f["xy"].round(4).tolist(), "r": round(f["r"], 4),
                                      "delta": (f["xy"] - mem["items"][n]["base_xy"]).round(4).tolist(),
                                      "dist": round(float(np.linalg.norm(f["xy"] - mem["items"][n]["base_xy"])), 4)}
                                  for n, f in sf.items() if n in mem["items"] and "base_r" in mem["items"][n]}
        except Exception as e:                          # 第三视角没开 / 没标定：核对跳过，不影响建图
            mem["scene_check"] = {"error": repr(e)}
    mem["describe"] = describe(mem)
    MEMORY.write_text(json.dumps(mem, indent=1, ensure_ascii=False))
    return mem


if __name__ == "__main__":
    m = run(sys.argv[1] if len(sys.argv) > 1 else None)
    for n in STANDING:
        it = m["items"].get(n)
        if not it:
            continue
        sc = m.get("scene_check", {}).get(n)
        print(f"{INFO[n]['zh']:4s} 底面圆心 ({it['base_xy'][0]:+.3f}, {it['base_xy'][1]:+.3f}) 半径 {it['base_r'] * 100:.1f} cm"
              f" {'底面圆拟合' if it.get('base_rms') is not None else '质心求交'} 误差 {(it.get('base_rms') or it.get('residual_m') or 0) * 1000:.1f} mm，"
              f"{it.get('base_views')} 个视角 {it.get('base_n')} 点；比质心法挪了 {(it.get('centroid_to_base') or 0) * 100:.1f} cm"
              + (f"；第三视角差 {sc['dist'] * 100:.1f} cm {np.round(np.array(sc['delta']) * 100, 1).tolist()}" if sc else "；第三视角没看到底边"))
    print("\n".join(m["describe"]))
    if "error" in m.get("scene_check", {}):
        print("第三视角核对失败:", m["scene_check"]["error"])
