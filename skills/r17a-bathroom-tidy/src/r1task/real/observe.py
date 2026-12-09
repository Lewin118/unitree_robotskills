"""阶段二的感知：一次扫描 → 每件物品现在在哪、立着还是躺着、在不在杯子里 → 和记忆地图比对。

    python -m r1task.real.observe state/scan/s3 [state/memory/stage1.json]

输出 <scan>_obs.json 和每个视角的叠加图 <scan>_obs/*.jpg。
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from .calibrate import gripper_mask, load_views
from .camera import Camera
from .items import PROMPTS
from .memory_map import assign, candidates, hull, locate, sighting
from .views import TABLE_Z
from .world import read_memory

#: 质心离台面不到这么高 = 躺着（立着的杯子质心在 8 cm，躺着的最粗也就半径 3.5 cm）
LYING_BELOW = 0.045
MOVED_M = 0.03


def lying_pose(sights, cam: Camera, z_plane: float) -> dict | None:
    """躺着的物品：各视角的掩码投到过它中心高度的水平面上，取质心、主轴方向（模 180 度）和长 / 宽。"""
    cs, vecs, lens, wids = [], [], [], []
    for v, s in sights:
        pts = cam.to_plane(v["p"], v["R"], s["pix"], z_plane)[:, :2]
        if len(pts) < 20:
            continue
        c = pts.mean(0)
        w, V = np.linalg.eigh(np.cov((pts - c).T))
        ax = V[:, 1]
        a = math.atan2(ax[1], ax[0])
        vecs.append([math.cos(2 * a), math.sin(2 * a)])
        pr = (pts - c) @ ax
        lens.append(np.percentile(pr, 98) - np.percentile(pr, 2))
        pw = (pts - c) @ V[:, 0]
        wids.append(np.percentile(pw, 95) - np.percentile(pw, 5))
        cs.append(c)
    if not cs:
        return None
    m = np.mean(vecs, 0)
    return {"xy": np.median(cs, 0).round(4).tolist(), "yaw": round(0.5 * math.atan2(m[1], m[0]), 3),
            "yaw_agree": round(float(np.linalg.norm(m)), 2), "length": round(float(np.median(lens)), 3),
            "width": round(float(np.median(wids)), 3)}


def observe(folder, masks_pkl=None) -> dict:
    views = load_views(folder)
    cam = Camera.load()
    grip_free = gripper_mask(views) > 0
    cands = candidates(views, masks_pkl or str(Path(folder).parent / (Path(folder).name + "_masks.pkl")))
    per_item, shots = {}, Path(str(folder) + "_obs")
    shots.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(0)
    colours = {n: tuple(int(x) for x in rng.integers(60, 255, 3)) for n in PROMPTS}
    for v in views:
        got = assign(cands[v["name"]], cv2.cvtColor(v["img"], cv2.COLOR_BGR2RGB), grip_free)
        vis = v["img"].copy()
        for name, (score, m) in got.items():
            s = sighting(name, score, m, grip_free, m.shape)
            per_item.setdefault(name, []).append((v, s))
            vis[m] = (0.5 * vis[m] + 0.5 * np.array(colours[name])).astype(np.uint8)
            cv2.putText(vis, f"{name} {score:.2f}", (int(s["uv"][0]) - 30, int(s["uv"][1])), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (0, 0, 0), 1)
        cv2.imwrite(str(shots / f"{v['name']}.jpg"), vis)
    items = {}
    for name in PROMPTS:
        sights = per_item.get(name, [])
        est = locate(sights, cam)
        if est is None:
            continue
        c = np.array(est["xyz"])
        e = {"xyz": est["xyz"], "views": len(est["views"]), "residual_m": est["residual_m"], "score": est["score"],
             "width": est["width"]}
        e["lying"] = bool(c[2] - TABLE_Z < LYING_BELOW)
        if e["lying"]:
            lp = lying_pose(sights, cam, float(np.clip(c[2], TABLE_Z + 0.005, TABLE_Z + 0.04)))
            if lp:
                e.update(lp)
            e["z_top"] = round(float(TABLE_Z + 2 * max(c[2] - TABLE_Z, 0.008)), 3)
        else:
            col = hull(sights, cam, c, grip_free, TABLE_Z, column_r=max(est["width"] / 2, 0.012))
            free = hull(sights, cam, c, grip_free, TABLE_Z)
            e["xy"] = est["xyz"][:2]
            e["z_top"] = col["z_top"] if col else est["z_top"]
            e["z_bottom"] = col["z_bottom"] if col else None
            e["top_xy"] = free["top_xy"] if free else None
        items[name] = e
    # 在不在杯子里：立着、离某个立着的杯子的中心不到 6 cm、底悬空或者本来就是细长物
    for name, e in items.items():
        e["inside"] = None
        if name.startswith("cup") or e["lying"]:
            continue
        for cup in ("cup_green", "cup_pink"):
            if cup in items and not items[cup]["lying"] and name not in ("handwash", "cleanser"):
                if np.linalg.norm(np.array(e["xy"]) - items[cup]["xy"]) < 0.06:
                    e["inside"] = cup
    return {"scan": str(folder), "table_z": TABLE_Z, "items": items, "missing": [n for n in PROMPTS if n not in items]}


def diff(obs: dict, mem: dict) -> dict:
    """每件物品相对记忆地图的状态。"""
    out = {}
    for name, m in mem["items"].items():
        o = obs["items"].get(name)
        if o is None:
            out[name] = {"status": "missing"}
            continue
        d = float(np.linalg.norm(np.array(o["xy"]) - m["xyz"][:2]))
        want_in, now_in = m.get("inside"), o.get("inside")
        if o["lying"]:
            st = "lying"
        elif want_in != now_in:
            st = "out_of_cup" if want_in else "in_wrong_place"
        elif want_in:
            st = "ok"               # 在对的杯子里：位置跟着杯子走
        elif d > MOVED_M:
            st = "moved"
        else:
            st = "ok"
        out[name] = {"status": st, "dist_m": round(d, 3), "now_xy": o["xy"], "want_xy": [round(x, 4) for x in m["xyz"][:2]],
                     "want_inside": want_in, "now_inside": now_in}
    return out


if __name__ == "__main__":
    folder = sys.argv[1]
    mem = json.loads(Path(sys.argv[2]).read_text()) if len(sys.argv) > 2 else read_memory()
    obs = observe(folder)
    obs["diff"] = diff(obs, mem)
    Path(str(folder) + "_obs.json").write_text(json.dumps(obs, indent=1, ensure_ascii=False))
    for n, d in obs["diff"].items():
        o = obs["items"].get(n, {})
        extra = f"躺着 朝向 {math.degrees(o.get('yaw', 0)):.0f}° 长 {o.get('length')}" if o.get("lying") else f"顶 {o.get('z_top')}"
        print(f"{n:12s} {d['status']:14s} " + ("" if d["status"] == "missing" else
              f"现在 {np.round(d['now_xy'], 3)} 原来 {np.round(d['want_xy'], 3)} 差 {d['dist_m'] * 100:.1f} cm  {extra} 视角 {o.get('views')}"
              f"{'  在 ' + d['now_inside'] + ' 里' if d['now_inside'] else ''}"))
