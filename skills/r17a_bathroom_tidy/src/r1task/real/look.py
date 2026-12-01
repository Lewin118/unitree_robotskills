"""找物品的某个部位（泵头、杯口、刷头、封尾……）：给提示词，在几个视角里分割，把掩码投到给定高度的水平面上。

    python -m r1task.real.look state/scan/s4 0.005 "blue pump head" "white soap bottle" [--views near21_c0 near21_l4]

抓「应该朝上的那一端」之前用它定位那一端。每个掩码给出：平面上的质心、主轴方向、长宽、几种颜色的占比。
"""
from __future__ import annotations

import argparse
import math

import cv2
import numpy as np

from .calibrate import gripper_mask, load_views
from .camera import Camera
from .seg_server import segment_remote


def colours(img, mask) -> dict:
    px = img[mask].astype(int)
    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    return {"deep_blue": float(np.mean((b > r + 70) & (b > g + 35))), "cyan": float(np.mean((b > r + 30) & (g > r + 10))),
            "green": float(np.mean((g > r + 18) & (g > b + 4))), "pink": float(np.mean((r > g + 20) & (r > b + 8))),
            "white": float(np.mean((r > 170) & (g > 170) & (b > 170))), "dark": float(np.mean(px.max(1) < 70)),
            "cream": float(np.mean((r > 150) & (g > 130) & (b < g - 15) & (r - b > 30)))}


def find_parts(folder, prompts, z_plane: float, view_names=None, min_score: float = 0.3, views=None) -> list[dict]:
    views = views or load_views(folder)
    cam = Camera.load()
    grip_free = gripper_mask(views) > 0 if len(views) >= 4 else np.ones(views[0]["img"].shape[:2], bool)
    out = []
    for v in views:
        if view_names and v["name"] not in view_names:
            continue
        img = cv2.cvtColor(v["img"], cv2.COLOR_BGR2RGB)
        tmp = f"/tmp/_look_{v['name']}.jpg"
        cv2.imwrite(tmp, v["img"])
        for prompt, lst in segment_remote(tmp, prompts=list(prompts), min_score=min_score).items():
            for score, m in lst:
                m = m & grip_free
                if m.sum() < 80:
                    continue
                vv, uu = np.nonzero(m)
                pix = np.stack([uu, vv], 1)[:: max(1, len(uu) // 800)].astype(float)
                pts = cam.to_plane(v["p"], v["R"], pix, z_plane)[:, :2]
                c = pts.mean(0)
                w, V = np.linalg.eigh(np.cov((pts - c).T))
                ax = V[:, 1]
                pr = (pts - c) @ ax
                border = float(np.mean((uu < 3) | (uu > m.shape[1] - 4) | (vv < 3) | (vv > m.shape[0] - 4)))
                out.append({"view": v["name"], "prompt": prompt, "score": round(float(score), 2), "uv": [float(uu.mean()), float(vv.mean())],
                            "area": int(m.sum()), "xy": c, "axis": ax, "yaw_deg": math.degrees(math.atan2(ax[1], ax[0])),
                            "length": float(np.percentile(pr, 98) - np.percentile(pr, 2)),
                            "width": float(np.ptp(np.percentile((pts - c) @ V[:, 0], [5, 95]))),
                            "ends": [c + ax * np.percentile(pr, 2), c + ax * np.percentile(pr, 98)],
                            "border": border, "col": colours(img, m), "mask": m, "pts": pts})
    return out


def triangulate_part(parts: list[dict], views: list[dict], pick) -> tuple[np.ndarray, float] | None:
    """同一个部位在几个视角里的掩码质心射线求交 → 三维位置（不用假设它在哪个高度）。pick(part) 选出是它的那些掩码。"""
    from .camera import triangulate
    cam = Camera.load()
    by = {v["name"]: v for v in views}
    best = {}
    for r in parts:
        if pick(r) and (r["view"] not in best or r["score"] > best[r["view"]]["score"]):
            best[r["view"]] = r
    if len(best) < 2:
        return None
    o, d = [], []
    for name, r in best.items():
        p, dirs = cam.rays(by[name]["p"], by[name]["R"], np.array([r["uv"]]))
        o.append(p)
        d.append(dirs[0])
    return triangulate(o, d)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("z", type=float)
    ap.add_argument("prompts", nargs="+")
    ap.add_argument("--views", nargs="*")
    a = ap.parse_args()
    for r in find_parts(a.folder, a.prompts, a.z, a.views):
        col = " ".join(f"{k} {x:.2f}" for k, x in r["col"].items() if x > 0.03)
        print(f"{r['view']:10s} [{r['prompt']}] {r['score']:.2f} 像素 ({r['uv'][0]:.0f},{r['uv'][1]:.0f}) 面积 {r['area']:5d} → xy {np.round(r['xy'], 3)} "
              f"朝向 {r['yaw_deg']:+.0f}° 长 {r['length'] * 100:.1f} 宽 {r['width'] * 100:.1f} cm 贴边 {r['border']:.2f} | {col}")
