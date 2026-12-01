"""记忆地图：一次扫描（各视角的图 + 关节角）→ 每件物品在 base_link 里的位置 / 高度 / 谁在谁里面。

    python -m r1task.real.memory_map state/scan/s1 state/memory/stage1.json

SAM3 掩码 → 各视角的质心射线三角化出物品中心；再把掩码投到「过物品中心、正对相机的竖直面」上量出底 / 顶 / 宽。
"""
from __future__ import annotations

import json
import pickle
import sys
from pathlib import Path

import cv2
import numpy as np

from .calibrate import gripper_mask, load_views
from .camera import CALIB, Camera, triangulate
from .items import PROMPTS, STANDING
from .views import TABLE_Z


def colour_ok(name: str, img, mask) -> bool:
    """牙膏（绿点）和洗面奶（蓝字）SAM3 的提示词会互相认错：用颜色分开。"""
    px = img[mask].astype(int)                      # RGB
    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    green = float(np.mean((g > r + 18) & (g > b + 4)))
    blue = float(np.mean((b > r + 30) & (b > g + 8)))
    pink = float(np.mean((r > g + 20) & (r > b + 8)))
    if name == "toothpaste":
        return green > 0.10 and green > blue
    if name == "cleanser":
        return blue > 0.04 and green < 0.05
    if name == "cup_pink":
        return pink > 0.3
    if name == "cup_green":
        return green > 0.3
    if name == "handwash":
        return green < 0.08 and pink < 0.2
    return True


WHITE = ("handwash", "toothpaste", "cleanser")


def classify_white(img, mask) -> str | None:
    """三件白色的东西（洗手液 / 牙膏 / 洗面奶）SAM3 的提示词分不清：一律按颜色归类。
    量自 2026-11-20 的两组图（躺着的近场俯视、立着的远眺）：
      牙膏   = 青绿色的点阵（teal 0.28~0.57，立着；躺着 0.1 左右），几乎没有天蓝；
      洗手液 = 深蓝泵头（deep 0.33~0.46 立着，0.13~0.22 躺着），deep 至少是天蓝的三成；
      洗面奶 = 大片天蓝（sky 0.44~0.59），深蓝只有商标那一小块（deep ≤ 0.11，不到天蓝的四分之一）。"""
    px = img[mask].astype(int)
    r, g, b = px[:, 0], px[:, 1], px[:, 2]
    if np.mean((r > 170) & (g > 170) & (b > 170)) < 0.35:
        return None
    deep = float(np.mean((b > r + 70) & (b > g + 35)))
    teal = float(np.mean((g > r + 18) & (b < g + 12)))
    sky = float(np.mean((b > r + 30) & (b >= g + 12)))
    cyan = float(np.mean((b > r + 30) & (g > r + 10)))
    red = float(np.mean((r > g + 60) & (r > b + 40)))
    blue = max(sky, cyan)
    if teal >= 0.10 and sky < 0.15:
        return "toothpaste"
    if deep >= 0.06 and deep >= 0.30 * blue:
        return "handwash"
    if blue >= 0.30:
        return "cleanser"
    if cyan >= 0.08 or red >= 0.008:
        return "handwash"                   # 泵头没拍进来的瓶身：少量浅蓝花纹 / 红色商标
    return None


def segment(seg, img) -> dict:
    """一张图里每件物品的候选掩码 [(score, mask)]。"""
    out = {}
    for name, prompts in PROMPTS.items():
        out[name] = [(s, m) for p in prompts for m, s in seg.instances(img, p, min_score=0.3, max_area=0.6)]
    return out


def assign(cands: dict, img, grip_free) -> dict:
    """每件物品至多一个掩码：过颜色关，高分先占，和别的物品已占的掩码重叠过半就让开。"""
    claims = sorted(((s, n, m) for n, lst in cands.items() for s, m in lst), key=lambda c: -c[0])
    taken, out = [], {}
    for s, name, m in claims:
        m = m & grip_free
        if m.sum() < 150:
            continue
        if name in WHITE:
            name = classify_white(img, m)           # 提示词说它是哪件不算数
            if name is None:
                continue
        elif not colour_ok(name, img, m):
            continue
        if name in out:
            continue
        if any((m & m2).sum() > 0.5 * min(m.sum(), m2.sum()) for m2 in taken):
            continue
        taken.append(m)
        out[name] = (s, m)
    return out


def sighting(name, score, mask, grip_free, shape) -> dict:
    vv, uu = np.nonzero(mask)
    ring = cv2.dilate(mask.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool) & ~mask
    cut = float((ring & ~grip_free).sum()) / max(int(ring.sum()), 1)        # 轮廓有多少贴着夹爪：被挡的程度
    h, w = shape
    border = float(np.mean((uu < 3) | (uu > w - 4) | (vv < 3) | (vv > h - 4)))
    return {"name": name, "score": float(score), "uv": np.array([uu.mean(), vv.mean()]), "cut": cut, "border": border,
            "mask": mask,
            "pix": np.stack([uu, vv], 1)[:: max(1, len(uu) // 800)].astype(float), "n": int(len(uu))}


def hull(sights, cam: Camera, centre, grip_free, table_z: float, cell: float = 0.004, half: float = 0.10,
         top: float = 0.26, column_r: float | None = None) -> dict | None:
    """轮廓雕刻：物品中心周围的体素，凡是看得到它的视角里都落在掩码内的留下。

    视角都集中在物品的前上方，雕出来的形状会沿视线方向拉长（实测洗手液被拉成 10 cm 的斜柱）。
    column_r：只留中心正上方这个半径的竖直柱子里的体素 —— 立着的物品用它量底 / 顶才准。
    被夹爪挡住 / 出了画面的视角对那个体素不表态。"""
    ax = np.arange(-half, half + 1e-9, cell)
    gz = np.arange(table_z + cell / 2, top, cell)
    X, Y, Z = np.meshgrid(centre[0] + ax, centre[1] + ax, gz, indexing="ij")
    pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
    seen, votes = np.zeros(len(pts), int), np.zeros(len(pts), int)
    for v, s in sights:
        m = cv2.dilate(s["mask"].astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)     # 掩码边缘留 2 px 余量
        h, w = m.shape
        uvz = cam.project(v["p"], v["R"], pts)
        u, vv = np.round(uvz[:, 0]).astype(int), np.round(uvz[:, 1]).astype(int)
        ok = (uvz[:, 2] > 0.02) & (u >= 0) & (u < w) & (vv >= 0) & (vv < h)
        ok[ok] &= grip_free[vv[ok], u[ok]]
        seen += ok
        votes[ok] += m[vv[ok], u[ok]]
    keep = (seen >= max(2, int(0.5 * len(sights)))) & (votes >= np.ceil(0.9 * seen))
    if column_r is not None:
        keep &= np.linalg.norm(pts[:, :2] - np.asarray(centre)[:2], axis=1) < column_r
    if keep.sum() < 20:
        return None
    P = pts[keep]
    c = P.mean(0)
    w_, V_ = np.linalg.eigh(np.cov((P - c).T))
    axis = V_[:, 2] * (1 if V_[2, 2] >= 0 else -1)              # 主轴，取朝上的那个方向
    along = (P - c) @ axis
    z_lo, z_hi = np.percentile(P[:, 2], [1, 99])
    # 占地：贴着台面那 2 cm 的体素（立着的东西的底），和整体在水平面上的范围
    foot = P[P[:, 2] < z_lo + 0.02]
    ext = np.ptp(np.percentile(P[:, :2] @ np.array([[1, 0], [0, 1.0]]), [2, 98], axis=0), axis=0)
    return {"centre": c.round(4).tolist(), "foot_xy": foot[:, :2].mean(0).round(4).tolist(),
            "z_bottom": round(float(z_lo), 3), "z_top": round(float(z_hi), 3),
            "axis": axis.round(3).tolist(), "tilt_deg": round(float(np.degrees(np.arccos(min(1.0, abs(axis[2]))))), 1),
            "length": round(float(np.ptp(np.percentile(along, [1, 99]))), 3),
            "thick": round(float(2 * np.sqrt(w_[1] * 3)), 3) if w_[1] > 0 else 0.0,
            "extent_xy": [round(float(e), 3) for e in ext], "voxels": int(keep.sum()),
            "top_xy": P[P[:, 2] > z_hi - 0.02][:, :2].mean(0).round(4).tolist()}


def locate(sights: list[tuple[dict, dict]], cam: Camera) -> dict | None:
    """一件物品在各视角的观测 → 中心（三角化）、竖直范围、宽度。"""
    clean = [(v, s) for v, s in sights if s["cut"] < 0.12 and s["border"] < 0.02]
    use = clean if len(clean) >= 2 else sights
    if len(use) < 2:
        return None
    rays = [cam.rays(v["p"], v["R"], s["uv"][None]) for v, s in use]
    o, d = [r[0] for r in rays], [r[1][0] for r in rays]
    c, res = triangulate(o, d)
    if len(use) >= 3:                                   # 去掉离交点最远的一条再算（一次认错不带偏）
        dist = [np.linalg.norm((np.eye(3) - np.outer(di, di)) @ (c - oi)) for oi, di in zip(o, d)]
        if max(dist) > 0.02:
            k = int(np.argmax(dist))
            use = use[:k] + use[k + 1:]
            o, d = o[:k] + o[k + 1:], d[:k] + d[k + 1:]
            c, res = triangulate(o, d)
    zs, ws = [], []
    for v, s in use:
        p, dirs = cam.rays(v["p"], v["R"], s["pix"])
        n = c - p
        n[2] = 0
        n /= np.linalg.norm(n)                          # 竖直面的法向：水平指向物品
        t = ((c - p) @ n) / (dirs @ n)
        pts = p + dirs * t[:, None]
        side = np.cross([0, 0, 1.0], n)
        zs.append(np.percentile(pts[:, 2], [2, 98]))
        ws.append(np.ptp(np.percentile((pts - c) @ side, [3, 97])))
    zs = np.array(zs)
    return {"xyz": c.round(4).tolist(), "residual_m": round(res, 4), "views": [v["name"] for v, _ in use],
            "clean_views": len(clean), "z_bottom": round(float(np.median(zs[:, 0])), 3),
            "z_top": round(float(np.median(zs[:, 1])), 3), "width": round(float(np.median(ws)), 3),
            "score": round(float(np.mean([s["score"] for _, s in use])), 2)}


def candidates(views, masks_pkl=None) -> dict:
    """{视角名: {物品名: [(score, mask)]}}。有缓存读缓存；否则走常驻的分割服务，没起就自己加载模型。
    分割最慢（每个视角约 6 s），结果存进 masks_pkl，改估计方法时不用重跑。"""
    from . import seg_server
    shape = views[0]["img"].shape[:2]
    if masks_pkl and Path(masks_pkl).is_file():
        raw = pickle.load(open(masks_pkl, "rb"))
        return {k: seg_server.unpack(v, shape) for k, v in raw.items()}
    if seg_server.alive():
        cands = {}
        for v in views:
            tmp = Path(masks_pkl or "/tmp/r1seg").parent / f"_seg_{v['name']}.jpg"
            cv2.imwrite(str(tmp), v["img"])
            cands[v["name"]] = seg_server.segment_remote(tmp, shape=shape)
            tmp.unlink(missing_ok=True)
    else:
        from ..common.segmenter import ArmSegmenter
        seg = ArmSegmenter()
        cands = {v["name"]: segment(seg, cv2.cvtColor(v["img"], cv2.COLOR_BGR2RGB)) for v in views}
    if masks_pkl:
        pickle.dump({k: seg_server.pack(v) for k, v in cands.items()}, open(masks_pkl, "wb"))
    return cands


def build(folder, out, masks_pkl=None) -> dict:
    views = load_views(folder)
    cam = Camera.load()
    grip_free = gripper_mask(views) > 0
    cands = candidates(views, masks_pkl)
    per_item, shots = {}, Path(out).with_suffix("")
    shots.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(0)
    colours = {n: tuple(int(x) for x in rng.integers(60, 255, 3)) for n in PROMPTS}
    for v in views:
        rgb = cv2.cvtColor(v["img"], cv2.COLOR_BGR2RGB)
        got = assign(cands[v["name"]], rgb, grip_free)
        vis = v["img"].copy()
        for name, (score, m) in got.items():
            s = sighting(name, score, m, grip_free, m.shape)
            per_item.setdefault(name, []).append((v, s))
            vis[m] = (0.5 * vis[m] + 0.5 * np.array(colours[name])).astype(np.uint8)
            cv2.putText(vis, f"{name} {score:.2f}", (int(s["uv"][0]) - 30, int(s["uv"][1])), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (0, 0, 0), 1)
        cv2.imwrite(str(shots / f"{v['name']}_seg.jpg"), vis)
    items = {}
    for name in PROMPTS:
        est = locate(per_item.get(name, []), cam)
        if est is not None:
            est["hull"] = hull(per_item[name], cam, np.array(est["xyz"]), grip_free, TABLE_Z)
            col = hull(per_item[name], cam, np.array(est["xyz"]), grip_free, TABLE_Z, column_r=max(est["width"] / 2, 0.012))
            est["column"] = None if col is None else {"z_bottom": col["z_bottom"], "z_top": col["z_top"]}
            items[name] = est
    # 谁插在谁里面：不是杯子 / 瓶子的东西，离哪个杯子的中心不到 7 cm 就算在它里面（哪支牙刷在哪个杯子里每次摆的可以不一样）
    cups = [c for c in ("cup_green", "cup_pink") if c in items]
    for name, est in items.items():
        est["inside"] = None
        if name in STANDING or not cups:
            pass
        else:
            d = {c: float(np.linalg.norm(np.array(est["xyz"][:2]) - items[c]["xyz"][:2])) for c in cups}
            host = min(d, key=d.get)
            if d[host] < 0.07:
                est["inside"] = host
                est["offset_in_host"] = (np.array(est["xyz"][:2]) - items[host]["xyz"][:2]).round(3).tolist()
        h = est.get("hull")
        if h:
            # 立 / 躺看雕出来的形状：贴着台面、顶高不到 6 cm、水平方向比竖直方向长 = 躺着
            height = h["z_top"] - TABLE_Z
            est["lying"] = bool(h["z_bottom"] < TABLE_Z + 0.02 and height < 0.065 and max(h["extent_xy"]) > 1.3 * height)
            col = est.get("column") or h
            est["z_top"], est["z_bottom"] = col["z_top"], col["z_bottom"]
    m = {"frame": "base_link (x 朝后、物品在 -x；y：相机画面的右边是 +y；z 朝上)", "table_z": TABLE_Z,
         "scan": str(folder), "camera": json.loads(CALIB.read_text())["camera"],
         "items": items, "missing": [n for n in PROMPTS if n not in items]}
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    Path(out).write_text(json.dumps(m, indent=1, ensure_ascii=False))
    return m


if __name__ == "__main__":
    folder = sys.argv[1] if len(sys.argv) > 1 else "state/scan/s1"
    out = sys.argv[2] if len(sys.argv) > 2 else "state/memory/stage1.json"
    m = build(folder, out, masks_pkl=str(Path(folder).parent / (Path(folder).name + "_masks.pkl")))
    for n, e in m["items"].items():
        h = e.get("hull") or {}
        print(f"{n:12s} 中心 {np.round(e['xyz'], 3)} 宽 {e['width']:.3f} 视角 {len(e['views'])} | 柱: 底 {e['z_bottom']:+.3f} 顶 {e['z_top']:+.3f} | 雕刻: 底 {h.get('z_bottom', 0):+.3f} 顶 {h.get('z_top', 0):+.3f} "
              f"落脚 {h.get('foot_xy')} 顶部 {h.get('top_xy')} 水平范围 {h.get('extent_xy')} 倾 {h.get('tilt_deg')}° "
              f"{'躺' if e.get('lying') else '立'} {'在 ' + e['inside'] + ' 里' if e.get('inside') else ''}")
    print("没找到:", m["missing"])
