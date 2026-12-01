"""阶段二的整条流程：看 → 定计划 → 逐件做 → 每件做完复看。

    python -m r1task.real.tidy look          # 只看、出计划（不动机械臂），结果画在 state/tidy/look.jpg
    python -m r1task.real.tidy run [物品…]   # 做（不给物品 = 按 items.ORDER 全做）

先验（都是真机上试出来的，见 docs/lessons.zh.md）：
  · 这台臂只能让物品朝外的那头朝上 → 「朝上端」直接取离底座远的那一端，不用认哪头是头；
  · 杯里的东西竖直放进去（skills.into_cup）；立在台面上的先原地竖起来（stand_up）再挪到原位（move_standing）；
  · 杯子没被动过（离记忆位置 < 2.5 cm）就用记忆地图里腕部相机量的位置。
感知目前用第三视角相机（一张图看全台面）；TODO 换成腕部近场扫描（world.estimate）。
"""
from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from dashboard.frame_io import read_frame

from . import scene_cam
from .items import HANDLING, INFO, ORDER
from .look import colours
from .refine import bottom_pixels, scene_footprints, scene_to_plane
from .seg_server import segment_remote
from .views import TABLE_Z
from .world import MEMORY, World, say

OUT = Path("state/tidy")
PROMPTS = {"toothpaste": ("toothpaste tube", "white tube"), "cleanser": ("facial cleanser tube", "white and blue tube", "white tube"),
           "handwash": ("hand soap pump bottle", "white soap bottle"), "brush_black": ("black toothbrush",),
           "brush_cream": ("beige toothbrush", "toothbrush")}


def scene_image():
    data = read_frame(Path("frames/scene.jpg"))
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "_scene.jpg").write_bytes(data)
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)


WRIST_Q = [[pan, 0.80, 0.0, 0.95, 0.0, -0.60, 0.0] for pan in (0.0, 0.40, -0.40)]     # 腕部相机俯看那一排（scan 的 high 档）


def look_wrist(arm, name: str) -> dict | None:
    """只用腕部相机找一件躺着的白色物品（牙膏 / 洗面奶 / 洗手液）：第三视角看不到它（出画 / 被挡）时用。
    抬到高位左右各看一眼，SAM3 分割 → 按颜色认 → 掩码投到台面 → 主轴两端。返回和 look()["items"][name] 同样的字段。"""
    from .look import find_parts
    from .memory_map import classify_white
    best = None
    for k, q in enumerate(WRIST_Q):
        arm.move(np.array(q))
        s = arm.shot(OUT / f"wrist_{k}")
        p, R = arm.camera(np.array(s["q"]))
        bgr = cv2.cvtColor(s["img"], cv2.COLOR_RGB2BGR)
        for r in find_parts(None, PROMPTS[name], TABLE_Z + INFO[name]["t"] / 2, views=[{"name": f"w{k}", "img": bgr, "p": p, "R": R}]):
            cls = classify_white(s["img"], r["mask"])
            if cls == "toothpaste" or r["border"] > 0.02 or (cls != name and name != "cleanser"):
                continue                                    # 洗面奶背面朝上时是全白的（没有蓝色图案），颜色认不出，靠尺寸把关
            if not (0.6 * INFO[name]["h"] < r["length"] < 1.3 * INFO[name]["h"] and r["length"] > 1.6 * r["width"]):
                continue                                    # 只认躺着的：立着的投到台面上会被拉长，尺寸对不上
            rank = r["score"] * r["area"] * (3 if cls == name else 1)
            if best is None or rank > best["rank"]:
                best = {**r, "img": s["img"], "cam_xy": p[:2], "rank": rank, "cls": cls, "jpg": str(OUT / f"wrist_{k}.jpg")}
        if best is not None:
            break
    if best is None:
        return None
    a, b = best["ends"]
    top, bottom = (a, b) if np.linalg.norm(a) > np.linalg.norm(b) else (b, a)
    # 该朝上的那头是不是朝外：洗面奶盖子朝下立（盖子 = 没有蓝色图案的那头），洗手液泵头（深蓝）朝上
    head_out = None
    vv, uu = np.nonzero(best["mask"])
    px = best["img"][vv, uu][:: max(1, len(uu) // 800)].astype(int)
    pr = (best["pts"] - best["xy"]) @ best["axis"]
    if name in ("cleanser", "handwash") and len(px) == len(pr):
        blue = (px[:, 2] > px[:, 0] + 30) if name == "cleanser" else ((px[:, 2] > px[:, 0] + 70) & (px[:, 2] > px[:, 1] + 35))
        lo, hi = pr < np.percentile(pr, 22), pr > np.percentile(pr, 78)
        e_lo, e_hi = best["xy"] + best["axis"] * pr[lo].mean(), best["xy"] + best["axis"] * pr[hi].mean()
        up_end = (e_lo if blue[lo].mean() > blue[hi].mean() else e_hi)      # 两种都是「蓝得多的那头朝上」
        head_out = bool(np.linalg.norm(up_end - top) < np.linalg.norm(up_end - bottom))
        if name == "cleanser" and max(blue[lo].mean(), blue[hi].mean()) < 0.15:     # 背面朝上，两头都不蓝：让模型看图说盖子在哪头
            from . import judge
            x0, x1, y0, y1 = max(uu.min() - 60, 0), uu.max() + 60, max(vv.min() - 60, 0), vv.max() + 60
            crop = cv2.resize(cv2.cvtColor(best["img"], cv2.COLOR_RGB2BGR)[y0:y1, x0:x1], None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
            ans = judge.choose([("腕部相机（放大）", cv2.imencode(".jpg", crop)[1].tobytes())],
                               "画面中间躺着一支白色的洗面奶软管。它的盖子（圆柱形的硬塑料头）在软管的哪一头：靠画面上方（离相机远）的那头，还是靠画面下方（离相机近）的那头？"
                               "另一头是压扁封口的尾巴。", ["far", "near"])
            say("observe", f"洗面奶背面朝上，颜色分不出头尾 → 看图判断：盖子在{'远' if ans.get('choice') == 'far' else '近'}端"
                           f"（{ans.get('choice')}，把握 {ans.get('confidence')}）{ans.get('reason', ans.get('error', ''))}", stage="inspect")
            if ans.get("choice") in ("far", "near") and ans.get("confidence", 0) >= 0.6:
                head_out = ans["choice"] == "near"          # 相机在底座这边：远端 = 朝外端。盖子在近端 = 封口朝外 = 可以直接竖
            else:
                head_out = None
    home = np.array(json.loads(MEMORY.read_text())["items"][name].get("base_xy") or json.loads(MEMORY.read_text())["items"][name]["xyz"][:2])
    return {"pose": "lying", "top": np.round(top, 4).tolist(), "bottom": np.round(bottom, 4).tolist(), "xy": np.round(best["xy"], 4).tolist(),
            "length": round(best["length"], 3), "width": round(best["width"], 3), "score": best["score"], "source": "wrist", "head_out": head_out,
            "dist_to_home": round(float(np.linalg.norm(best["xy"] - home)), 3)}


def _mine(name: str, rgb, m) -> bool:
    c = colours(rgb, m)
    vv, uu = np.nonzero(m)
    (_, (w, h), _) = cv2.minAreaRect(np.stack([uu, vv], 1).astype(np.float32))
    slim = min(w, h) < 0.25 * max(w, h)
    if name in ("toothpaste", "cleanser", "handwash"):
        # 第三视角的画面偏暗，白色到不了腕部相机那套阈值（memory_map.classify_white），这里只看有颜色的部分：
        # 牙膏 = 青绿点阵、几乎没有天蓝；洗面奶 = 大片天蓝（含深蓝商标）；剩下不细长的白瓶子 = 洗手液
        px = rgb[m].astype(int)
        r, g, b = px[:, 0], px[:, 1], px[:, 2]
        teal = float(np.mean((g > r + 18) & (b < g + 12)))
        sky = float(np.mean((b > r + 30) & (b >= g + 12)))
        if slim or c["pink"] > 0.4 or (c["green"] > 0.5 and c["cyan"] > 0.5):
            return False
        deep = float(np.mean((b > r + 70) & (b > g + 35)))
        red = float(np.mean((r > g + 60) & (r > b + 40)))
        # 牙膏字面朝上躺着时绿点只占 5% 左右（11-23 被认成洗手液）：先用洗手液独有的深蓝泵头 / 红商标排除，再看绿点，最后看长宽比
        if sky >= 0.35:
            kind = "cleanser"
        elif deep >= 0.03 or red >= 0.01:
            kind = "handwash"
        elif teal >= 0.03 or min(w, h) < 0.33 * max(w, h):
            kind = "toothpaste"
        else:
            kind = "handwash"
        return kind == name
    if name == "brush_black":
        return slim and c["dark"] > 0.4
    return slim and c["dark"] < 0.2 and c["pink"] < 0.5 and c["green"] < 0.3


def _cup_base_px(mask) -> np.ndarray:
    """杯子掩码里「杯身底边中点」的像素。把手会伸到杯身下面（粉杯把手朝相机时差 3~4 cm）：
    只认够宽的行（行宽 ≥ 最宽行的 55%）里最靠下的那几行。"""
    rows = np.nonzero(mask.any(1))[0]
    width = mask[rows].sum(1)
    wide = rows[width >= 0.55 * width.max()]
    v = int(np.percentile(wide, 97))
    band = mask[max(v - 4, 0): v + 1]
    uu = np.nonzero(band.any(0))[0]
    return np.array([float(np.median(uu)), float(v)])


def _cups(rgb, calib, cam_o) -> dict:
    """两只杯子的底面圆心：按颜色找到杯子的掩码，取掩码最靠下（= 最靠近相机）的那一小段底边投到台面，再往远离相机的方向退一个底面半径。
    只认立着的（掩码在画面里竖着比横着长不了多少，且底边够宽）。"""
    from .items import BASE_R
    out = {}
    cands = segment_remote(OUT / "_scene.jpg", prompts=["green cup", "pink cup", "cup"], shape=rgb.shape[:2])
    for cup, key in (("cup_green", "green"), ("cup_pink", "pink")):
        best = None
        for lst in cands.values():
            for sc, m in lst:
                if not 2500 < m.sum() < 60000:
                    continue
                c = colours(rgb, m)
                if (c["green"] > 0.5 and c["cyan"] > 0.3) if key == "green" else (c["pink"] > 0.5):
                    if best is None or m.sum() > best.sum():
                        best = m
        if best is None:
            continue
        foot = scene_to_plane(calib, _cup_base_px(best)[None], TABLE_Z)[0][:2]
        away = foot - cam_o[:2]
        away /= np.linalg.norm(away)
        out[cup] = {"xy": foot + away * BASE_R[cup]}
    return out


CUP_VIEW_Q = [0.0, 0.50, 0.0, 0.65, 0.0, -0.50, 0.0]      # 腕部相机一眼看到两只杯子（scan 的 mid 档）


def cups_wrist(arm) -> dict:
    """用腕部相机量两只杯子的底面圆心（第三视角从侧面看高的东西，底边认不准，粉杯差过 6 cm）。
    杯子掩码最靠下的一小段 = 底面靠底座的那条边，投到台面，再往外退一个底面半径。"""
    from .camera import Camera
    from .items import BASE_R
    cam = Camera.load()
    arm.grip(0.0)
    out, size = {}, {}
    for k, pan in enumerate((0.30, -0.30)):             # 正对着看的话合拢的夹爪挡在画面正中，左右各偏一点看
        q = np.array(CUP_VIEW_Q)
        q[0] = pan
        arm.move(q)
        s = arm.shot(OUT / f"wcup{k}")
        p, R = arm.camera(np.array(s["q"]))
        cands = segment_remote(OUT / f"wcup{k}.jpg", prompts=["green cup", "pink cup", "cup"], shape=s["img"].shape[:2])
        for cup, key in (("cup_green", "green"), ("cup_pink", "pink")):
            best = None
            for lst in cands.values():
                for sc, m in lst:
                    if m.sum() < 1500:
                        continue
                    c = colours(s["img"], m)
                    if ((c["green"] > 0.5 and c["cyan"] > 0.3) if key == "green" else c["pink"] > 0.5) and (best is None or m.sum() > best.sum()):
                        best = m
            if best is None:
                continue
            vv, uu = np.nonzero(best)
            if vv.max() > 472 or best.sum() < size.get(cup, 0):       # 底边出画的不要；两个视角都看到就用看得大的
                continue
            near = cam.to_plane(p, R, _cup_base_px(best)[None], TABLE_Z)[0][:2]
            size[cup] = best.sum()
            out[cup] = {"xy": (near + near / np.linalg.norm(near) * BASE_R[cup]).round(4).tolist(), "near": near.round(4).tolist()}
    return out


def tilt_in_scene(name: str, foot_xy) -> float | None:
    """夹在手里、底已经触台的物品本身离竖直还有多少度（朝外为正）——看物品，不看夹爪。
    第三视角里把它分割出来，掩码主轴和「落脚点处竖直方向 / 朝外水平方向在画面里的投影」比。看不清返回 None。"""
    calib = scene_cam.load()
    img = scene_image()
    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    foot = np.asarray(foot_xy, float)
    out = foot / np.linalg.norm(foot)
    f, fv, fo = scene_cam.project(calib, [[*foot, TABLE_Z], [*foot, TABLE_Z + 0.1], [*(foot + out * 0.1), TABLE_Z]])
    cands = segment_remote(OUT / "_scene.jpg", prompts=list(PROMPTS[name]), shape=img.shape[:2])
    best = None
    for lst in cands.values():
        for sc, m in lst:
            vv, uu = np.nonzero(m)
            if not 800 < len(uu) < 60000 or colours(rgb, m)["dark"] > 0.5:
                continue
            low = np.array([uu[vv > np.percentile(vv, 95)].mean(), np.percentile(vv, 98)])
            d = float(np.linalg.norm(low - f))
            if d < 70 and (best is None or len(uu) > best[0]):
                best = (len(uu), m)
    if best is None:
        return None
    vv, uu = np.nonzero(best[1])
    pv = np.stack([uu, vv], 1).astype(float)
    pv -= pv.mean(0)
    w, V = np.linalg.eigh(np.cov(pv.T))
    if w[1] < 3.0 * w[0]:                               # 不够细长：被夹爪挡得只剩一小块，主轴不可信
        return None
    a = V[:, 1]
    al, be = np.linalg.solve(np.stack([fv - f, fo - f], 1), a)       # a = al·竖直 + be·朝外（画面里的仿射近似）
    if al < 0:
        al, be = -al, -be
    cv2.imwrite(str(OUT / f"tilt_{name}.jpg"), cv2.addWeighted(img, 0.6, cv2.cvtColor((best[1] * 255).astype(np.uint8), cv2.COLOR_GRAY2BGR), 0.4, 0))
    return math.degrees(math.atan2(be, al))


def _identify(img, rgb, masks) -> dict:
    """候选掩码描边标号 → judge.identify → {名字: ((score, mask) 或 None, 姿态)}。模型没结果返回 {}。"""
    from . import judge
    cands = []
    for sc, m in sorted(masks, key=lambda x: -x[1].sum()):
        c = colours(rgb, m)
        vv, uu = np.nonzero(m)
        (_, (w, h), _) = cv2.minAreaRect(np.stack([uu, vv], 1).astype(np.float32))
        if min(w, h) < 0.2 * max(w, h) or c["pink"] > 0.4 or (c["green"] > 0.5 and c["cyan"] > 0.5) or c["dark"] > 0.5:
            continue                                    # 牙刷、杯子、夹爪不参加
        if any((m & k).sum() > 0.6 * min(m.sum(), k.sum()) for _, k in cands):
            continue
        cands.append((sc, m))
        if len(cands) == 8:
            break
    if not cands:
        return {}
    vis = img.copy()
    palette = [(0, 0, 255), (0, 160, 0), (255, 0, 255), (0, 140, 255), (255, 0, 0), (0, 200, 200), (128, 0, 128), (0, 80, 160)]
    for k, (_, m) in enumerate(cands):
        cnt, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vis, cnt, -1, palette[k], 2)
        vv, uu = np.nonzero(m)
        org = (int(uu.max()) + 6, int(vv.mean()))
        cv2.putText(vis, str(k), org, cv2.FONT_HERSHEY_SIMPLEX, 1.1, (255, 255, 255), 6)
        cv2.putText(vis, str(k), org, cv2.FONT_HERSHEY_SIMPLEX, 1.1, palette[k], 3)
    cv2.imwrite(str(OUT / "identify.jpg"), vis)
    r = judge.identify(cv2.imencode(".jpg", vis)[1].tobytes(), len(cands))
    if "error" in r:
        say("error", f"看图认物品没拿到结果（{r['error']}），用颜色规则", stage="inspect")
        return {}
    out = {}
    for name in ("toothpaste", "cleanser", "handwash"):
        k = r[name]["mark"]
        out[name] = (cands[k] if 0 <= k < len(cands) else None, r[name]["state"])
    out["_cap"] = r.get("cleanser_cap", "unsure")
    say("observe", "看图认物品：" + "，".join(f"{INFO[n]['zh']} = {r[n]['mark']} 号（{r[n]['state']}）" for n in out if n in INFO) + f"，洗面奶盖子朝画面 {out['_cap']}" + f"｜{r['secs']} s", stage="inspect")
    return out


def perception() -> str:
    from . import workflow
    return workflow.load()["settings"].get("perception", "wrist")


def look(identify: bool | None = None, arm=None, focus=None, reuse_s: float = 0.0) -> dict:
    """→ {物品: {pose: lying/standing, bottom, top（朝外端）, xy}} + 杯子位置。
    settings.perception = wrist（默认）：只用腕部相机扫一圈 + 位置记忆（belief.py），机械臂会动；scene：用第三视角（只作对照 / 调试）。"""
    if perception() == "wrist":
        from . import belief
        if arm is None:
            from .pipeline import ensure_arm
            arm = ensure_arm()
        return belief.look(arm, identify, focus=focus, reuse_s=reuse_s)
    if identify is None:
        from . import workflow
        identify = workflow.load()["settings"].get("identify", "colour") == "llm"
    calib = scene_cam.load()
    img = scene_image()
    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    mem = json.loads(MEMORY.read_text())["items"]
    cands = segment_remote(OUT / "_scene.jpg", prompts=sorted({p for ps in PROMPTS.values() for p in ps}), shape=img.shape[:2])
    masks = [(s, m) for lst in cands.values() for s, m in lst if 600 < m.sum() < 60000]
    cam_o = -cv2.Rodrigues(np.array(calib["rvec"]))[0].T @ np.array(calib["tvec"])
    out, vis = {"items": {}, "cups": {}}, img.copy()
    def size_ok(name, m) -> bool:
        """按实物尺寸把关：11-22 米色牙刷那一步夹起来的其实是掉在台面上的牙膏（颜色规则认错了），把绿杯带倒。"""
        vv, uu = np.nonzero(m)
        pts = scene_to_plane(calib, np.stack([uu, vv], 1)[:: max(1, len(uu) // 800)].astype(float), TABLE_Z + INFO[name]["t"] / 2)[:, :2]
        (_, (a, b), _) = cv2.minAreaRect(pts.astype(np.float32))
        L, W = max(a, b), min(a, b)
        if name.startswith("brush"):
            return 0.13 < L < 0.22 and W < 0.028
        if name == "toothpaste":
            return 0.14 < L < 0.24 and 0.028 < W < 0.07
        return 0.07 < L < 0.34 and 0.03 < W < 0.11          # 立着的斜着看会被拉长

    ident = _identify(img, rgb, masks) if identify else {}
    for name in ORDER:
        best = max(((s, m) for s, m in masks if _mine(name, rgb, m) and size_ok(name, m)), key=lambda x: x[1].sum() * x[0], default=None)
        state = None
        if name in ident:                               # 三件白色的：听模型的（颜色规则只在模型没结果时兜底）
            best, state = ident[name]
        if best is None:
            continue
        m = best[1]
        vv, uu = np.nonzero(m)
        pix = np.stack([uu, vv], 1)[:: max(1, len(uu) // 1500)].astype(float)
        half = INFO[name]["t"] / 2
        pts = scene_to_plane(calib, pix, TABLE_Z + half)[:, :2]
        c = pts.mean(0)
        w_, V = np.linalg.eigh(np.cov((pts - c).T))
        ax = V[:, 1]
        pr = (pts - c) @ ax
        length = float(np.percentile(pr, 99) - np.percentile(pr, 1))
        width = float(np.ptp(np.percentile((pts - c) @ V[:, 0], [5, 95])))
        e = {"score": round(float(best[0]), 2), "length": round(length, 3), "width": round(width, 3)}
        # 立着的东西从斜上方看，投到台面上也是长长一条（11-23 洗手液立住了却被判成躺着、又去抓了一次）。
        # 区分：立着的，掩码在画面里的主轴和「该处竖直方向在画面里的投影」一致，而且掩码底端就是它的落脚点。
        (pc, (pw, ph), _) = cv2.minAreaRect(np.stack([uu, vv], 1).astype(np.float32))
        pv = np.stack([uu, vv], 1).astype(float)
        pv -= pv.mean(0)
        pax = np.linalg.eigh(np.cov(pv.T))[1][:, 1]
        foot_px = np.array([uu[vv > np.percentile(vv, 97)].mean(), np.percentile(vv, 99)])
        foot = scene_to_plane(calib, foot_px[None], TABLE_Z)[0]
        v2 = scene_cam.project(calib, [[foot[0], foot[1], TABLE_Z], [foot[0], foot[1], TABLE_Z + 0.1]])
        vdir = (v2[1] - v2[0]) / np.linalg.norm(v2[1] - v2[0])
        img_len = float(np.ptp(pv @ pax))
        expect_standing = float(np.linalg.norm(scene_cam.project(calib, [[foot[0], foot[1], TABLE_Z + INFO[name]["h"]]])[0] - v2[0]))
        upright = abs(float(pax @ vdir)) > 0.94 and 0.6 < img_len / max(expect_standing, 1) < 1.35
        if state is not None:
            upright = state in ("standing", "in_cup")
            e["by"] = "llm"
        e["upright_test"] = [round(abs(float(pax @ vdir)), 2), round(img_len / max(expect_standing, 1), 2)]
        if not upright and length > 0.55 * INFO[name]["h"] and length > 1.6 * width:
            a, b = c + ax * np.percentile(pr, 1), c + ax * np.percentile(pr, 99)
            top, bottom = (a, b) if np.linalg.norm(a) > np.linalg.norm(b) else (b, a)       # 朝上端 = 离底座远的那端
            e.update({"pose": "lying", "top": top.round(4).tolist(), "bottom": bottom.round(4).tolist(), "xy": c.round(4).tolist()})
            # 有「必须朝上的头」的物品：看头是不是真在朝外那端。头在里端的话竖起来就是倒立的，不做（11-22 洗手液被倒着竖起来过）。
            px = rgb[m].astype(int)
            if name == "cleanser" and ident.get("_cap") in ("left", "right", "up", "down"):
                # 洗面奶「竖直」= 盖子朝下站着 → 躺着时盖子必须朝里（封口朝外）才能直接竖。盖子在哪头由模型看图说（画面方向）
                tb = scene_cam.project(calib, [[*top, TABLE_Z + half], [*bottom, TABLE_Z + half]])
                cap = {"left": (-1, 0), "right": (1, 0), "up": (0, -1), "down": (0, 1)}[ident["_cap"]]
                e["head_out"] = bool(np.dot(tb[1] - tb[0], cap) > 0)        # 盖子方向和「里端」方向一致
                e["cap"] = ident["_cap"]
            if name == "handwash":
                head_px = (px[:, 2] > px[:, 0] + 70) & (px[:, 2] > px[:, 1] + 35)            # 深蓝泵头
            elif name.startswith("brush"):
                head_px = None                           # 牙刷哪头朝上都放得进去；刷柄朝上更稳（操作者 11-22 定：夹尾部）
            else:
                head_px = None
            if head_px is not None and head_px.sum() > 30:
                hp = scene_to_plane(calib, np.stack([uu, vv], 1)[head_px].astype(float), TABLE_Z + half)[:, :2].mean(0)
                e["head_out"] = bool(np.linalg.norm(hp - top) < np.linalg.norm(hp - bottom))
                # 掩码常被夹爪挡掉一截：朝上端直接取泵头最外面的点
                if e["head_out"]:
                    hpts = scene_to_plane(calib, np.stack([uu, vv], 1)[head_px].astype(float), TABLE_Z + half)[:, :2]
                    e["top"] = hpts[np.argmax(np.linalg.norm(hpts, axis=1))].round(4).tolist()
        else:                                           # 立着：落脚点再往远离相机的方向退半个宽度
            foot = foot[:2]
            away = foot - cam_o[:2]
            away /= np.linalg.norm(away)
            xy = foot + away * (HANDLING[name].get("move", {}).get("width", 0.03) / 2)
            e.update({"pose": "standing", "xy": xy.round(4).tolist()})
        e["dist_to_home"] = round(float(np.linalg.norm(np.array(e["xy"]) - (mem[name].get("base_xy") or mem[name]["xyz"][:2]))), 3)
        out["items"][name] = e
        col = tuple(int(INFO[name]["color"][i:i + 2], 16) for i in (5, 3, 1))
        cnt, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(vis, cnt, -1, col, 2)
        if e["pose"] == "lying":
            for p, r in ((e["top"], 9), (e["bottom"], 4)):
                u = scene_cam.project(calib, [[*p, TABLE_Z + half]])[0]
                cv2.circle(vis, (int(u[0]), int(u[1])), r, (0, 0, 255), 2)
        u = scene_cam.project(calib, [[*e["xy"], TABLE_Z]])[0]
        cv2.putText(vis, f"{name} {e['pose']}", (int(u[0]) - 40, int(u[1]) + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
    sf = _cups(rgb, calib, cam_o)
    for cup in ("cup_green", "cup_pink"):
        home = np.array(mem[cup]["base_xy"])
        seen = sf.get(cup, {}).get("xy")
        moved = seen is None or np.linalg.norm(seen - home) > 0.025
        out["cups"][cup] = {"xy": (seen if (moved and seen is not None) else home).round(4).tolist(), "moved": bool(moved),
                            "standing": seen is not None, "rim_z": mem[cup].get("z_top") or 0.096}
        u = scene_cam.project(calib, [[*out["cups"][cup]["xy"], TABLE_Z]])[0]
        cv2.circle(vis, (int(u[0]), int(u[1])), 6, (0, 200, 0), -1)
    cv2.putText(vis, "big red ring = end that goes up", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2)
    cv2.imwrite(str(OUT / "look.jpg"), vis)
    out["home"] = {n: (mem[n].get("base_xy") or mem[n]["xyz"][:2]) for n in mem}
    out["inside"] = {n: mem[n].get("inside") for n in mem}
    (OUT / "look.json").write_text(json.dumps(out, indent=1, ensure_ascii=False))
    publish_seen(out)
    return out


def publish_seen(seen: dict) -> None:
    """看到的结果实时写进世界模型（state/world.json）：看板的记忆地图每看一眼就跟着变。
    进了杯子的不画成躺着的条；没看到的保留上一次的位置但标成「没看到」。"""
    w = World.load()
    if not w.memory:
        return
    now = {}
    for n, e in seen["items"].items():
        o = {"zh": INFO[n]["zh"], "color": INFO[n]["color"], "h": INFO[n]["h"], "w": INFO[n]["w"], "t": INFO[n]["t"],
             "pose": e["pose"], "xy": e["xy"], "source": "第三视角" + ("（模型认）" if e.get("by") == "llm" else ""), "conf": 0.8}
        if e["pose"] == "lying":
            d = np.array(e["top"]) - np.array(e["bottom"])
            o["yaw"] = float(math.atan2(d[1], d[0]))
            o["head_dir"] = (d / (np.linalg.norm(d) + 1e-9)).round(3).tolist() if e.get("head_out") is not False else None
            o["h"] = max(0.06, min(e.get("length", INFO[n]["h"]), INFO[n]["h"] * 1.1))
        cup = seen.get("inside", {}).get(n)
        if e["pose"] == "standing" and cup and cup in seen.get("cups", {}):
            o.update(inside=cup, xy=seen["cups"][cup]["xy"])
        now[n] = o
    for c, e in seen.get("cups", {}).items():
        if e.get("standing"):
            now[c] = {"zh": INFO[c]["zh"], "color": INFO[c]["color"], "h": INFO[c]["h"], "w": INFO[c]["w"], "t": INFO[c]["t"],
                      "pose": "standing", "xy": e["xy"], "source": "第三视角", "conf": 0.8}
    for n, o in w.observed.items():
        if n not in now and o.get("xy"):
            now[n] = {**o, "pose": "unknown", "source": "没看到（上一次的位置）", "conf": 0.2}
    w.observed = now
    w.publish()


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "look"
    if cmd == "look":
        o = look()
        for n, e in o["items"].items():
            print(f"{INFO[n]['zh']:5s} {e['pose']:8s} 长 {e['length']} 宽 {e['width']} 离原位 {e['dist_to_home'] * 100:.0f} cm "
                  + (f"朝上端 {e['top']} 另一端 {e['bottom']}" if e["pose"] == "lying" else f"xy {e['xy']}"))
        print("没看到:", [INFO[n]["zh"] for n in ORDER if n not in o["items"]], "杯子:", o["cups"])
    elif cmd == "run":
        from .tidy_run import run
        run(sys.argv[2:] or None)
