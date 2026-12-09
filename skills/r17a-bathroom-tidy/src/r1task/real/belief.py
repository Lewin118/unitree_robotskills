"""只靠腕部相机的感知 + 位置记忆单元。第三视角相机不参与（它只用来录视频）。

单臂 + 腕部相机一眼只能看到台面的一部分，手里夹着东西或贴近台面时什么都看不到，所以必须有「位置记忆」：
  · 扫一圈（SWEEP：抬高、张开夹爪、左中右三个俯视位，覆盖工作区约 88%）→ 每件东西的位置 / 姿态；
  · 记忆（state/memory/belief.json）：每件一条 {xy, pose, conf, t, source}。
      看到了            → 用新的，conf 0.9
      该看到却没看到     → 它不在原处了，conf 降到 0.1（不再拿这条记忆去规划）
      这次没扫到那一片   → 沿用记忆，conf × 0.8
      机械臂刚把它放到某处 → placed()：按放的位置记，conf 0.8（复看判成了才调），下次扫到再校正
  · look() 返回和 tidy.look() 一样的结构，上层（do_item / 子任务检查 / 连锁检查）不用改。

    python -m r1task.real.belief            # 扫一圈，打印看到的和记忆
"""
from __future__ import annotations

import json
import math
import time
from pathlib import Path

import cv2
import numpy as np

from .camera import Camera
from .items import BASE_R, INFO
from .look import colours
from .memory_map import classify_white
from .scene import SCENE
from .seg_server import segment_remote
from .views import TABLE_Z
from .world import ROOT, read_memory, say

OUT = ROOT / "state" / "tidy"
BELIEF = ROOT / "state" / "memory" / "belief.json"
TRACK = ROOT / "state" / "memory" / "cup_track.json"
FINGERS = ROOT / "config" / "wrist_fingers_open.png"         # 张开的夹爪在腕部画面里占的固定区域

#: 扫描位：TCP 高 25 cm（比立着的洗手液高 5 cm 以上），底座左右各转 0.5 rad。11-24 搜出来的三个位，覆盖工作区 88%（底座跟前 14 cm 内看不到）
SWEEP = [list(q) for q in SCENE["scan"]["sweep"]]         # config/scene.json
#: 低头看底座跟前（左前 / 右前）：相机离台面 23 cm、指尖离台面 17 cm，手不会伸出离底座 22 cm 以外（够不着杯子）
NEAR = [list(q) for q in SCENE["scan"]["near"]]
PROMPTS = ["toothpaste tube", "white tube", "facial cleanser tube", "white and blue tube", "hand soap pump bottle", "white soap bottle",
           "black toothbrush", "beige toothbrush", "toothbrush", "black handle", "black pen", "green cup", "pink cup", "cup", "cardboard box"]      # 只露出刷柄时「toothbrush」认不出，要「black handle / pen」
WHITE = ("toothpaste", "cleanser", "handwash")


def _js(o):
    """numpy 的标量 / 数组 → 普通 JSON 值（np.bool_ 会让 json.dumps 直接抛错，11-24 一次练习因此没记上成绩）。"""
    return o.item() if isinstance(o, np.generic) else o.tolist() if isinstance(o, np.ndarray) else str(o)


def _fingers() -> np.ndarray:
    m = cv2.imread(str(FINGERS), 0)
    return (m > 0) if m is not None else np.zeros((480, 640), bool)


def _visible(cam: Camera, p, R, xy, fing) -> bool:
    """台面上的点 xy 在这个视角里看不看得到（在画面内、没被手指挡）。"""
    uv = cam.project(p, R, np.array([[xy[0], xy[1], TABLE_Z + 0.01]]))[0]
    if not np.isfinite(uv).all() or not (12 < uv[0] < 628 and 12 < uv[1] < 468):
        return False
    return not fing[int(uv[1]), int(uv[0])]


def _cup_base_px(mask) -> np.ndarray:
    from .tidy import _cup_base_px as f
    return f(mask)


BOX_PTS: list = []                    # 这一轮扫描里各视角看到的纸盒贴台边界点
CUP_VIEWS: dict[str, list] = {}       # 这一轮扫描里每只杯子在各视角的拟合结果（look() 开头清空，结尾融合）


def _shoot(arm, k: int, q) -> dict:
    arm.move(np.array(q, float), tol=0.08, settle_s=0.15)
    time.sleep(0.2)
    return arm.shot(OUT / f"wl_{k}")


def _view(arm, k: int, q, cam: Camera, fing, identify: bool) -> tuple[dict, dict]:
    """一个视角：拍 → 分割 → 认 → 投到台面。返回 ({名字: 检测}, 视角信息)。"""
    return _process(arm, k, _shoot(arm, k, q), cam, fing, identify)


def _process(arm, k: int, s: dict, cam: Camera, fing, identify: bool) -> tuple[dict, dict]:
    rgb = s["img"]
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    p, R = arm.camera(np.array(s["q"]))
    vres = None
    if seg_backend() == "vlm":
        # 大模型直接指（不经过分割模型）：每件东西两头的像素 → 一块长方形掩码，后面和分割掩码走同一套几何；杯子用颜色特征找
        from . import vlm
        vres = vlm.point_items(bgr)
        VLM_RAW[k] = vres
        if "error" in vres:
            say("error", f"大模型看图没拿到结果（{vres['error']}），这一眼退回分割流程", stage="inspect")
            vres = None
    if vres is not None:
        cands = {}
        for name, o in vres.items():
            if name not in vlm.ITEMS or not o.get("visible") or len(o.get("a", [])) != 2 or len(o.get("b", [])) != 2:
                continue
            a_, b_ = np.array(o["a"], float), np.array(o["b"], float)
            if np.linalg.norm(a_ - b_) < 8:
                continue
            ref = (a_ + b_) / 2 if o["pose"] == "lying" else (a_ if a_[1] > b_[1] else b_)       # 立着的按贴台面那头估尺度
            n_ = np.array([-(b_ - a_)[1], (b_ - a_)[0]]) / np.linalg.norm(b_ - a_)
            two = cam.to_plane(p, R, np.array([ref - 5 * n_, ref + 5 * n_]), TABLE_Z + INFO[name]["t"] / 2)[:, :2]
            px_per_m = 10.0 / max(float(np.linalg.norm(two[0] - two[1])), 1e-4)
            wpx = float(np.clip(INFO[name]["w"] * px_per_m * (1.0 if name.startswith("brush") else 0.8), 5, 110))
            cands[name] = [(0.85, vlm.stick_mask(rgb.shape, a_, b_, wpx))]
    else:
        cands = segment_remote(OUT / f"wl_{k}.jpg", prompts=PROMPTS, shape=rgb.shape[:2])
    # 纸盒：它贴着台面的那条边（掩码每一列最靠下的像素）投到台面 → 一串边界点，放东西时不能越过去
    box_pts = np.zeros((0, 2))
    bm = max((m for sc, m in cands.pop("cardboard box", []) if m.sum() > 15000), key=lambda m: m.sum(), default=None)
    if bm is not None:
        near_f = cv2.dilate(fing.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
        cols = np.nonzero(bm.any(0))[0][::6]
        px = []
        for u_ in cols:
            v_ = int(np.nonzero(bm[:, u_])[0].max())
            if 6 < u_ < 634 and v_ < 470 and not near_f[min(v_ + 4, 479), u_]:
                px.append([u_, v_])
        if len(px) >= 5:
            box_pts = cam.to_plane(p, R, np.array(px, float), TABLE_Z)[:, :2]
            box_pts = box_pts[(np.linalg.norm(box_pts, axis=1) > 0.22) & (np.linalg.norm(box_pts, axis=1) < 0.7)]
    BOX_PTS.append(box_pts)
    masks, owner = [], {}                               # owner：大模型后端下，这块掩码是谁的（物品名 / 杯子名）
    for key, lst in cands.items():
        for sc, m in lst:
            cut = float((m & fing).sum()) / max(m.sum(), 1)
            m = m & ~fing
            if (150 if vres is not None else 350) < m.sum() < 70000:
                masks.append((sc, m, cut))
                owner[id(m)] = key
    det: dict[str, dict] = {}
    cup_all = CUP_VIEWS
    FING_NEAR = cv2.dilate(fing.astype(np.uint8), np.ones((13, 13), np.uint8)).astype(bool)

    def offer(name: str, d: dict) -> None:
        d["rank"] = d["score"] * d["area"] * (0.3 if d.get("cut") else 1.0)
        d["view"] = k
        if name not in det or d["rank"] > det[name]["rank"]:
            det[name] = d

    def border(m) -> float:
        vv, uu = np.nonzero(m)
        return float(np.mean((uu < 4) | (uu > m.shape[1] - 5) | (vv < 4) | (vv > m.shape[0] - 5)))

    def plane(m, z):
        vv, uu = np.nonzero(m)
        pix = np.stack([uu, vv], 1)[:: max(1, len(uu) // 1200)].astype(float)
        return cam.to_plane(p, R, pix, z)[:, :2]

    def lying(name: str, sc, m, cut) -> dict | None:
        vv, uu = np.nonzero(m)
        pix = np.stack([uu, vv], 1)[:: max(1, len(uu) // 1200)]
        pts = cam.to_plane(p, R, pix.astype(float), TABLE_Z + INFO[name]["t"] / 2)[:, :2]
        c = pts.mean(0)
        w, V = np.linalg.eigh(np.cov((pts - c).T))
        ax = V[:, 1]
        pr = (pts - c) @ ax
        L = float(np.percentile(pr, 99) - np.percentile(pr, 1))
        W = float(np.ptp(np.percentile((pts - c) @ V[:, 0], [5, 95])))
        a, b = c + ax * np.percentile(pr, 1), c + ax * np.percentile(pr, 99)
        top, bottom = (a, b) if np.linalg.norm(a) > np.linalg.norm(b) else (b, a)        # 朝上端 = 离底座远的那端

        def end_clean(end) -> bool:
            """这一头是不是拍全了：它那一截的像素既不贴画面边、也不挨着手指。多视角比对时只用拍全的那头。"""
            e = pix[np.linalg.norm(pts - end, axis=1) < max(0.02, 0.15 * L)]
            if len(e) == 0:
                return False
            edge = (e[:, 0] < 8) | (e[:, 0] > m.shape[1] - 9) | (e[:, 1] < 8) | (e[:, 1] > m.shape[0] - 9)
            return bool(edge.mean() < 0.03 and FING_NEAR[e[:, 1], e[:, 0]].mean() < 0.05)
        return {"pose": "lying", "xy": c, "top": top, "bottom": bottom, "length": L, "width": W, "score": float(sc), "area": int(m.sum()),
                "top_clean": end_clean(top),
                "cut": cut > 0.03 or border(m) > 0.02 or L < 0.8 * INFO[name]["h"], "mask": m}      # 比实物短两成以上 = 有一头没拍到

    def standing(name: str, sc, m, cut) -> dict:
        vv, uu = np.nonzero(m)
        low = vv >= np.percentile(vv, 96)
        foot = cam.to_plane(p, R, np.array([[np.median(uu[low]), np.percentile(vv, 98.5)]]), TABLE_Z)[0][:2]
        away = foot - p[:2]
        away /= np.linalg.norm(away) + 1e-9
        return {"pose": "standing", "xy": foot + away * INFO[name]["t"] / 2, "score": float(sc), "area": int(m.sum()),
                "cut": cut > 0.03 or border(m) > 0.02, "mask": m}

    # 杯子、牙刷：颜色 / 形状规则就够
    for sc, m, cut in masks:
        if vres is not None and owner[id(m)] in WHITE:
            continue                                        # 三件白色的在下面按名字处理
        c = colours(rgb, m)
        vv, uu = np.nonzero(m)
        (_, (bw, bh), _) = cv2.minAreaRect(np.stack([uu, vv], 1).astype(np.float32))
        slim = min(bw, bh) < 0.25 * max(bw, bh)
        cup = "cup_green" if (c["green"] > 0.5 and c["cyan"] > 0.3) else "cup_pink" if c["pink"] > 0.5 else None
        if vres is not None:
            cup = owner[id(m)] if owner[id(m)].startswith("cup") else None
            slim = owner[id(m)].startswith("brush")
        if cup and m.sum() > 1500 and not slim:
            near = cam.to_plane(p, R, _cup_base_px(m)[None], TABLE_Z)[0][:2]
            away = near - p[:2]
            away /= np.linalg.norm(away) + 1e-9
            occl = fing.copy()                              # 挡在它前面的：手指 + 所有不是这只杯子颜色的掩码（纸盒除外，它在后面）
            for _, m2, _ in masks:
                c2 = colours(rgb, m2)
                same = (c2["green"] > 0.5 and c2["cyan"] > 0.3) if cup == "cup_green" else c2["pink"] > 0.5
                if not same and m2.sum() < 40000:
                    occl |= m2
            xy, iou = fit_cup(m, cam, p, R, cup, near + away * BASE_R[cup], occl=occl)      # 整圈轮廓拟合；底边法只当初值
            touch = cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)
            cut_c = border(m) > 0.01 or vv.max() > 472 or int(touch[fing].sum()) > 60
            if iou < 0.45:
                continue                                    # 轮廓对不上立着的杯子：倒了 / 认错了
            _learn_cup(cup, rgb, m, iou)
            d = {"pose": "standing", "xy": xy, "score": float(sc), "area": int(m.sum()), "iou": round(iou, 2), "cut": cut_c, "mask": m}
            prev = [v for v in cup_all.setdefault(cup, []) if v["k"] == k]
            if not prev or iou > prev[0]["iou"]:            # 同一视角几个提示词会给出同一只杯子：只留最好的
                cup_all[cup] = [v for v in cup_all[cup] if v["k"] != k] + [{"k": k, "xy": xy, "iou": iou, "cut": cut_c}]
            offer(cup, d)
        elif slim and not cup:
            name = "brush_black" if c["dark"] > 0.4 else "brush_cream" if (c["dark"] < 0.2 and c["pink"] < 0.5 and c["green"] < 0.3) else None
            if vres is not None:                            # 大模型说是哪支就是哪支；已经插在杯里 / 立着的不当成躺着的报出去
                name = owner[id(m)] if vres[owner[id(m)]]["pose"] in ("lying", "unknown") else None
            if name:
                d = lying(name, sc, m, cut)
                r_c = float(np.linalg.norm(d["xy"]))
                if d["width"] < 0.03 and r_c < 0.45 and abs(d["xy"][1]) < 0.36 and (       # 工作区以外的不是我们的东西（台面远处还有别的牙刷）
                        0.11 < d["length"] < 0.23 or (d["cut"] and 0.06 < d["length"] <= 0.11)):   # 只拍到一截的也先收着（标 cut）
                    offer(name, d)

    if vres is not None:
        # 杯子：大模型指出杯口那一圈的中心 → 投到杯口高度的平面上，就是杯心。颜色轮廓拟合（更细）只在和它对得上时才用：
        # 11-26 早上太阳直射，绿杯沿被照得发白、颜色只认出半只，还把牙膏的绿花纹和台面上的绿色反光当成了杯子，位置偏了 2 cm 多
        item_occl = fing.copy()
        for _, m2, _ in masks:
            item_occl |= m2
        for cup in ("cup_green", "cup_pink"):
            o = vres.get(cup) or {}
            if not o.get("visible") or not o.get("upright", True) or len(o.get("rim_c", [])) != 2:
                continue
            c_px = vlm.rim_centre(o)
            xy, iou = cam.to_plane(p, R, c_px[None], CUP_GEOM[cup]["rim_z"])[0][:2], 0.62
            m = cup_blob(cup, bgr)
            if m is not None:
                xy_f, iou_f = fit_cup(m & ~fing, cam, p, R, cup, xy, occl=item_occl)
                if iou_f >= 0.6 and np.linalg.norm(xy_f - xy) < 0.02:
                    # 两种办法对得上：取中间。各有各的偏法 —— 太阳底下颜色轮廓缺一块会偏，杯里插着东西时模型指的杯口中心会偏
                    xy, iou = (xy + xy_f) / 2, iou_f
                elif iou_f >= 0.85:
                    xy, iou = xy_f, iou_f                # 对不上、但轮廓贴合得很好：信轮廓
            pts = np.array([o["rim_c"], o["rim_l"], o["rim_r"]])
            cut_c = bool((pts[:, 0] < 8).any() or (pts[:, 0] > 631).any() or (pts[:, 1] > 470).any()
                         or FING_NEAR[np.clip(pts[:, 1], 0, 479), np.clip(pts[:, 0], 0, 639)].any())
            d = {"pose": "standing", "xy": xy, "score": 0.9, "area": 6000, "iou": round(float(iou), 2), "cut": cut_c, "mask": m}
            cup_all[cup] = [v for v in cup_all.setdefault(cup, []) if v["k"] != k] + [{"k": k, "xy": xy, "iou": float(iou), "cut": cut_c}]
            offer(cup, d)

    # 三件白色的：先让模型在标了号的图上认（名字 + 立 / 躺 / 在杯里 + 洗面奶盖子朝向），没结果再用颜色规则
    ident = {}
    if vres is not None:
        for name in WHITE:
            mine = [(sc, m) for sc, m, _ in masks if owner[id(m)] == name]
            pose = vres[name]["pose"] if vres[name].get("visible") else "not_visible"
            ident[name] = (mine[0] if mine else None, None if pose == "unknown" else pose)
        say("observe", f"大模型看图（视角 {k + 1}，{vres['secs']} s）：" + "，".join(
            f"{INFO[n]['zh']} {dict(lying='躺', standing='立', in_cup='在杯里', unknown='？')[o['pose']]}" for n, o in vres.items()
            if n in vlm.ITEMS and o.get("visible")) or "这一眼没看到要整理的东西", stage="inspect")
    elif identify:
        from .tidy import _identify
        ident = _identify(bgr, rgb, [(sc, m) for sc, m, _ in masks])
    cut_of = {id(m): cut for _, m, cut in masks}
    for name in WHITE:
        best, state = None, None
        if name in ident:
            best, state = ident[name]
            if best is None:
                continue
        else:
            ok = [(sc, m) for sc, m, _ in masks if classify_white(rgb, m) == name]
            best = max(ok, key=lambda x: x[0] * x[1].sum(), default=None)
            if best is None:
                continue
        sc, m = best
        cut = cut_of.get(id(m), 0.0)
        d = lying(name, sc, m, cut)
        is_lying = (state == "lying") if state else (0.6 * INFO[name]["h"] < d["length"] < 1.3 * INFO[name]["h"] and d["length"] > 1.6 * d["width"])
        if vres is not None and is_lying and d["length"] > 1.2 * INFO[name]["h"]:
            # 按贴着台面投出来比实物还长两成：它不是躺在台面上，是竖着的（插在杯里斜靠着的牙膏从上面看就是这样）
            is_lying, state = False, "in_cup" if name == "toothpaste" else "standing"
        if True:                                        # 朝向（哪头该朝上）不管这一眼判成立还是躺都先算好：多视角改判成「躺」时要用
            # 该朝上的那头在不在朝外端
            if name == "handwash":
                vv, uu = np.nonzero(m)
                px = rgb[vv, uu].astype(int)
                head = (px[:, 2] > px[:, 0] + 70) & (px[:, 2] > px[:, 1] + 35)                 # 深蓝泵头
                if head.sum() > 25:
                    hp = cam.to_plane(p, R, np.stack([uu, vv], 1)[head].astype(float), TABLE_Z + INFO[name]["t"] / 2)[:, :2]
                    d["head_out"] = bool(np.linalg.norm(hp.mean(0) - d["top"]) < np.linalg.norm(hp.mean(0) - d["bottom"]))
                    if d["head_out"]:
                        # 朝上端按「瓶颈」定，不按泵头最外面的点：出液嘴朝外时最外点会多出 2~3 cm，夹点就落到泵头上，一提就滑掉（11-25）。
                        # 瓶颈 = 蓝色（泵头 + 旋盖）最靠瓶身的那一端；夹点要在它外侧 1 cm 的旋盖上 ⇒ top = 瓶颈 + 5.5 cm（配 from_top 4.5）
                        ax_ = (d["top"] - d["bottom"]) / (np.linalg.norm(d["top"] - d["bottom"]) + 1e-9)
                        sproj = (hp - d["bottom"]) @ ax_
                        neck = d["bottom"] + ax_ * float(np.percentile(sproj, 4))
                        d["neck"] = neck
                        d["top"] = neck + ax_ * 0.055
            if name == "cleanser":
                # 封尾那头有深蓝色的 NIVEA 圆标：它靠哪头，哪头就是该朝上的封尾（只靠腕部图就能定，不用等模型说盖子在哪；
                # 盖子那头贴着底座被画面切掉时也管用）。背面朝上没有圆标时才用下面模型的回答。
                vv, uu = np.nonzero(m)
                px = rgb[vv, uu].astype(int)
                logo = (px[:, 2] > px[:, 0] + 80) & (px[:, 2] > px[:, 1] + 60)       # 藏青（圆标）；管身上的水滴图案是天蓝，绿色分量高，不会进来
                if logo.sum() > 25:
                    # 只取最大的一块深蓝（圆标）；管身中段还有深蓝的字，全部取平均会被字拉到中间（11-25 判反过一次）。
                    # 只拍到半截时「看到的里端」不是真的里端：按实物长度从朝外端推出两头再比
                    lm = np.zeros(m.shape, np.uint8)
                    lm[vv[logo], uu[logo]] = 1
                    k_, lab_, st_, cen_ = cv2.connectedComponentsWithStats(cv2.morphologyEx(lm, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)))
                    if k_ > 1:
                        i_ = 1 + int(st_[1:, cv2.CC_STAT_AREA].argmax())
                        lp = cam.to_plane(p, R, cen_[i_][None], TABLE_Z + INFO[name]["t"] / 2)[0][:2]
                        ax_ = (d["top"] - d["bottom"]) / (np.linalg.norm(d["top"] - d["bottom"]) + 1e-9)
                        s_out = float((d["top"] - lp) @ ax_)            # 圆标离朝外端多远
                        s_in = float((lp - d["bottom"]) @ ax_)          # 离看到的里端多远
                        if d["cut"] and border(m) > 0.005:              # 里端出画了：只看离朝外端近不近（圆标中心离封尾约 3 cm）
                            d["head_out"] = bool(s_out < 0.055)
                        else:
                            d["head_out"] = bool(s_out < s_in)
                        d["head_by"] = "logo"
                        d["logo_cm"] = [round(s_out * 100, 1), round(s_in * 100, 1)]
            if name == "cleanser" and "head_out" not in d and ident.get("_cap") in ("left", "right", "up", "down"):
                z = TABLE_Z + INFO[name]["t"] / 2
                tb = cam.project(p, R, np.array([[*d["top"], z], [*d["bottom"], z]]))[:, :2]
                cap = {"left": (-1, 0), "right": (1, 0), "up": (0, -1), "down": (0, 1)}[ident["_cap"]]
                d["head_out"] = bool(np.dot(tb[1] - tb[0], cap) > 0)        # 盖子朝里 = 封口朝外 = 可以直接竖
        if vres is not None and name in ("handwash", "cleanser"):
            # 哪头该朝上（洗面奶 = 封尾，洗手液 = 泵头）：大模型直接说了 a 那头是什么，比按颜色找圆标 / 泵头稳（只拍到半截时颜色规则常错）
            o = vres[name]
            up_is_a = {"tail": True, "pump": True, "cap": False, "bottom": False}.get(o["a_is"])
            if up_is_a is not None:
                z = TABLE_Z + INFO[name]["t"] / 2
                up_xy = cam.to_plane(p, R, np.array([o["a"] if up_is_a else o["b"]], float), z)[0][:2]
                d["head_out"] = bool(np.linalg.norm(up_xy - d["top"]) < np.linalg.norm(up_xy - d["bottom"]))
                d["head_by"] = "vlm"
        if name in ("handwash", "cleanser"):
            # 立 / 躺 单看一眼常常判错（11-25 一轮里洗手液、洗面奶各白抓一次）：两种解释都留着，look() 里用多个视角对一下再定
            d["clip"] = bool(cut > 0.03 or border(m) > 0.02)
            alt = standing(name, sc, m, cut)
            alt["in_cup"] = False
            if is_lying:
                d["alt"] = alt
            else:
                alt["in_cup"] = state == "in_cup"
                alt["alt"] = d
                d = alt
        elif not is_lying:
            d = standing(name, sc, m, cut)
            d["in_cup"] = state == "in_cup"
        if vres is not None and name == "toothpaste" and d["pose"] != "lying":
            # 竖着的牙膏只可能在杯子里：位置按最近的那只杯子记（它自己的投影是歪的，会在杯子旁边凭空多出一个「立着的东西」挡路）
            homes = _cup_homes()
            cnear = min(homes, key=lambda c_: np.linalg.norm(np.asarray(homes[c_]) - d["xy"]), default=None)
            if cnear is not None and np.linalg.norm(np.asarray(homes[cnear]) - d["xy"]) < 0.12:
                d["xy"], d["in_cup"] = np.asarray(homes[cnear], float), True
        d["by"] = "llm" if name in ident else "colour"
        offer(name, d)
    return det, {"k": k, "p": p, "R": R, "file": str(OUT / f"wl_{k}.jpg")}


def cache_set(name: str, entry: dict | None) -> None:
    """改最近一次扫描结果里的一条（机械臂刚动过它）：entry=None 表示「不知道它现在在哪」，下次用到会重新扫。"""
    if LAST["out"] is None:
        return
    if entry is None:
        LAST["out"]["items"].pop(name, None)
    else:
        LAST["out"]["items"][name] = entry
    LAST["t"] = time.time()


def entry(name: str, d: dict, home_xy) -> dict:
    """一条检测 → 能存进位置记忆 / JSON 的样子（和 look() 里每件东西的格式一样）。"""
    e = {k_: (np.round(v_, 4).tolist() if isinstance(v_, np.ndarray) else v_) for k_, v_ in d.items() if k_ not in ("mask", "rank", "area", "alt")}
    e["dist_to_home"] = round(float(np.linalg.norm(np.array(e["xy"]) - home_xy)), 3)
    for f in ("length", "width", "score"):
        if f in e:
            e[f] = round(e[f], 3)
    return e


def look_at(arm, xy, identify: bool = False, span=None) -> tuple[dict, str | None]:
    """只看一眼：对着台面上 xy 这一点拍一张并处理（做完一步之后复看用，不扫整圈）。返回 ({名字: 检测}, 图片路径)。
    span = (a, b)：要把台面上 a、b 两点都拍进去（一件躺着的东西的两头）。"""
    cam, fing = Camera.load(), _fingers()
    xy = np.asarray(xy, float)
    u = xy / (np.linalg.norm(xy) + 1e-9)
    q = None if span is None else _aim(cam, fing, np.asarray(span[0], float), np.asarray(span[1], float))
    if q is None:
        q = _aim(cam, fing, xy - u * 0.05, xy + u * 0.03)
    if q is None:                                        # （11-25：这里写成了 `数组 or …`，一执行就抛错 —— 整轮每件做完都崩在这一行）
        q = _aim(cam, fing, xy - u * 0.02, xy + u * 0.02)
    if q is None:
        q = SWEEP[0] if abs(xy[1]) < 0.08 else SWEEP[2 if xy[1] > 0 else 1]
    arm.payload_kg = 0
    arm.grip(0.078)
    det, v = _view(arm, 8, q, cam, fing, identify)
    return det, v["file"]


def track_recent(name: str, max_age_s: float = 900):
    """这只杯子最近一次近看融合出来的位置（max_age_s 内），没有返回 None。"""
    try:
        # 只认这一轮（这个进程）里近看的：上一轮的近看在道具复位之后就不作数了（11-25 17:34 沿用了 12 分钟前的位置，牙膏放偏 2.2 cm）
        tr = [t for t in json.loads(TRACK.read_text()).get(name, []) if t["t"] > max(T0, time.time() - max_age_s)]
    except (OSError, json.JSONDecodeError):
        return None
    return None if not tr else np.mean([t["xy"] for t in tr[-3:]], 0).round(4).tolist()


def track_first(name: str):
    """这只杯子这一轮里第一次近看的位置（那时杯子还是空的，轮廓最完整）；这一轮还没近看过返回 None。
    杯里插了东西以后再近看会飘 ±0.7 cm（11-26 粉杯：空杯两轮都是 x = -0.298，插了牙膏后 -0.304 / -0.290）。"""
    try:
        tr = [t for t in json.loads(TRACK.read_text()).get(name, []) if t["t"] > T0]
    except (OSError, json.JSONDecodeError):
        return None
    return tr[0]["xy"] if tr else None


def stand_check(arm, name: str) -> dict:
    """放完一件立着的东西之后，它到底立没立住：换两个位置各看一眼，用视差定（不靠「看起来像立着还是躺着」）。
    把它在两个视角里的轮廓都按「贴着台面」投到台面上：真躺着 → 两个视角投出来的远端对得上（实测 < 1 cm）；
    立着 → 上半截悬在空中，投影顺着各自相机的视线甩出去，远端差好几厘米（实测 6~10 cm），而贴台面的近端对得上。
    11-26：立着的洗面奶从上往下拍，大模型 4 次里 4 次都说它「躺着」，单看一眼的几何检测跟着报「没立住」，白白重试。
    返回 {"pose": "standing" / "lying" / None（两个视角凑不齐，定不了）, "disc": 远端差, "xy": 落脚点, "files": 两张图, "det": 这两眼看到的}。"""
    from concurrent.futures import ThreadPoolExecutor
    cam, fing = Camera.load(), _fingers()
    arm.payload_kg = 0
    arm.grip(0.078)
    shots = [(60 + i, _shoot(arm, 60 + i, q)) for i, q in enumerate((SWEEP[1], SWEEP[0]))]
    with ThreadPoolExecutor(max_workers=2) as ex:
        done = list(ex.map(lambda ks: _process(arm, ks[0], ks[1], cam, fing, True), shots))
    out = {"pose": None, "disc": None, "xy": None, "files": [v["file"] for _, v in done], "det": {}}
    for det, _ in done:
        for n_, d in det.items():
            if n_ not in out["det"] or d["rank"] > out["det"][n_]["rank"]:
                out["det"][n_] = d
    obs = [det[name] for det, _ in done if name in det]
    flat = [f for f in ((d if d["pose"] == "lying" else d.get("alt")) for d in obs) if f is not None and f.get("top_clean")]
    if len(flat) >= 2:
        a_, b_ = flat[0], flat[1]
        disc = float(np.linalg.norm(a_["top"] - b_["top"]))
        out["disc"] = round(disc, 3)
        out["pose"] = "lying" if disc < 0.025 else "standing" if disc > 0.045 else None
        if out["pose"] == "standing":
            out["xy"] = ((a_["bottom"] + b_["bottom"]) / 2).round(4).tolist()      # 贴台面的那头，两眼取平均
    return out


def box_limit(box, xy) -> float | None:
    """沿「底座 → xy」这个方向，纸盒的贴台边离底座多远（那个方向 ±0.15 rad 内边界点半径的第 5 百分位）。那边没有纸盒返回 None。"""
    if box is None or len(box) < 5:
        return None
    b = np.asarray(box, float)
    da = np.abs((np.arctan2(b[:, 1], b[:, 0]) - math.atan2(xy[1], xy[0]) + math.pi) % (2 * math.pi) - math.pi)
    sel = b[da < 0.15]
    return float(np.percentile(np.linalg.norm(sel, axis=1), 5)) if len(sel) >= 3 else None


def keep_off_box(box, xy, radius: float, margin: float = 0.025):
    """目标点离纸盒不够远就往远离纸盒的方向挪，直到物品外沿离纸盒边 ≥ margin。按平面距离算（最近的 3% 边界点，抗噪声）。
    返回 (新目标, 挪了多少米, 原来外沿离纸盒边多少米)。"""
    xy = np.asarray(xy, float)
    if box is None or len(box) < 5:
        return xy, 0.0, None
    b = np.asarray(box, float)
    d = np.linalg.norm(b - xy, axis=1)
    near = b[d <= np.percentile(d, 3) + 1e-9]
    gap = float(np.percentile(d, 3)) - radius
    if gap >= margin:
        return xy, 0.0, gap
    away = xy - near.mean(0)
    away /= np.linalg.norm(away) + 1e-9
    return xy + away * (margin - gap), margin - gap, gap


def _aim(cam: Camera, fing, a, b):
    """找一个俯视位，让台面上 a、b 两点（一件东西的两头）都落在画面里、离画面边和手指尽量远。"""
    from ..common import kin
    from .link import LIMITS
    from .motion import Planner
    P, chain = Planner(), kin.Chain(kin.URDF, "wrist_camera_link")
    c = (np.asarray(a) + np.asarray(b)) / 2
    az = math.atan2(c[1], -c[0])
    pts = np.array([[*a, TABLE_Z + 0.01], [*b, TABLE_Z + 0.01], [*c, TABLE_Z + 0.01]])
    free = cv2.distanceTransform((~fing).astype(np.uint8), cv2.DIST_L2, 3)
    best = None
    for pan in (az, az - 0.2, az + 0.2):
        for j2 in np.arange(0.2, 1.21, 0.1):
            for j4 in np.arange(0.3, 1.61, 0.1):
                for j6 in (-0.6, -0.4, -0.2):
                    q = np.array([pan, j2, 0.0, j4, 0.0, j6, 0.0])
                    if (q < LIMITS[:, 0] + 0.05).any() or (q > LIMITS[:, 1] - 0.05).any():
                        continue
                    if min(P.lowest(q, 0.04), P.arm_points(q)[:, 2].min(), P.palm_points(q)[:, 2].min()) < TABLE_Z + 0.215:
                        continue
                    p, R = chain.fk(q[None])
                    uv = cam.project(p[0], R[0], pts)[:, :2]
                    if not np.isfinite(uv).all() or (uv[:, 0] < 30).any() or (uv[:, 0] > 610).any() or (uv[:, 1] < 30).any() or (uv[:, 1] > 450).any():
                        continue
                    margin = float(min(free[int(v), int(u)] for u, v in uv))
                    if margin > 25 and (best is None or margin > best[0]):
                        best = (margin, q)
    return None if best is None else best[1]


def decide_pose(name: str, obs: list, home_xy) -> tuple[str, str]:
    """洗手液 / 洗面奶 是立着还是躺着。看图（俯拍）自己分不清：瓶头朝外躺着的瓶子，从上面看和立着的一模一样（11-25 反复白抓）。
    ① 两个视角都把它拍全了（远端干净、投影长度差不到 25%）→ 比远端在台面上的投影：差 < 2.5 cm 是躺着，> 4.5 cm 是立着（视差）。
    ② 否则按这件事本身的规律：立着的只会在原位附近（是机械臂刚放好的）——按立着算的落脚点离原位 7 cm 以内才算立着，其余都按躺着。
       代价：真有一瓶立在别处时会被当成躺着去夹（夹不到会重看），这种情况在整理任务里很少。
    返回 ("lying" / "standing", 理由)。"""
    flat = [f for f in ((d if d["pose"] == "lying" else d.get("alt")) for d in obs) if f is not None]
    good = [f for f in flat if f.get("top_clean")]
    discs = [float(np.linalg.norm(a_["top"] - b_["top"])) for i_, a_ in enumerate(good) for b_ in good[i_ + 1:]
             if 0.75 < a_["length"] / max(b_["length"], 1e-6) < 1.33]
    if discs:
        disc = min(discs)
        if disc < 0.025:
            return "lying", f"两个视角投到台面上的远端对得上（差 {disc * 100:.1f} cm）"
        if disc > 0.045:
            return "standing", f"两个视角投到台面上的远端对不上（差 {disc * 100:.1f} cm）"
    feet = [np.asarray((d if d["pose"] != "lying" else d.get("alt") or d)["xy"], float) for d in obs]
    dist = min(float(np.linalg.norm(f - np.asarray(home_xy, float))) for f in feet) if feet else 9.0
    return ("standing", f"就在原位旁边（{dist * 100:.0f} cm）") if dist < 0.07 else ("lying", f"离原位 {dist * 100:.0f} cm（立着的只会在原位）")


def _cup_homes() -> dict:
    """两只杯子现在的位置：这一轮看到过就用看到的（位置记忆），否则用记忆地图里的原位。"""
    mem = read_memory()["items"]
    bel = Belief.load().d
    return {c: (bel[c]["xy"] if c in bel and bel[c].get("conf", 0) >= 0.5 else (mem[c].get("base_xy") or mem[c]["xyz"][:2])) for c in mem if c.startswith("cup")}


VLM_RAW: dict = {}                       # 每个视角里大模型原样的回答（像素），复看时拿来查「是不是在杯口圈里」


def in_cup_evidence(k: int, name: str, cup: str) -> tuple[bool | None, str]:
    """做完「放进杯子」之后的那一眼（视角 k）里，大模型指的像素说明了什么：这件东西有没有一头落在杯口那一圈里。
    台面上的点投到画面里不会落进杯口的椭圆（杯口比台面高 10 cm，落进去的话早被杯身挡住了），所以「看得见的一头在杯口圈里」= 插在杯里。
    11-26：黑牙刷斜靠在杯沿上，俯拍看起来几乎是横的，看图判断说「横搭在杯沿上、没进杯」，其实进了。
    返回 (True 在杯里 / False 不在 / None 这一眼说不清, 说明)。"""
    r = VLM_RAW.get(k) or {}
    o, c = r.get(name), r.get(cup)
    if not o or not c or "error" in r or not o.get("visible") or not c.get("visible") or len(c.get("rim_c", [])) != 2:
        return None, ""
    from . import vlm
    rc = vlm.rim_centre(c)
    half = max(12.0, abs(c["rim_r"][0] - c["rim_l"][0]) / 2)
    d = min(float(np.linalg.norm(np.array(o[e], float) - rc)) for e in ("a", "b")) / half
    if d < 1.0 or (o["pose"] == "in_cup" and d < 1.7):
        return True, f"它有一头落在{INFO[cup]['zh']}的杯口圈里（离杯口中心 {d:.1f} 个杯口半径）"
    if o["pose"] == "lying" and d > 2.2:
        return False, f"它整支都在{INFO[cup]['zh']}杯口圈外（最近的一头离杯口中心 {d:.1f} 个杯口半径）"
    return None, ""


def seg_backend() -> str:
    """找东西用什么：sam3 = 分割模型 + 模型认物（原来的）；vlm = 多模态模型直接指（config/workflow.json 的 settings.segment）。"""
    from . import workflow
    return workflow.load()["settings"].get("segment", "sam3")


T0 = time.time()                         # 进程启动时刻 = 这一轮开始
LAST: dict = {"t": 0.0, "out": None}     # 最近一次扫描的结果（同一进程里）


def look(arm, identify: bool | None = None, poses=None, focus=None, reuse_s: float = 0.0) -> dict:
    """扫一圈 → {items, cups, home, inside, view_files}（和 tidy.look() 同结构），并更新位置记忆和看板。
    reuse_s > 0：这么多秒以内刚扫过、中间没动过东西，就直接用那次的结果（一次练习里原来要扫 4 圈，其中 2 圈是重复的）。"""
    if reuse_s > 0 and LAST["out"] is not None and time.time() - LAST["t"] < reuse_s:
        return json.loads(json.dumps(LAST["out"], default=_js))
    if identify is None:
        from . import workflow
        identify = workflow.load()["settings"].get("identify", "colour") == "llm"
    cam, fing = Camera.load(), _fingers()
    mem = read_memory()["items"]
    home = {n: (mem[n].get("base_xy") or mem[n]["xyz"][:2]) for n in mem}
    arm.payload_kg = 0
    arm.grip(0.078)
    say("act", "扫描台面：抬高、张开夹爪，腕部相机左中右各看一眼" + (f"（重点：{'、'.join(INFO[n]['zh'] for n in focus)}）" if focus else ""), stage="explore")
    best: dict[str, dict] = {}
    views = []
    CUP_VIEWS.clear()
    BOX_PTS.clear()
    # 先把三眼都拍完（手臂不停下来等），再并行处理（SAM3 分割 + 模型认物各要几秒到十几秒）：一圈从约 45 s 降到约 20 s
    from concurrent.futures import ThreadPoolExecutor
    shots = [(k, _shoot(arm, k, q)) for k, q in enumerate(poses or SWEEP)]
    with ThreadPoolExecutor(max_workers=3) as ex:
        done = list(ex.map(lambda ks: _process(arm, ks[0], ks[1], cam, fing, identify), shots))
    for det, v in done:
        views.append(v)
        for n, d in det.items():
            if n not in best or d["rank"] > best[n]["rank"]:
                best[n] = d
    for n in ("handwash", "cleanser"):
        if n not in best:
            continue
        want, why = decide_pose(n, [det[n] for det, _ in done if n in det], home[n])
        if (best[n]["pose"] == "lying") == (want == "lying"):
            continue
        obs = [det[n] for det, _ in done if n in det]
        if want == "lying":
            new = max((d if d["pose"] == "lying" else d["alt"] for d in obs), key=lambda f_: (bool(f_.get("top_clean")), f_["length"]))
        else:
            new = max((d if d["pose"] != "lying" else d["alt"] for d in obs), key=lambda f_: f_["score"] * f_["area"])
        new = {**new, "rank": new["score"] * new["area"], "view": best[n]["view"]}
        say("observe", f"{INFO[n]['zh']}：看图说是{'立着' if best[n]['pose'] != 'lying' else '躺着'}，{why} → 按{'躺着' if want == 'lying' else '立着'}算", stage="inspect")
        best[n] = new
    for n in ("handwash", "cleanser"):
        # 哪头朝外：几个视角各有各的说法时少数服从多数（只拍到半截的那一眼最容易说反）
        votes = [f.get("head_out") for f in ((d if d["pose"] == "lying" else d.get("alt")) for det, _ in done for m_, d in det.items() if m_ == n)
                 if f is not None and f.get("head_out") is not None]
        if n in best and best[n]["pose"] == "lying" and votes:
            best[n]["head_out"] = bool(sum(votes) * 2 >= len(votes))
    def dedupe():
        """不同视角把同一件东西认成了两个名字（只拍到半截时常见）：位置重合（< 6 cm）的只留把握高的那个。"""
        names = [n for n in best if not n.startswith("cup")]
        for a in names:
            for b in names:
                # 只在会互相认错的东西之间去重（三件白色的 / 两支牙刷）：牙膏压在牙刷上面时两者位置本来就重合，
                # 之前会把牙膏当成重复的删掉，于是先去抽压在下面的牙刷（11-25 22:05）
                if a < b and a in best and b in best and a.startswith("brush") == b.startswith("brush") \
                        and np.linalg.norm(np.asarray(best[a]["xy"]) - best[b]["xy"]) < 0.06:
                    key = lambda n: (best[n].get("length", 0), best[n]["rank"])      # noqa: E731  看到得多（更长）的那个更可信
                    best.pop(a if key(a) < key(b) else b)

    dedupe()
    placed = {n for n, b_ in Belief.load().d.items() if b_.get("in_cup") and b_.get("conf", 0) >= 0.5 and b_.get("t", 0) > T0}   # 这一轮已经放进杯子的不算没找到（上一轮的记忆不作数）
    missing = [n for n in mem if not n.startswith("cup") and n not in best and n not in placed and (not focus or n in focus)]
    for side, qn in (("左", NEAR[0]), ("右", NEAR[1])) if missing else ():
        # 三眼都没找到的：多半躺在底座跟前。三眼扫描只看得到离底座 18 cm 以外（实测覆盖图），更近的地方是盲区 ——
        # 把手腕压到最低、相机降到离台面 23 cm 垂直往下看，能看到离底座 10~24 cm 的一侧（11-25 黑牙刷连着几轮「没看到」，操作者：低下相机就能看到）
        say("act", f"没找到{'、'.join(INFO[n]['zh'] for n in missing)} → 低头看底座{side}前方跟前", stage="explore")
        det, v = _view(arm, len(views), qn, cam, fing, identify)
        views.append(v)
        for n, d in det.items():
            if n.startswith("cup") or float(np.linalg.norm(d["xy"])) < 0.11:      # 这个角度会拍到底座板和线缆：落在底座板上的不算
                continue
            if n not in best or d["rank"] > best[n]["rank"]:
                best[n] = d
        arm.move(np.array(SWEEP[0], float), tol=0.08, settle_s=0.05)              # 低头位离台面近：先回到高处再去别的地方
        dedupe()
        missing = [n for n in missing if n not in best]
        if not missing:
            break
    # 要用的那件只看到半截（出画 / 被手指挡）：对着它再看一眼
    for n in (focus or []):
        d = best.get(n)
        if d is None and mem.get(n, {}).get("inside"):
            # 该进杯子的东西三眼都没找到：多半躺在杯子和底座之间、贴着画面下沿。对着「杯子正前方」那一段再看一眼
            cb = Belief.load().d.get(mem[n]["inside"])
            c0 = np.array(cb["xy"] if cb else home[mem[n]["inside"]])
            q = _aim(cam, fing, c0 * 0.42, c0 * 0.92)
            if q is not None:
                det, v = _view(arm, len(views), q, cam, fing, identify)
                views.append(v)
                for m_, d_ in det.items():
                    if m_ not in best or d_["rank"] > best[m_]["rank"]:
                        best[m_] = d_
            d = best.get(n)
        if d is not None and d.get("cut") and d["pose"] != "lying":
            # 只拍到一截、还被判成「立着」的：多半是躺在底座跟前、大半截在画面外（11-25 洗手液）。到它正上方近看一眼再说
            from .motion import Planner
            Pn, xy_ = Planner(), np.asarray(d["xy"], float)
            az = math.atan2(xy_[1], xy_[0])
            qn = None
            for r_ in (max(0.15, float(np.linalg.norm(xy_)) - 0.02), 0.18, 0.21):
                for pt in (55, 50, 45, 40):
                    qn = Pn.reach([r_ * math.cos(az), r_ * math.sin(az), 0.20], pt)
                    if qn is not None:
                        break
                if qn is not None:
                    break
            if qn is not None:
                det, v = _view(arm, len(views), qn, cam, fing, identify)
                views.append(v)
                if n in det and (not det[n].get("cut") or det[n]["pose"] == "lying"):
                    best[n] = det[n]
            d = best.get(n)
        if d is None or not d.get("cut") or d["pose"] != "lying":
            continue
        q = _aim(cam, fing, d["top"], d["top"] - (d["top"] - d["bottom"]) / (np.linalg.norm(d["top"] - d["bottom"]) + 1e-9) * INFO[n]["h"])
        if q is None:
            continue
        det, v = _view(arm, len(views), q, cam, fing, identify)
        views.append(v)
        if n in det and (not det[n].get("cut") or det[n].get("length", 0) > d.get("length", 0)):
            best[n] = det[n]
        for m_, d_ in det.items():
            if m_ != n and (m_ not in best or d_["rank"] > best[m_]["rank"]):
                best[m_] = d_
    dedupe()
    out = {"items": {}, "cups": {}, "home": home, "inside": {n: mem[n].get("inside") for n in mem}, "source": "wrist",
           "view_files": [v["file"] for v in views]}
    vis = {v["k"]: cv2.imread(v["file"]) for v in views}
    for n, d in best.items():
        e = {k_: (np.round(v_, 4).tolist() if isinstance(v_, np.ndarray) else v_) for k_, v_ in d.items() if k_ not in ("mask", "rank", "area", "alt")}
        e["dist_to_home"] = round(float(np.linalg.norm(np.array(e["xy"]) - home[n])), 3)
        for f in ("length", "width", "score"):
            if f in e:
                e[f] = round(e[f], 3)
        if n.startswith("cup"):
            # 多个视角融合：没被挡的视角按 IoU 加权平均；视角之间差多少 = 这次定位的不确定度
            vs = [v for v in CUP_VIEWS.get(n, []) if not v["cut"]] or CUP_VIEWS.get(n, [])
            if vs:
                wts = np.array([v["iou"] for v in vs]) ** 2
                xy = (np.array([v["xy"] for v in vs]) * wts[:, None]).sum(0) / wts.sum()
                spread = float(np.ptp([v["xy"] for v in vs], 0).max()) if len(vs) > 1 else None
                e["xy"] = np.round(xy, 4).tolist()
                e["dist_to_home"] = round(float(np.linalg.norm(xy - home[n])), 3)
                e["n_views"], e["spread_cm"] = len(vs), None if spread is None else round(spread * 100, 1)
                e["cut"] = all(v["cut"] for v in vs)
            conf = min(0.95, float(d.get("iou", 0.7))) * (0.6 if e.get("cut") else 1.0) * (0.7 if (e.get("spread_cm") or 0) > 2.0 else 1.0)
            out["cups"][n] = {"xy": e["xy"], "moved": e["dist_to_home"] > 0.025, "standing": True, "rim_z": CUP_GEOM[n]["rim_z"],
                              "view": d["view"], "iou": d.get("iou"), "n_views": e.get("n_views"), "spread_cm": e.get("spread_cm"),
                              "conf": round(conf, 2), "cut": bool(e.get("cut"))}
        else:
            out["items"][n] = e
        cnt, _ = cv2.findContours(d["mask"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        col = tuple(int(INFO[n]["color"][i:i + 2], 16) for i in (5, 3, 1))
        cv2.drawContours(vis[d["view"]], cnt, -1, col, 2)
        vv, uu = np.nonzero(d["mask"])
        cv2.putText(vis[d["view"]], f"{n} {d['pose']}", (int(uu.min()), max(14, int(vv.min()) - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 255), 1)
    cv2.imwrite(str(OUT / "look.jpg"), np.hstack([vis[v["k"]] for v in views]))
    # 位置记忆
    bel = Belief.load()
    bel.update(out, lambda xy: any(_visible(cam, v["p"], v["R"], xy, fing) for v in views))
    for cup in ("cup_green", "cup_pink"):                # 杯子这次没扫到但记忆可信：沿用记忆（杯子不会自己动）
        b = bel.d.get(cup)
        if cup not in out["cups"]:
            ok = b is not None and b["conf"] >= 0.5
            if not ok:                                   # 杯里插着东西时从上面认不出杯子：用最近 2 小时融合定位的轨迹（杯子是粘住的）
                try:
                    tr = [t for t in json.loads(TRACK.read_text()).get(cup, []) if time.time() - t["t"] < 7200]
                except (OSError, json.JSONDecodeError):
                    tr = []
                if tr:
                    b, ok = {"xy": np.mean([t["xy"] for t in tr[-4:]], 0).round(4).tolist(), "conf": 0.6}, True
            out["cups"][cup] = {"xy": b["xy"] if ok else home[cup], "moved": True, "standing": ok, "rim_z": mem[cup].get("z_top") or 0.096,
                                "remembered": ok}
    out["box"] = np.round(np.vstack(BOX_PTS), 3).tolist() if BOX_PTS and sum(len(b) for b in BOX_PTS) else []
    (OUT / "look.json").write_text(json.dumps(out, indent=1, ensure_ascii=False, default=_js))
    bel.publish()
    seen_txt = "，".join(f"{INFO[n]['zh']} {'立' if b['pose'] == 'standing' else '躺'} {b['conf']:.0%}" for n, b in bel.d.items() if b["conf"] >= 0.3)
    lost = [INFO[n]["zh"] for n, b in bel.d.items() if b["conf"] < 0.3]
    confs = [b["conf"] for n, b in bel.d.items() if not focus or n in focus or n.startswith("cup")]
    LAST.update(t=time.time(), out=out)
    say("observe", f"位置记忆更新：{seen_txt or '什么都没看到'}" + (f"；不确定在哪：{'、'.join(lost)}" if lost else ""), stage="inspect",
        confidence=round(float(min(confs)), 2) if confs else None)
    return out


class Belief:
    """位置记忆单元：每件东西现在在哪、有多可信、怎么知道的。"""

    def __init__(self, d: dict | None = None):
        self.d = d or {}

    @classmethod
    def load(cls) -> "Belief":
        try:
            return cls(json.loads(BELIEF.read_text(encoding="utf-8")))
        except (OSError, json.JSONDecodeError):
            return cls()

    def save(self) -> None:
        BELIEF.write_text(json.dumps(self.d, ensure_ascii=False, indent=1, default=_js), encoding="utf-8")

    def update(self, seen: dict, visible) -> None:
        now = time.time()
        got = {**seen["items"], **{c: {"pose": "standing", "xy": e["xy"], "conf": e.get("conf"), "cut": e.get("cut")}
                                   for c, e in seen["cups"].items() if not e.get("remembered")}}
        for n in INFO:
            if n in got:
                e = got[n]
                self.d[n] = {"xy": e["xy"], "pose": e["pose"], "top": e.get("top"), "bottom": e.get("bottom"), "head_out": e.get("head_out"),
                             "in_cup": e.get("in_cup"), "conf": e.get("conf") or (0.6 if e.get("cut") else min(0.9, 0.5 + 0.45 * e.get("score", 0.9))),
                             "t": now, "source": "腕部相机看到"}
            elif n in self.d:
                b = self.d[n]
                if b.get("in_cup"):
                    continue                              # 插在杯子里的从上面常常认不出来：杯子没动就认为它还在
                if visible(b["xy"]):
                    b.update(conf=min(b["conf"], 0.1), source="那里看过了，没有它")
                else:
                    b.update(conf=round(b["conf"] * 0.8, 2), source="这次没扫到那一片，沿用记忆")
        self.save()

    def placed(self, name: str, xy, pose: str = "standing", in_cup: str | None = None, conf: float = 0.8) -> None:
        """机械臂刚把它放下、复看也判成了：按放的位置记（下次扫到再校正）。
        把握 0.8：位置是自己放的、复看确认过，比「扫一眼看到」（0.6 左右）可靠（以前给 0.6，放完地图上反而比没放时还低）。"""
        self.d[name] = {"xy": [round(float(v), 4) for v in xy], "pose": pose, "in_cup": in_cup, "conf": conf, "t": time.time(),
                        "source": "机械臂放的位置"}
        self.save()
        self.publish()

    def publish(self) -> None:
        """写进世界模型（看板的记忆地图）。"""
        from .world import World
        w = World.load()
        if not w.memory:
            return
        obs = {}
        for n, b in self.d.items():
            o = {"zh": INFO[n]["zh"], "color": INFO[n]["color"], "h": INFO[n]["h"], "w": INFO[n]["w"], "t": INFO[n]["t"], "xy": b["xy"],
                 "pose": b["pose"] if b["conf"] >= 0.3 else "unknown", "conf": b["conf"], "source": b["source"],
                 "why": f"{b['source']} · {time.strftime('%T', time.localtime(b['t']))}"}
            if b.get("in_cup"):
                o["inside"] = b["in_cup"] if isinstance(b["in_cup"], str) else w.memory.get(n, {}).get("inside")
            if b["pose"] == "lying" and b.get("top") and b.get("bottom"):
                d = np.array(b["top"]) - b["bottom"]
                o["yaw"] = float(math.atan2(d[1], d[0]))
                o["head_dir"] = (d / (np.linalg.norm(d) + 1e-9)).round(3).tolist() if b.get("head_out") is not False else None
            obs[n] = o
        w.observed = obs
        w.publish()


# -- 杯子：整圈轮廓拟合 ------------------------------------------------------------------
#: 11-24 用六个视角的轮廓标出来的（IoU 最大）：绿杯 0.94、粉杯 0.78（粉杯有把手，里面还插着牙膏）
CUP_GEOM = {c: {k: float(g[k]) for k in ("r_top", "r_base", "rim_z")} for c, g in SCENE["cups"].items()}       # config/scene.json


#: 两只杯子的外观特征：运行时边跑边学（_learn_cup），不随仓库带；还没学过时实时跟踪用写死的颜色范围
FEATURES = ROOT / "state" / "memory" / "cup_features.json"


def _learn_cup(name: str, rgb, mask, iou: float) -> None:
    """记住杯子长什么样（外观特征）：每次轮廓对得好的检测（重合 ≥ 0.75）都把掩码里的色相 / 饱和度 / 亮度分布滑动平均进特征文件。
    实时跟踪（live.py）按它定颜色范围找杯子，不再用写死的阈值；换了光照 / 换了杯子会自己跟上。"""
    if iou < 0.75:
        return
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)[mask]
    if len(hsv) < 500:
        return
    h = hsv[:, 0].astype(float)
    if name == "cup_pink":
        h = np.where(h < 90, h + 180, h)                 # 粉色的色相跨 0：挪到 90~270 再统计
    new = {"h": [float(np.percentile(h, 5)), float(np.percentile(h, 95))], "s": [float(np.percentile(hsv[:, 1], 5)), float(np.percentile(hsv[:, 1], 95))],
           "v": [float(np.percentile(hsv[:, 2], 5)), float(np.percentile(hsv[:, 2], 95))]}
    try:
        d = json.loads(FEATURES.read_text())
    except (OSError, json.JSONDecodeError):
        d = {}
    old = d.get(name)
    if old:
        k = 0.2
        new = {c: [round((1 - k) * old[c][i] + k * new[c][i], 1) for i in (0, 1)] for c in ("h", "s", "v")}
        new["n"] = old.get("n", 0) + 1
    else:
        new["n"] = 1
    new["t"] = time.strftime("%F %T")
    d[name] = new
    FEATURES.parent.mkdir(parents=True, exist_ok=True)
    FEATURES.write_text(json.dumps(d, ensure_ascii=False, indent=1))


def cup_colour_mask(name: str, bgr) -> np.ndarray | None:
    """按记住的外观特征在画面里找这只杯子的像素（uint8 0/255）；还没学过返回 None。"""
    try:
        f = json.loads(FEATURES.read_text())[name]
    except (OSError, json.JSONDecodeError, KeyError):
        return None
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h = hsv[..., 0].astype(np.int32)
    if name == "cup_pink":
        h = np.where(h < 90, h + 180, h)
    ok = (h >= f["h"][0] - 4) & (h <= f["h"][1] + 4) & (hsv[..., 1] >= f["s"][0] - 15) & (hsv[..., 2] >= f["v"][0] - 25)
    return ok.astype(np.uint8) * 255


def cup_blob(name: str, bgr, min_area: int = 1500):
    """不用分割模型找杯子：按学到的颜色取像素，先做一次大核闭运算把被杯里东西（牙膏、牙刷）隔开的几块连起来，取最大的一团。
    返回 bool 掩码（那一团的整个轮廓，中间被挡住的缝也填上了）；没找到返回 None。
    11-26：杯里插着东西时颜色像素碎成三四块，各自都不到 1500 px，整只杯子就丢了。"""
    cm = cup_colour_mask(name, bgr)
    if cm is None:
        return None
    cm = cv2.morphologyEx(cm, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    closed = cv2.morphologyEx(cm, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (27, 27)))
    n_c, lab, st, _ = cv2.connectedComponentsWithStats(closed)
    if n_c <= 1:
        return None
    i_ = 1 + int(st[1:, cv2.CC_STAT_AREA].argmax())
    return (lab == i_) if st[i_, cv2.CC_STAT_AREA] >= min_area else None


def fit_cup(mask, cam: Camera, p, R, name: str, xy0, occl=None) -> tuple[np.ndarray, float]:
    """立着的杯子的中心：把「杯口圆 + 杯底圆」投到画面里取凸包，和掩码比重合度（IoU），搜 (x, y) 使它最大。
    用的是整圈轮廓，不是只看底边那几个像素（底边被把手、被杯身自己挡时差 3~5 cm）。返回 (xy, IoU)；IoU 就是这次定位的把握。"""
    from scipy.optimize import minimize
    g = CUP_GEOM[name]
    m = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))     # 去掉把手这种细的
    if m.sum() < 0.5 * mask.sum():
        m = mask.astype(np.uint8)
    # 杯里插着东西时杯口那一段被挡住，掩码缺一块：把缺口补上（取凸包）再拟合
    cnt, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if cnt:
        hull = np.zeros_like(m)
        cv2.fillConvexPoly(hull, cv2.convexHull(np.vstack(cnt)), 1)
        if hull.sum() < 1.35 * m.sum():
            m = hull
    if occl is not None:
        occl = cv2.dilate(np.asarray(occl, np.uint8), np.ones((7, 7), np.uint8))
        if cnt:
            # 杯里插着东西时，看得见的粉色只剩一圈月牙（左沿 + 右壁 + 底边）：它们的凸包才是杯子的轮廓。
            # 凸包里属于「挡在前面的东西」的像素补进掩码（11-25：粉杯 SAM 得分 0.91、轮廓重合却只有 0.33，被当成没看到）
            hull = np.zeros_like(m)
            cv2.fillConvexPoly(hull, cv2.convexHull(np.vstack(cnt)), 1)
            m = m | (hull & occl)
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        occl = occl & (1 - m)
    a = np.linspace(0, 2 * np.pi, 28, endpoint=False)
    ring = np.stack([np.cos(a), np.sin(a)], 1)
    h, w = m.shape

    def render(xy):
        pts = np.vstack([np.c_[xy + ring * g["r_top"], np.full(len(a), g["rim_z"])], np.c_[xy + ring * g["r_base"], np.full(len(a), TABLE_Z)]])
        uv = cam.project(p, R, pts)[:, :2]
        if not np.isfinite(uv).all():
            return None
        out = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(out, cv2.convexHull(uv.astype(np.float32)).astype(np.int32), 1)
        return out

    def cost(xy):
        r = render(np.asarray(xy))
        if r is None:
            return 1.0
        inter = float((r & m).sum())
        # occl = 可能挡在杯子前面的东西（杯里插着的牙膏 / 牙刷、手指）：模型落在这些像素上不扣分 ——
        # 杯子明明在画面里，只因为上半截被杯里的东西挡住，重合度只有 0.33~0.45，被当成「没看到」（11-25 操作者指出）
        union = (r | m) if occl is None else (m | (r & ~occl))
        return 1.0 - inter / max(float(union.sum()), 1.0)

    best = None
    for dx, dy in ((0, 0), (0.02, 0), (-0.02, 0), (0, 0.02), (0, -0.02)):
        res = minimize(cost, np.asarray(xy0, float) + [dx, dy], method="Nelder-Mead", options={"xatol": 5e-4, "fatol": 1e-4, "maxiter": 120,
                       "initial_simplex": np.asarray(xy0, float) + [dx, dy] + np.array([[0, 0], [0.012, 0], [0, 0.012]])})
        if best is None or res.fun < best.fun:
            best = res
    return best.x, 1.0 - float(best.fun)


def refine_cup(arm, name: str, xy, tag: str = "", pitches=(60, 50, 70), yaw: float = 0.0) -> dict:
    """近看修正杯子位置：夹爪张开移到杯口正上方（相机离杯口约 12 cm），再拟合一次轮廓。
    远看一眼的误差约 1~1.5 cm（11-24 实测远近差 1.2 cm），近看把它压下去；两次的差记下来当「远看误差」的样本。
    返回 {xy, iou, shift_cm, conf, ok}；近看没拟合好（IoU < 0.6）就保留远看的值。"""
    from .motion import TCP_X, TIP_X, Planner
    P, cam, fing = Planner(), Camera.load(), _fingers()
    g = CUP_GEOM[name]
    xy = np.asarray(xy, float)
    out = {"xy": xy.round(4).tolist(), "iou": None, "shift_cm": None, "conf": 0.5, "ok": False}
    q = None
    for pitch in pitches:
        Rt = P.tool_frame(xy, pitch, yaw)
        q = P.reach(np.array([*xy, g["rim_z"] + 0.045]) - Rt[:, 0] * (TIP_X - TCP_X), pitch, yaw)
        if q is not None:
            break
    if q is None:
        return out
    arm.grip(0.078)
    hi = P.reach(P.tcp(q)[0] + [0, 0, 0.08], pitch)
    if hi is not None:
        arm.move(hi, tol=0.08)
    arm.move(q)
    time.sleep(0.4)
    s = arm.shot(OUT / f"cup_close_{name}{tag}")
    p, R = arm.camera(np.array(s["q"]))
    key_green = name == "cup_green"
    best = None
    occl = fing.copy()
    if seg_backend() == "vlm":
        # 不用分割模型：按学到的颜色特征取这只杯子的像素（最大的一块）；被杯里东西挡掉的部分由轮廓拟合自己补
        from . import vlm
        bgr_c = cv2.cvtColor(s["img"], cv2.COLOR_RGB2BGR)
        o = vlm.point_cup(bgr_c, name)
        if hi is not None:
            arm.move(hi, tol=0.08)
        if "error" in o or not o.get("visible") or not o.get("upright", True):
            return out
        x = cam.to_plane(p, R, vlm.rim_centre(o)[None], g["rim_z"])[0][:2]
        iou = 0.7                                        # 只有大模型指的杯口中心时的名义重合度
        cm = cup_blob(name, bgr_c, min_area=3000)
        if cm is not None:                               # 颜色轮廓拟合和它差不到 1.2 cm 才采用（更细）；差得多说明颜色被光线带偏了
            x_f, iou_f = fit_cup(cm & ~fing, cam, p, R, name, x, occl=fing.copy())
            if iou_f >= 0.45 and np.linalg.norm(x_f - x) < 0.012:
                x, iou = (x + x_f) / 2, max(iou, iou_f)
        shift = float(np.linalg.norm(x - xy))
        out.update(iou=round(float(iou), 2), shift_cm=round(shift * 100, 1))
        if shift < 0.04:
            out.update(xy=x.round(4).tolist(), ok=True, conf=round(min(0.97, iou + 0.1), 2))
            b = Belief.load()
            b.d[name] = {"xy": out["xy"], "pose": "standing", "conf": out["conf"], "t": time.time(), "source": f"腕部相机近看（大模型指杯口，{o['secs']} s）"}
            b.save()
            b.publish()
        return out
        close = {}
    else:
        close = segment_remote(OUT / f"cup_close_{name}{tag}.jpg", prompts=["green cup", "pink cup", "cup", "toothpaste tube", "toothbrush", "black toothbrush"],
                               shape=s["img"].shape[:2])
    for lst in close.values():
        for sc, m in lst:
            c = colours(s["img"], m)
            same = (c["green"] > 0.5 and c["cyan"] > 0.3) if key_green else c["pink"] > 0.5
            if not same:
                if 300 < m.sum() < 60000:
                    occl |= m
                continue
            if m.sum() >= 3000 and (best is None or m.sum() > best.sum()):
                best = m & ~fing
    if hi is not None:
        arm.move(hi, tol=0.08)
    if best is None:
        return out
    x, iou = fit_cup(best, cam, p, R, name, xy, occl=occl)
    shift = float(np.linalg.norm(x - xy))
    out.update(iou=round(iou, 2), shift_cm=round(shift * 100, 1))
    if iou >= 0.45 and shift < 0.04:      # 杯里插着东西时重合度只有 0.5 左右；可不可信由 locate_cup 看几眼之间一致不一致来定
        out.update(xy=x.round(4).tolist(), ok=True, conf=round(min(0.97, iou + 0.1), 2))
        b = Belief.load()
        b.d[name] = {"xy": out["xy"], "pose": "standing", "conf": out["conf"], "t": time.time(), "source": f"腕部相机近看（IoU {iou:.2f}）"}
        b.save()
        b.publish()
        with open(ROOT / "state" / "memory" / "far_vs_close.jsonl", "a") as f:          # 远看误差的样本：积累起来就是定位精度的统计
            f.write(json.dumps({"t": time.strftime("%F %T"), "cup": name, "far": xy.round(4).tolist(), "close": out["xy"], "iou": out["iou"]}) + "\n")
    return out




def locate_cup(arm, name: str, xy_far, conf_far: float | None = None) -> dict:
    """放之前给杯子定位：不用单独一次的坐标，把几路估计融合起来，并且每次都更新。
      ① 这次远看（扫描）              权重低
      ② 近看两眼（不同俯角 / 方向）     权重 = 轮廓重合度；两眼相差 > 1.2 cm 说明有一眼不可靠，再补一眼取最接近的两个
      ③ 这只杯子最近的定位轨迹（cup_track.json，2 小时内）：新结果和轨迹一致（< 1.5 cm）就并进去一起平均（杯子没动，越量越准）；
         不一致 = 杯子被挪了，轨迹清零，从这次重新开始
    返回 {xy, conf, spread_cm, n, source, shift_cm, ok}；conf 由「几路之间差多少」决定。"""
    xy_far = np.asarray(xy_far, float)
    looks = []
    for k, (pitches, yaw) in enumerate((((60, 50, 70), 0.0), ((45, 55, 40), 0.35), ((70, 60), -0.35))):
        r = refine_cup(arm, name, looks[-1]["xy"] if looks else xy_far, tag=f"_{k}", pitches=pitches, yaw=yaw)
        if r["ok"]:
            looks.append(r)
        if len(looks) >= 2:
            a = np.array([l["xy"] for l in looks])
            if np.linalg.norm(a[-1] - a[-2]) < 0.012 or len(looks) >= 3 or k == 2:
                break
    if not looks:
        return {"xy": xy_far.round(4).tolist(), "conf": 0.3, "spread_cm": None, "n": 0, "source": "只有远看", "shift_cm": 0.0, "ok": False}
    a = np.array([l["xy"] for l in looks])
    if len(looks) == 3:                                  # 三眼里取最接近的两眼
        d = [np.linalg.norm(a[i] - a[j]) for i, j in ((0, 1), (0, 2), (1, 2))]
        keep = ((0, 1), (0, 2), (1, 2))[int(np.argmin(d))]
        looks, a = [looks[i] for i in keep], a[list(keep)]
    w = np.array([l["iou"] for l in looks]) ** 2
    now = (a * w[:, None]).sum(0) / w.sum()
    spread = float(np.ptp(a, 0).max()) if len(a) > 1 else 0.015
    try:
        tr = json.loads(TRACK.read_text()).get(name, [])
    except (OSError, json.JSONDecodeError):
        tr = []
    tr = [t for t in tr if time.time() - t["t"] < 7200]
    src = f"近看 {len(looks)} 眼"
    if tr and np.linalg.norm(np.mean([t["xy"] for t in tr], 0) - now) < 0.015:
        hist = np.array([t["xy"] for t in tr[-6:]])
        fused = (now * 2 + hist.sum(0)) / (2 + len(hist))                  # 这次的算两票
        spread = max(spread, float(np.ptp(np.vstack([hist, now]), 0).max()))
        src += f" + 之前 {len(hist)} 次（一致）"
    else:
        if tr:
            src += f"；和之前差 {np.linalg.norm(np.mean([t['xy'] for t in tr], 0) - now) * 100:.1f} cm → 认为杯子被挪过，轨迹重置"
        tr, fused = [], now
    tr.append({"t": time.time(), "xy": now.round(4).tolist(), "iou": round(float(np.mean([l["iou"] for l in looks])), 2)})
    try:
        allt = json.loads(TRACK.read_text())
    except (OSError, json.JSONDecodeError):
        allt = {}
    allt[name] = tr[-12:]
    TRACK.write_text(json.dumps(allt, ensure_ascii=False, default=_js))
    conf = float(np.clip(0.97 - spread / 0.03 * 0.5, 0.3, 0.97)) * (1.0 if len(looks) > 1 else 0.8)
    if np.mean([l["iou"] for l in looks]) < 0.6 and len(looks) < 2:
        conf = min(conf, 0.5)                             # 重合度低又只有一眼：不够
    b = Belief.load()
    b.d[name] = {"xy": fused.round(4).tolist(), "pose": "standing", "conf": round(conf, 2), "t": time.time(), "source": f"融合定位（{src}）"}
    b.save()
    b.publish()
    return {"xy": fused.round(4).tolist(), "conf": round(conf, 2), "spread_cm": round(spread * 100, 1), "n": len(looks), "source": src,
            "shift_cm": round(float(np.linalg.norm(fused - xy_far)) * 100, 1), "ok": True}


if __name__ == "__main__":
    from .pipeline import ensure_arm
    a = ensure_arm()
    a.set_speed(0.25)
    o = look(a)
    for n, e in o["items"].items():
        print(f"{INFO[n]['zh']:5s} {e['pose']:8s} xy {e['xy']} 离原位 {e['dist_to_home'] * 100:.0f} cm 视角 {e['view']} {'被挡' if e.get('cut') else ''}"
              + (f" 朝上端 {e['top']} 头朝外 {e.get('head_out')}" if e["pose"] == "lying" else ""))
    print("杯子", o["cups"])
    print("记忆", {n: (b["pose"], b["conf"], b["source"]) for n, b in Belief.load().d.items()})
