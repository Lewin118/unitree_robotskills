"""实时跟踪（约 2 Hz）：不等「扫一圈」，机械臂停着、夹爪张开的时候，直接在腕部画面里用色块找两只杯子，
拟合轮廓（belief.fit_cup）更新位置记忆；记忆里说杯子在画面内、画面里却没有，就把那条记忆的可信度降下来。
只用颜色阈值 + 轮廓拟合，CPU 就够（不占 GPU）；物品（牙膏 / 牙刷…）还是靠扫描时的 SAM3。

    python -m r1task.real.live        # scripts/start_all.sh 会起
状态写 state/live.json（看板记忆地图角标用）。
"""
from __future__ import annotations

import json
import time

import cv2
import numpy as np

from dashboard.frame_io import read_frame

from . import belief
from .camera import Camera
from .views import TABLE_Z
from .world import ROOT

OUT = ROOT / "state" / "live.json"
HSV = {"cup_pink": [((158, 35, 140), (180, 150, 255)), ((0, 35, 140), (6, 150, 255))], "cup_green": [((68, 50, 110), (98, 255, 255))]}


def _arm():
    try:
        d = json.loads((ROOT / "state" / "arm.json").read_text())
    except (OSError, json.JSONDecodeError):
        return None
    if time.time() - d.get("t", 0) > 1.0 or d.get("n") != d.get("n2"):
        return None
    j = d["joints"]
    return {"q": np.array([x["q"] for x in j]), "dq": np.array([x["dq"] for x in j]), "grip": d.get("gripper", {}).get("q", 0.0)}


def _locked() -> bool:
    """有没有进程正拿着机械臂锁（agent.tools.arm_lock 用的 flock）。"""
    import fcntl
    from .world import ROOT
    try:
        with open(ROOT / "state" / "arm.lock", "a+") as f:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(f, fcntl.LOCK_UN)
        return False
    except BlockingIOError:
        return True
    except OSError:
        return False


def main() -> None:
    from ..common import kin
    cam, chain, fing = Camera.load(), kin.Chain(kin.URDF, "wrist_camera_link"), belief._fingers()
    near_f = cv2.dilate(fing.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)
    n, last, info = 0, 0.0, {}
    still_since, last_q = time.time(), None
    while True:
        time.sleep(0.45)
        # 看门狗：机械臂通着电却 3 分钟没动、也没有任务进程 → 自动收回断力（不管是哪个入口忘了收）
        w = _arm()
        if w is None or last_q is None or np.abs(w["q"] - last_q).max() > 0.01:
            still_since, last_q = time.time(), None if w is None else w["q"]
        elif time.time() - still_since > 180:
            import subprocess
            busy = subprocess.run(["pgrep", "-f", "r1task[.]core |r1task[.]agent run|r1task[.]real[.](tidy|belief|scene_cam)"], capture_output=True).returncode == 0
            busy = busy or _locked()                        # MCP 服务 / 别的入口正拿着机械臂锁在干活；只是开着没干活的不算
            if not busy:
                try:
                    from .link import RealArm
                    from .pipeline import park
                    from .world import say
                    say("info", "机械臂通电空闲超过 3 分钟：自动收回断力（防过热）", stage="verify")
                    park(RealArm(speed=0.2))
                except Exception as e:
                    print("自动收回失败:", e, flush=True)
            still_since = time.time()
        st = {"t": time.time(), "on": False, "why": "", "seen": {}, "n": n}
        a = _arm()
        if a is None:
            st["why"] = "机械臂断力 / 离线"
        elif np.abs(a["dq"]).max() > 0.04:
            st["why"] = "机械臂在动"
        elif a["grip"] < 13.0:
            st["why"] = "夹爪没张开（画面被挡）"
        else:
            try:
                img = cv2.imdecode(np.frombuffer(read_frame(ROOT / "frames" / "wrist.jpg"), np.uint8), cv2.IMREAD_COLOR)
            except Exception:
                img = None
            if img is None:
                st["why"] = "没有腕部画面"
            else:
                st["on"] = True
                p, R = chain.fk(a["q"][None])
                p, R = p[0], R[0]
                hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
                bel, changed = belief.Belief.load(), False
                for cup, ranges in HSV.items():
                    m = belief.cup_colour_mask(cup, img)            # 先用学到的外观特征；还没学过就用写死的范围
                    if m is None:
                        m = np.zeros(img.shape[:2], np.uint8)
                        for lo, hi in ranges:
                            m |= cv2.inRange(hsv, np.array(lo), np.array(hi))
                    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)) & ~fing.astype(np.uint8) * 255
                    k, lab, stats, _ = cv2.connectedComponentsWithStats(m)
                    b = bel.d.get(cup)
                    if k > 1 and stats[1:, cv2.CC_STAT_AREA].max() > 2500:
                        i = 1 + int(stats[1:, cv2.CC_STAT_AREA].argmax())
                        blob = lab == i
                        x, y, w, h = stats[i, :4]
                        if x < 5 or y < 5 or x + w > 635 or y + h > 472 or blob[near_f].sum() > 60:
                            st["seen"][cup] = "只看到一部分"
                            continue
                        vv, uu = np.nonzero(blob)
                        foot = cam.to_plane(p, R, belief._cup_base_px(blob)[None], TABLE_Z)[0][:2]
                        xy0 = b["xy"] if (b and np.linalg.norm(np.array(b["xy"]) - foot) < 0.10) else foot
                        xy, iou = belief.fit_cup(blob, cam, p, R, cup, xy0)
                        if iou < 0.72:
                            st["seen"][cup] = f"轮廓对不上（{iou:.2f}）"       # 倒了 / 被挡 / 不是它
                            continue
                        st["seen"][cup] = {"xy": xy.round(3).tolist(), "iou": round(iou, 2)}
                        moved = b is None or np.linalg.norm(np.array(b["xy"]) - xy) > 0.025
                        fused = b is not None and "融合" in b.get("source", "") and time.time() - b.get("t", 0) < 600
                        if (moved or b["conf"] < iou - 0.05) and not (fused and not moved):      # 刚做过融合定位的，没明显挪动就不覆盖
                            
                            bel.d[cup] = {"xy": xy.round(4).tolist(), "pose": "standing", "conf": round(min(0.95, iou), 2), "t": time.time(),
                                          "source": f"实时跟踪（色块 + 轮廓 {iou:.2f}）"}
                            changed = True
                    elif b and b["conf"] > 0.3 and belief._visible(cam, p, R, b["xy"], fing):
                        # 杯里已经插了东西：从上面看杯口被牙刷 / 牙膏挡住，色块认不全不等于杯子不在了（episode 71：粉杯放进两件后被降成「不确定」）
                        if any(v.get("in_cup") in (cup, True) and v.get("xy") and np.linalg.norm(np.array(v["xy"]) - b["xy"]) < 0.05
                               for n, v in bel.d.items() if not n.startswith("cup")):
                            st["seen"][cup] = "杯里有东西挡着，沿用记忆"
                            continue
                        b.update(conf=0.2, source="实时跟踪：原处看不到它了", t=time.time())
                        changed = True
                        st["seen"][cup] = "原处没有"
                if changed:
                    fresh = belief.Belief.load()                    # 别覆盖主流程刚写的别的条目：只改杯子这两条
                    for cup in HSV:
                        if cup in bel.d:
                            fresh.d[cup] = bel.d[cup]
                    fresh.save()
                    fresh.publish()
                n += 1
        dt = time.time() - last
        last = time.time()
        st["hz"] = round(1.0 / dt, 1) if dt < 5 else 0.0
        try:
            OUT.write_text(json.dumps(st, ensure_ascii=False))
        except OSError:
            pass


if __name__ == "__main__":
    main()
