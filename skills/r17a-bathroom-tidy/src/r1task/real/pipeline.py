"""一条命令跑完一个阶段。每一步都往看板的思考链路里写，结束后机械臂回折叠位断力。

    python -m r1task.real.pipeline remember      # 阶段一：扫描现在的摆放，建记忆地图
    python -m r1task.real.pipeline look          # 阶段二的第一步：近场扫描，和记忆地图比对
"""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from .items import INFO
from .world import MEMORY, NOTES, World, say

ROOT = Path(__file__).resolve().parents[3]


def ensure_arm():
    """控制端没起就起（握手约 12 s），返回 RealArm。"""
    from .link import RealArm
    if subprocess.run(["pgrep", "-x", "slow_move"], capture_output=True).returncode != 0:
        r = subprocess.run([str(ROOT / "scripts" / "start_arm.sh")], cwd=ROOT, capture_output=True, text=True)
        if r.returncode != 0:
            raise SystemExit(f"控制端起不来：{(r.stderr or r.stdout).strip() or '退出码 ' + str(r.returncode)}")
        time.sleep(13)
    arm = RealArm(speed=0.18)
    s = arm.state()
    if s["temp"].max() >= 60:
        raise SystemExit(f"电机 {s['temp'].tolist()}°C，太热，歇一会儿再来")
    if not arm.gripper_state().get("zeroed"):       # 控制端刚起来：夹爪零位断电后会变，先张到头定一次
        zero = arm.home_gripper()
        say("observe", f"夹爪回零：张到头定零位（偏移 {zero:+.2f} rad）", stage="explore")
    return arm


def park(arm) -> None:
    from .link import REST_Q
    if np.abs(arm.q - REST_Q).max() > 0.12:
        arm.move(np.array([0.0, 0.20, 0.0, 0.20, 0.0, -0.30, 0.0]))
        arm.move(REST_Q, tol=0.08)
    arm.gripper_off()
    arm.park()


def remember(folder: str | None = None) -> dict:
    """folder 给了就不重新扫描，只用那次扫描重建（改了识别方法之后用）。"""
    from . import memory_map, scan
    stamp = time.strftime("%m%d_%H%M")
    if folder is None:
        folder = f"state/scan/mem_{stamp}"
        w = World()
        w.goal = "阶段一：记住现在的摆放"
        w.note = "正在扫描……"
        w.publish()
        say("act", "阶段一开始：腕部相机从 17 个位姿扫描台面（约 3 分钟）", stage="explore", 存到=folder)
        arm = ensure_arm()
        try:
            scan.run(folder, speed=0.18)
        finally:
            park(arm)
    say("act", "SAM3 分割每个视角，按颜色认出七件物品，多视角求交定位置和高度", stage="inspect")
    MEMORY.parent.mkdir(parents=True, exist_ok=True)
    if MEMORY.is_file():
        shutil.copy(MEMORY, MEMORY.with_name(f"stage1_before_{stamp}.json"))
    m = memory_map.build(folder, str(MEMORY), masks_pkl=folder + "_masks.pkl")
    m["scan"] = f"{folder}（{time.strftime('%F %T')}，17 视角，夹爪合拢）"
    m["notes"] = {}
    MEMORY.write_text(json.dumps(m, indent=1, ensure_ascii=False))
    say("act", "精修：杯子用底边贴台面的那条弧拟合底面圆心；整理出空间关系；用第三视角做独立核对", stage="reason")
    from . import refine, scene_cam
    m = refine.run(folder)
    try:
        scene_cam.check_map()
    except Exception:
        pass
    try:                                                # 摆好时的第三视角原图：judge 看图复看时当参考
        from dashboard.frame_io import read_frame
        MEMORY.with_name("stage1_scene_ref.jpg").write_bytes(read_frame(Path("frames/scene.jpg")))
    except Exception:
        pass
    NOTES.write_text(json.dumps({"items": {}, "plan": [], "obstacles": [], "note": f"{time.strftime('%H:%M')} 记下的原始摆放"}, ensure_ascii=False, indent=1))
    w = World()
    for name, it in m["items"].items():
        base = {"zh": INFO[name]["zh"], "color": INFO[name]["color"], "xy": [round(v, 4) for v in (it.get("base_xy") or it["xyz"][:2])],
                "w": round(2 * it["base_r"], 3) if it.get("base_r") and not it.get("inside") else round(min(INFO[name]["w"], max(it.get("width", 0.05), 0.014)), 3),
                "h": INFO[name]["h"], "inside": it.get("inside")}
        w.memory[name] = {**base, "z_top": it.get("z_top"), "note": ""}
        w.observed[name] = {**base, "t": INFO[name]["t"], "pose": "standing", "conf": round(min(0.95, 0.5 + 0.05 * len(it["views"])), 2),
                            "source": "阶段一扫描（SAM3 + 颜色 + 多视角求交）", "views": len(it["views"]),
                            "why": f"{len(it['views'])} 个视角看到，求交残差 {it['residual_m'] * 1000:.0f} mm，顶高 {it.get('z_top')} m"
                                   + (f"，在{INFO[it['inside']]['zh']}里" if it.get("inside") else "")}
        sc = m.get("scene_check", {}).get(name)
        say("observe", f"{INFO[name]['zh']}：({base['xy'][0]:.3f}, {base['xy'][1]:.3f})" + (f"，在{INFO[it['inside']]['zh']}里" if it.get("inside") else "，立在台面上"),
            stage="inspect", 视角=len(it["views"]), 方法="底面圆拟合" if it.get("base_rms") is not None else "质心求交",
            误差=f"{(it.get('base_rms') or it['residual_m']) * 1000:.1f} mm", 顶高=it.get("z_top"),
            **({"第三视角核对": f"差 {sc['dist'] * 100:.1f} cm"} if sc else {}))
    w.relations, w.describe = m.get("relations", {}), m.get("describe", [])
    for line in w.describe:
        say("think", line, stage="reason")
    w.scan, w.goal = folder, "阶段一完成：已记住摆放，可以打乱了"
    w.note = f"{time.strftime('%H:%M')} 记下的原始摆放" + (f"；没找到：{'、'.join(INFO[n]['zh'] for n in m['missing'])}" if m["missing"] else "")
    w.publish()
    if m["missing"]:
        say("error", "没找到：" + "、".join(INFO[n]["zh"] for n in m["missing"]), stage="verify")
    say("done", f"记住了 {len(m['items'])} / {len(INFO)} 件。机械臂已回折叠位断力。", stage="verify")
    return m


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "remember":
        m = remember(sys.argv[2] if len(sys.argv) > 2 else None)
        for n, e in m["items"].items():
            print(f"{INFO[n]['zh']:5s} xy ({e['xyz'][0]:+.3f}, {e['xyz'][1]:+.3f}) 顶 {e.get('z_top')} 宽 {e['width']:.3f} 视角 {len(e['views'])} 残差 {e['residual_m'] * 1000:.0f} mm"
                  + (f"  在{INFO[e['inside']]['zh']}里" if e.get("inside") else ""))
        print("没找到:", [INFO[n]["zh"] for n in m["missing"]])
    else:
        raise SystemExit(__doc__)
