"""按最近一次扫描（state/tidy/look.json）干算一遍：每件东西现在能不能规划出整条路、卡在哪。不动机械臂。
   scripts/py scripts/offline/dry_plan.py"""
import json, collections, time, numpy as np
from r1task.real import tidy_run, skills, belief as B
from r1task.real.items import HANDLING, INFO
from r1task.real.motion import Planner
tidy_run.configure(); P = Planner()
d = json.load(open("state/tidy/look.json"))
track = json.load(open("state/memory/cup_track.json"))
cups = {c: np.array(track[c][-1]["xy"]) if c in track else np.array(e["xy"]) for c, e in d["cups"].items()}
CUP = {"toothpaste": "cup_pink", "brush_black": "cup_pink", "brush_cream": "cup_green"}
held = {}
for name in ("toothpaste", "brush_black", "brush_cream", "handwash", "cleanser"):
    it = d["items"].get(name); h = HANDLING[name]
    if it is None: print(name, "没看到"); continue
    if it["pose"] != "lying": print(name, it["pose"], it["xy"]); continue
    t0 = time.time()
    if name in CUP:
        cup = CUP[name]; c = cups[cup]
        it2 = tidy_run._fix_length(it, INFO[name]["h"]) if it.get("cut") else it
        cxy = c - c / np.linalg.norm(c) * 0.012 if held.get(cup) else c
        if h.get("aim_out"): cxy = cxy + cxy / np.linalg.norm(cxy) * float(h["aim_out"])
        avoid = tidy_run._avoid(d, held, name, {cup: c.tolist()})
        p = skills.plan_into_cup(P, it2["bottom"], it2["top"], INFO[name]["h"], cxy, 0.096, from_top=h["from_top"], grasp_z=h["grasp_z"], hang=float(h.get("hang", 1.0)), avoid=avoid)
        why = dict(collections.Counter(w.split("（")[0] for _, _, w in skills.WHY))
        print(name, "远端", np.round(it2["top"], 3), "近端", np.round(it2["bottom"], 3), "→", "无解 " + str(why) if p is None else f"夹点离端头 {p['d']} 俯 {p['pitch']} 进杯 {p['into_cup_m']} 斜 {p['end_tilt']}", f"{time.time() - t0:.1f}s")
        if p is None:
            to = tidy_run._stage_spot(P, it2, name, h, cxy, avoid, d); print("   搬到空位：", None if to is None else to.round(3).tolist())
        held[cup] = held.get(cup, 0) + 1
    else:
        home = d["home"][name]
        p = skills.plan_stand_at(P, it["bottom"], it["top"], h["stand_len"], home, from_top=h["from_top"], grasp_z=h["grasp_z"], plows=h.get("plows", (18, 22, 26, 30)), hang=float(h.get("hang", 0.0)), box=None)
        print(name, "头朝外", it.get("head_out"), "远端", np.round(it["top"], 3), "→ 原位", np.round(home, 3), "无解" if p is None else f"斜 {p['tilt']}° arc_ok {p['arc_ok']}", f"{time.time() - t0:.1f}s")
