"""世界模型：把「记得的摆放」「现在看到的」「打算怎么做」合成一个文件 state/world.json，看板据此画记忆地图和三维场景。

    python -m r1task.real.world state/scan/s5          # 从一次扫描重建并发布
    from r1task.real.world import World; w = World.load(); w.plan = [...]; w.publish()

看到的每件物品带「怎么得出来的」（source）和把握（conf）：
  几何 = SAM3 掩码按颜色认出是哪件 → 投到台面 / 多视角求交；判断 = agent 看图下的结论（写在 state/world_notes.json，优先）。
坐标都是 base_link：x 朝后（物品在 -x）、y 朝右、z 朝上，单位 m。
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

from .items import INFO, PROMPTS
from .views import TABLE_Z

ROOT = Path(__file__).resolve().parents[3]
WORLD = ROOT / "state" / "world.json"
NOTES = ROOT / "state" / "world_notes.json"
#: 记忆地图：每件东西的原位、谁插在谁里面。每个场地自己生成，不随仓库带（格式见 docs/examples/stage1.example.json）
MEMORY = Path(os.environ.get("R1_MEMORY") or ROOT / "state" / "memory" / "stage1.json")   # R1_MEMORY：多场地切换用（scripts/site.py）
NO_MEMORY = (f"还没有记忆地图 {MEMORY.relative_to(ROOT) if MEMORY.is_relative_to(ROOT) else MEMORY}：先把物品摆到原位，跑 scripts/py -m r1task.real.pipeline remember 扫描建图"
             "（需要 SAM3），或照 docs/examples/stage1.example.json 手写（见 docs/new-site.zh.md）")


def read_memory() -> dict:
    """读记忆地图；还没生成时报清楚怎么生成。"""
    if not MEMORY.is_file():
        raise FileNotFoundError(NO_MEMORY)
    return json.loads(MEMORY.read_text())

#: 找躺着的物品时额外用的提示词，和「这个掩码是不是它」的颜色 / 形状判据
EXTRA_PROMPTS = {"brush_black": ("black toothbrush", "black stick"), "brush_cream": ("beige toothbrush", "toothbrush"),
                 "toothpaste": ("toothpaste tube", "white tube"), "cleanser": ("facial cleanser tube", "white and blue tube"),
                 "handwash": ("white soap bottle", "hand soap pump bottle"), "cup_green": ("green cup",), "cup_pink": ("pink cup",)}


def _is(name: str, r: dict, img_mask_class) -> bool:
    c, L, W = r["col"], r["length"], r["width"]
    if name in ("handwash", "toothpaste", "cleanser"):
        return img_mask_class == name
    if name == "cup_green":
        return c["green"] > 0.5 and c["cyan"] > 0.5
    if name == "cup_pink":
        return c["pink"] > 0.5
    if name == "brush_black":
        return c["dark"] > 0.35 and W < 0.035 and L > 0.06
    if name == "brush_cream":
        return W < 0.035 and L > 0.05 and c["dark"] < 0.2 and c["white"] < 0.5 and c["green"] < 0.3 and c["pink"] < 0.9
    return False


def estimate(folder) -> dict:
    """一次近场扫描 → 每件物品在台面上的位置 / 朝向 / 长宽（按躺着算）+ 多视角质心高度。"""
    import cv2

    from .calibrate import load_views
    from .camera import Camera, triangulate
    from .look import find_parts
    from .memory_map import classify_white
    views = load_views(folder)
    cam = Camera.load()
    by = {v["name"]: v for v in views}
    prompts = sorted({p for n in INFO for p in (*PROMPTS[n], *EXTRA_PROMPTS[n])})
    parts = find_parts(None, prompts, TABLE_Z + 0.015, views=views)
    rgb = {v["name"]: cv2.cvtColor(v["img"], cv2.COLOR_BGR2RGB) for v in views}
    out = {}
    for name in INFO:
        mine = {}
        for r in parts:
            cls = classify_white(rgb[r["view"]], r["mask"]) if name in ("handwash", "toothpaste", "cleanser") else None
            if not _is(name, r, cls):
                continue
            if r["view"] not in mine or r["area"] > mine[r["view"]]["area"]:        # 同一视角取最完整的那块
                mine[r["view"]] = r
        if not mine:
            continue
        rs = list(mine.values())
        whole = [r for r in rs if r["border"] < 0.03] or rs
        xy = np.median([r["xy"] for r in whole], 0)
        m = np.mean([[math.cos(2 * math.radians(r["yaw_deg"])), math.sin(2 * math.radians(r["yaw_deg"]))] for r in whole], 0)
        e = {"xy": xy.round(4).tolist(), "yaw": round(0.5 * math.atan2(m[1], m[0]), 3), "yaw_agree": round(float(np.linalg.norm(m)), 2),
             "length": round(float(np.percentile([r["length"] for r in whole], 85)), 3),
             "width": round(float(np.median([r["width"] for r in whole])), 3), "views": len(rs),
             "score": round(float(np.mean([r["score"] for r in rs])), 2)}
        if len(rs) >= 2:
            o, d = [], []
            for r in rs:
                p, dirs = cam.rays(by[r["view"]]["p"], by[r["view"]]["R"], np.array([r["uv"]]))
                o.append(p)
                d.append(dirs[0])
            c, res = triangulate(o, d)
            e["centroid_z"] = round(float(c[2]), 3)
            e["tri_residual"] = round(res, 3)
        out[name] = e
    return out


def judge(name: str, e: dict) -> tuple[str, float, str]:
    """（姿态, 把握, 依据）—— 只凭几何。姿态：standing / lying / unknown。"""
    info = INFO[name]
    long_enough = e["length"] > 0.6 * info["h"]
    slim = e["width"] < 0.8 * e["length"]
    z = e.get("centroid_z")
    if name.startswith("cup"):
        # 杯子的高和口径差不多，俯视的轮廓分不出立 / 躺 / 倒扣：只能说「不确定」，留给看图判断
        return "unknown", 0.3, f"俯视轮廓 {e['length'] * 100:.0f}×{e['width'] * 100:.0f} cm，杯子的高和口径接近，几何上分不出立 / 躺 / 倒扣"
    if long_enough and slim:
        return "lying", 0.85, f"在台面上的投影长 {e['length'] * 100:.0f} cm（立着只会看到 {info['w'] * 100:.0f} cm 的顶面）"
    if z is not None and z - TABLE_Z > 0.5 * info["h"] * 0.8:
        return "standing", 0.6, f"多视角质心离台面 {100 * (z - TABLE_Z):.0f} cm"
    return "unknown", 0.3, f"投影 {e['length'] * 100:.0f}×{e['width'] * 100:.0f} cm，质心高 {z}"


def say(kind: str, text: str, stage: str | None = None, **detail) -> None:
    """往看板的「思考链路」写一条。kind：think 推理 / observe 看到的 / act 动作 / done / error / info；
    stage：explore 探索 → inspect 查看 → reason 推理 → execute 执行 → verify 确认。"""
    from dashboard.agent_log import emit
    emit(kind, text, stage=stage, detail=detail or None)


class World:
    def __init__(self):
        self.table_z = TABLE_Z
        self.memory, self.observed, self.plan, self.obstacles = {}, {}, [], []
        self.focus, self.scan, self.note, self.goal = None, None, "", ""
        self.relations, self.describe = {}, []

    # -- 组装 ----------------------------------------------------------------
    @classmethod
    def from_scan(cls, folder) -> "World":
        w = cls()
        w.scan = str(folder)
        w._load_memory()
        est = estimate(folder)
        for name, e in est.items():
            pose, conf, why = judge(name, e)
            w.observed[name] = {"zh": INFO[name]["zh"], "color": INFO[name]["color"], "pose": pose, "conf": conf,
                                "source": "几何（SAM3 掩码 + 颜色归类 + 投影到台面）", "why": why, **e,
                                "h": INFO[name]["h"], "w": INFO[name]["w"], "t": INFO[name]["t"], "head_dir": None}
        w.apply_notes()
        return w

    def apply_notes(self) -> None:
        """agent 看图下的结论盖在几何估计上（state/world_notes.json）。"""
        if not NOTES.is_file():
            return
        notes = json.loads(NOTES.read_text())
        for name, n in notes.get("items", {}).items():
            o = self.observed.setdefault(name, {"zh": INFO[name]["zh"], "color": INFO[name]["color"], "h": INFO[name]["h"],
                                                "w": INFO[name]["w"], "t": INFO[name]["t"], "views": 0})
            geo = {k: o.get(k) for k in ("pose", "why") if o.get(k)}
            o.update({k: v for k, v in n.items() if k != "say"})
            o["source"] = "判断（agent 看图）" + ("，位置用几何" if "xy" not in n and "xy" in o else "")
            o["why"] = n.get("say", "") + (f"｜几何原判：{geo.get('pose')}（{geo.get('why')}）" if geo.get("pose") and geo["pose"] != o.get("pose") else "")
        self.plan = notes.get("plan", self.plan)
        self.obstacles = notes.get("obstacles", self.obstacles)
        self.note = notes.get("note", self.note)

    # -- 读写 ----------------------------------------------------------------
    def to_dict(self) -> dict:
        items = {}
        for name in INFO:
            m, o = self.memory.get(name), self.observed.get(name)
            st = "missing"
            if o and m:
                d = float(np.hypot(o["xy"][0] - m["xy"][0], o["xy"][1] - m["xy"][1])) if "xy" in o else None
                if o.get("pose") in ("lying", "inverted"):
                    st = o["pose"]
                elif m.get("inside") and o.get("inside") != m["inside"]:
                    st = "out_of_cup"
                elif o.get("pose") == "unknown":
                    st = "unknown"
                elif d is not None and d > 0.03 and not m.get("inside"):
                    st = "moved"
                else:
                    st = "ok"
                items[name] = {"status": st, "dist": None if d is None else round(d, 3)}
            else:
                items[name] = {"status": st, "dist": None}
        return {"t": time.time(), "frame": "base_link：x 朝后（物品在 -x），y 朝右，z 朝上，米", "table_z": self.table_z,
                "zones": {"near": 0.20, "work": [0.25, 0.38], "reach": 0.42}, "scan": self.scan, "note": self.note, "goal": self.goal, "relations": self.relations, "describe": self.describe,
                "memory": self.memory, "observed": self.observed, "status": items, "plan": self.plan,
                "obstacles": self.obstacles, "focus": self.focus}

    def publish(self) -> dict:
        d = self.to_dict()
        WORLD.parent.mkdir(parents=True, exist_ok=True)
        with open(WORLD, "w", encoding="utf-8") as f:      # 直接写，不 rename（见 dashboard/frame_io.py）；读端解析失败就用上一份
            f.write(json.dumps(d, ensure_ascii=False, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)))
        return d

    def step(self, n: int, status: str, text: str = "", **detail) -> None:
        """改计划里第 n 步的状态（todo / doing / done / failed / blocked），发布，并往思考链路写一条。"""
        for p in self.plan:
            if p["step"] == n:
                p["status"] = status
                zh = INFO[p["item"]]["zh"]
                kind = {"doing": "act", "done": "done", "failed": "error"}.get(status, "info")
                say(kind, text or f"计划 {n}（{zh}）：{p['action']} → {status}", stage="verify" if status in ("done", "failed") else "execute", **detail)
        self.publish()

    def see(self, name: str, text: str, **fields) -> None:
        """更新一件物品现在的样子（看完一眼之后调），发布，并往思考链路写一条。"""
        o = self.observed.setdefault(name, {"zh": INFO[name]["zh"], "color": INFO[name]["color"], "h": INFO[name]["h"],
                                            "w": INFO[name]["w"], "t": INFO[name]["t"]})
        o.update(fields)
        o["why"] = text
        say("observe", f"{INFO[name]['zh']}：{text}", stage="verify", **{k: v for k, v in fields.items() if k in ("pose", "xy", "conf", "source")})
        self.publish()

    def _load_memory(self) -> None:
        """原位（记忆地图上的虚线圈）一律以 state/memory/stage1.json 为准。"""
        mem = read_memory()
        self.relations, self.describe = mem.get("relations", {}), mem.get("describe", [])
        self.memory = {}
        for name, m in mem["items"].items():
            self.memory[name] = {"zh": INFO[name]["zh"], "color": INFO[name]["color"], "xy": [round(v, 4) for v in (m.get("base_xy") or m["xyz"][:2])],
                                 "z_top": m.get("z_top"), "w": round(2 * m["base_r"], 3) if m.get("base_r") else INFO[name]["w"],
                                 "h": INFO[name]["h"], "inside": m.get("inside"), "note": mem.get("notes", {}).get(name, "")}

    @classmethod
    def load(cls) -> "World":
        w = cls()
        if WORLD.is_file():
            d = json.loads(WORLD.read_text())
            w.memory, w.observed, w.plan = d.get("memory", {}), d.get("observed", {}), d.get("plan", [])
            w.obstacles, w.focus, w.scan, w.note = d.get("obstacles", []), d.get("focus"), d.get("scan"), d.get("note", "")
            w.goal = d.get("goal", "")
            w.relations, w.describe = d.get("relations", {}), d.get("describe", [])
        # 原位每次都从 stage1.json 重读：以前只在重新扫描建图时读，11-25 绿杯和洗面奶对调、stage1.json 已改，
        # world.json 里却一直留着对调前的原位 —— 看板地图上米色牙刷 / 洗面奶的去向都指错了地方
        if w.memory and MEMORY.is_file():
            try:
                w._load_memory()
            except (OSError, KeyError, ValueError) as e:
                print(f"[world] 读原位失败，沿用 world.json 里的：{e}", flush=True)
        return w


if __name__ == "__main__":
    w = World.from_scan(sys.argv[1])
    d = w.publish()
    for name, o in d["observed"].items():
        print(f"{o['zh']:5s} {d['status'][name]['status']:10s} {o.get('pose', '?'):8s} xy {o.get('xy')} 朝向 {math.degrees(o.get('yaw', 0)):+.0f}° "
              f"长 {o.get('length')} 宽 {o.get('width')} 质心高 {o.get('centroid_z')} 视角 {o.get('views')} | {o['source']}：{o.get('why', '')[:60]}")
    print("没看到:", [INFO[n]["zh"] for n, s in d["status"].items() if s["status"] == "missing"])
