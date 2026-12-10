"""工作流定义：config/workflow.json。看板上能看、能改；tidy_run 每轮开始时读它。

改参数不用动代码：顺序（order）、每件物品的参数（items；用哪个技能由记忆地图里它在不在杯里 + hang / upright 决定）、重试 / 歇机等全局设置（settings）。
每次保存都把旧版本留在 state/workflow_history/，改坏了能找回来。
"""
from __future__ import annotations

import json
import os
import shutil
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PATH = Path(os.environ.get("R1_WORKFLOW") or ROOT / "config" / "workflow.json")   # R1_WORKFLOW：多场地切换用（scripts/site.py）
HISTORY = ROOT / "state" / "workflow_history"
SKILLS = ("into_cup", "stand_up+move_standing")
#: 每件物品的可选参数的安全范围（含义见 docs/skills.zh.md）：(键, 下限, 上限, 为什么)
RANGES = (
    ("hang", 0.0, 1.0, "0 = 夹死，1 = 在指间垂着"),
    ("hang_force", 0.1, 0.6, "转竖后放松到的夹力；再小会掉"),
    ("right_force", 0.08, 0.6, "转正时的夹力"),
    ("payload", 0.0, 0.5, "手里东西的重量 kg，重力补偿用"),
    ("stand_len", 0.05, 0.25, "夹点以下的长度 m；写小了会把东西往台面里压"),
    ("lead", -0.05, 0.05, "落点前后补偿 m"),
    ("side", -0.05, 0.05, "落点侧向补偿 m"),
    ("lower", 0.0, 0.03, "比按长度算的再低多少松手 m"),
    ("aim_out", -0.02, 0.02, "夹点对准杯心外侧多少 m；杯口半径只有 3.4~4.2 cm"),
)


def load() -> dict:
    return json.loads(PATH.read_text(encoding="utf-8"))


def validate(wf: dict) -> list[str]:
    """返回问题列表（空 = 可以用）。"""
    bad = []
    for k in ("order", "items", "settings"):
        if k not in wf:
            bad.append(f"缺少 {k}")
    if bad:
        return bad
    for n in wf["order"]:
        it = wf["items"].get(n)
        if it is None:
            bad.append(f"order 里的 {n} 在 items 里没有定义")
            continue
        if it.get("skill") not in SKILLS:
            bad.append(f"{n}.skill 必须是 {SKILLS} 之一")
        f = it.get("force", 0.5)
        if not (0.2 <= f <= 0.9):
            bad.append(f"{n}.force={f} 超出安全范围 0.2~0.9（1.2 捏坏过软管）")
        if not (0.008 <= it.get("grasp_z", 0.019) <= 0.04):
            bad.append(f"{n}.grasp_z 超出 0.008~0.04")
        if not it.get("from_top"):
            bad.append(f"{n}.from_top 不能为空")
        for key, lo, hi, why in RANGES:
            if key in it and not (isinstance(it[key], (int, float)) and lo <= it[key] <= hi):
                bad.append(f"{n}.{key}={it[key]} 超出 {lo}~{hi}（{why}）")
    s = wf["settings"]
    if not (40 <= s.get("rest_temp_c", 52) <= 65):
        bad.append("settings.rest_temp_c 要在 40~65（72°C 机械臂会拒动）")
    if not (0 <= s.get("retries", 1) <= 3):
        bad.append("settings.retries 要在 0~3")
    if not (0.1 <= s.get("speed", 0.25) <= 0.4):
        bad.append("settings.speed 要在 0.1~0.4 rad/s")
    ag = s.get("agent", {})
    if ag.get("backend", "claude") not in ("claude", "deepseek"):
        bad.append("settings.agent.backend 只能是 claude 或 deepseek")
    if ag.get("reason", "rule") not in ("rule", "llm"):
        bad.append("settings.agent.reason 只能是 rule 或 llm")
    if s.get("segment", "sam3") not in ("vlm", "sam3"):
        bad.append("settings.segment 只能是 vlm（大模型直接指）或 sam3（分割模型）")
    if s.get("perception", "wrist") not in ("wrist", "scene"):
        bad.append("settings.perception 只能是 wrist（只用腕部相机）或 scene（第三视角）")
    if s.get("verify", "geometry") not in ("geometry", "llm"):
        bad.append("settings.verify 只能是 geometry 或 llm")
    if not (0.5 <= s.get("judge_conf", 0.7) <= 0.99):
        bad.append("settings.judge_conf 要在 0.5~0.99")
    if not (0 <= s.get("judge_ask", 120) <= 600):
        bad.append("settings.judge_ask 要在 0~600 秒（等的时候机械臂一直出力）")
    return bad


def save(wf: dict, who: str = "web") -> dict:
    bad = validate(wf)
    if bad:
        return {"ok": False, "errors": bad}
    HISTORY.mkdir(parents=True, exist_ok=True)
    if PATH.is_file():
        shutil.copy(PATH, HISTORY / f"workflow_{time.strftime('%m%d_%H%M%S')}.json")
    wf["version"] = int(wf.get("version", 0)) + 1
    wf["edited"] = {"t": time.strftime("%F %T"), "by": who}
    PATH.write_text(json.dumps(wf, ensure_ascii=False, indent=1), encoding="utf-8")
    return {"ok": True, "version": wf["version"]}


def stats() -> dict:
    """每件物品累计的成功 / 尝试次数（state/tidy/log.jsonl），给看板和调参用。"""
    out = {}
    p = ROOT / "state" / "tidy" / "log.jsonl"
    if not p.is_file():
        return out
    seen = set()
    for line in p.read_text(encoding="utf-8").splitlines():
        try:
            r = json.loads(line)
        except json.JSONDecodeError:
            continue
        key = (r.get("t"), r.get("item"), r.get("attempt"))
        if key in seen or "item" not in r:
            continue
        seen.add(key)
        s = out.setdefault(r["item"], {"ok": 0, "n": 0, "last_why": ""})
        s["n"] += 1
        s["ok"] += bool(r.get("ok"))
        if not r.get("ok"):
            s["last_why"] = str(r.get("why", ""))[:80]
    return out
