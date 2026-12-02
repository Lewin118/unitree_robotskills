"""现场和道具的几何：台面高度、墙、物品后面的挡块、扫描位姿、杯子和物品的尺寸、给多模态模型的描述。

都在 config/scene.json 里（base_link 坐标，米 / 弧度），换台面、换杯子、换道具改那份文件，不用改代码。
环境变量 R1_SCENE 可以指到另一份。各模块在导入时从这里取值（views.TABLE_Z、skills.WALL_*、belief.CUP_GEOM …）。

    scripts/py -m r1task.real.scene        # 校验并打印摘要
"""
from __future__ import annotations

import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
PATH = Path(os.environ.get("R1_SCENE") or ROOT / "config" / "scene.json")
#: 流程代码里按名字写了处理方式的物品和杯子（见 docs/development.md「加一个新场景」）
ITEMS = ("toothpaste", "brush_black", "brush_cream", "cleanser", "handwash")
CUPS = ("cup_pink", "cup_green")


def validate(s: dict) -> list[str]:
    """返回问题清单（空 = 合法）。只查结构和明显不可能的数，量得准不准查不了。"""
    bad = []

    def num(path: str, lo: float, hi: float) -> None:
        v = s
        try:
            for k in path.split("."):
                v = v[k]
        except (KeyError, TypeError):
            bad.append(f"缺 {path}")
            return
        if not isinstance(v, (int, float)) or isinstance(v, bool) or not lo <= v <= hi:
            bad.append(f"{path} = {v!r}，应在 {lo} ~ {hi}")

    num("table_z", -0.2, 0.2)
    num("walls.y_min", -2.0, 0.0)
    num("walls.x_min", -2.0, 0.0)
    for i, b in enumerate(s.get("blocks", [])):
        if len(b.get("normal", ())) != 2 or not all(isinstance(b.get(k), (int, float)) for k in ("offset", "height")):
            bad.append(f"blocks[{i}] 要有 normal [nx, ny]、offset、height")
    for k in ("sweep", "near"):
        poses = s.get("scan", {}).get(k)
        if not poses or any(len(q) != 7 for q in poses):
            bad.append(f"scan.{k} 要是若干个七关节位姿")
    for c in CUPS:
        for k, lo, hi in (("r_top", 0.02, 0.08), ("r_base", 0.01, 0.08), ("rim_z", 0.03, 0.2), ("r_top_avoid", 0.02, 0.08), ("base_r", 0.01, 0.08)):
            num(f"cups.{c}.{k}", lo, hi)
    for n in (*ITEMS, *CUPS):
        group = "cups" if n in CUPS else "items"
        if not str(s.get(group, {}).get(n, {}).get("description", "")).strip():
            bad.append(f"{group}.{n}.description 不能为空（给多模态模型认东西用）")
        for k in ("h", "w", "t"):
            num(f"{group}.{n}.{k}", 0.005, 0.4)
    for n, c in s.get("align_to", {}).items():
        if n not in ITEMS or c not in CUPS:
            bad.append(f"align_to：{n} → {c} 里有不认识的名字")
    return bad


def load(path: Path | None = None) -> dict:
    s = json.loads(Path(path or PATH).read_text(encoding="utf-8"))
    bad = validate(s)
    if bad:
        raise SystemExit(f"{path or PATH} 不合法：\n  - " + "\n  - ".join(bad))
    return s


SCENE = load()

if __name__ == "__main__":
    print(f"{PATH}：合法")
    print(f"  台面 z {SCENE['table_z']}，墙 y ≥ {SCENE['walls']['y_min']} / x ≥ {SCENE['walls']['x_min']}，挡块 {len(SCENE['blocks'])} 个，"
          f"扫描位 {len(SCENE['scan']['sweep'])} + {len(SCENE['scan']['near'])}")
    for c in CUPS:
        print(f"  {c}: 杯口半径 {SCENE['cups'][c]['r_top']}，杯口高 {SCENE['cups'][c]['rim_z']}")
