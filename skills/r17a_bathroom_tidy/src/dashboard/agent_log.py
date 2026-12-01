"""Agent 事件写入器：给看板的「思考链路」面板喂事件。

workflow / planner 里在想事情、下动作的时候调这里，页面就会实时显示。

    from dashboard.agent_log import emit
    emit("think", "先扫一遍台面，看有什么", stage="explore")
    emit("act", "把牙刷放进托盘", stage="execute", detail={"item": "toothbrush", "target": [0.3, -0.1]})

命令行也能写（方便 shell / 别的进程）：
    python -m dashboard.agent_log think "在找洗手液" --stage inspect
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

LOG_PATH = Path(__file__).resolve().parents[2] / "logs" / "agent.jsonl"

#: 页面上阶段条的顺序，和 app.js 的 flowSteps 一致
STAGES = ["explore", "inspect", "reason", "execute", "verify"]


def emit(kind: str, text: str = "", stage: str | None = None,
         detail: dict | None = None, path: Path | None = None) -> None:
    """追加一条事件。kind: think / act / observe / stage / done / error / info。"""
    p = path or LOG_PATH
    p.parent.mkdir(parents=True, exist_ok=True)
    ev = {"t": time.time(), "kind": kind, "text": text}
    if stage:
        ev["stage"] = stage
    if detail:
        ev["detail"] = detail
    with p.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(ev, ensure_ascii=False) + "\n")


def reset(path: Path | None = None) -> None:
    """清空事件文件（一次执行开始时调用）。"""
    (path or LOG_PATH).write_text("", encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description="写入一条 agent 事件")
    ap.add_argument("kind", help="think / act / observe / stage / done / error / info")
    ap.add_argument("text", nargs="?", default="")
    ap.add_argument("--stage", default=None, choices=STAGES + [None])
    ap.add_argument("--detail", default=None, help="JSON 字符串")
    ap.add_argument("--reset", action="store_true", help="先清空")
    args = ap.parse_args()

    if args.reset:
        reset()
    detail = json.loads(args.detail) if args.detail else None
    emit(args.kind, args.text, stage=args.stage, detail=detail)
    print(f"已写入 {LOG_PATH}")


if __name__ == "__main__":
    main()
