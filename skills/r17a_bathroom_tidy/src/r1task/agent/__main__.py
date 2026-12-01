"""python -m r1task.agent <命令>

    run   [--backend claude|deepseek] [--reason rule|llm] [物品…]   跑一轮 LangGraph 业务工作流（动真机）
    tune  "一句话"  [--backend …]                                  让模型提工作流改动（只出提案）
    tune  --apply                                                   采用最近的提案
    mcp   [--http 端口]                                              把机器人工具以 MCP 暴露给 DSH
    graph                                                           打印 LangGraph 图（mermaid）
"""
from __future__ import annotations

import argparse
import json
import sys


def main() -> None:
    ap = argparse.ArgumentParser(prog="python -m r1task.agent")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("items", nargs="*")
    r.add_argument("--backend", choices=("claude", "deepseek"))
    r.add_argument("--reason", choices=("rule", "llm"))
    t = sub.add_parser("tune")
    t.add_argument("instruction", nargs="?")
    t.add_argument("--apply", action="store_true")
    t.add_argument("--backend", choices=("claude", "deepseek"), default="claude")
    m = sub.add_parser("mcp")
    m.add_argument("--http", type=int)
    sub.add_parser("graph")
    a = ap.parse_args()
    if a.cmd == "run":
        from .graph import run
        print(json.dumps(run(a.items or None, a.backend, a.reason), ensure_ascii=False, default=str, indent=1))
    elif a.cmd == "tune":
        from . import tune
        out = tune.apply() if a.apply else tune.propose(a.instruction or sys.exit("要一句话指令"), a.backend)
        print(json.dumps(out, ensure_ascii=False, indent=1))
    elif a.cmd == "mcp":
        from .mcp_server import main as serve
        serve(a.http)
    elif a.cmd == "graph":
        from .graph import mermaid
        print(mermaid())


if __name__ == "__main__":
    main()
