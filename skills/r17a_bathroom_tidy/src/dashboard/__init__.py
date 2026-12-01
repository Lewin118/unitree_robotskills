"""看板：HTTP 服务和页面（server.py、web/）、相机发布（cam_pub.py）、录制（recorder.py）、示教控制（teach_ctl.py）。"""
from __future__ import annotations

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def child_env() -> dict:
    """看板起的子进程（任务、示教、导出）用的环境：保证 src/ 在 PYTHONPATH 里，看板不是从 scripts/ 起的时候也一样。"""
    env = dict(os.environ)
    src = str(ROOT / "src")
    if src not in env.get("PYTHONPATH", "").split(os.pathsep):
        env["PYTHONPATH"] = src + (os.pathsep + env["PYTHONPATH"] if env.get("PYTHONPATH") else "")
    return env
