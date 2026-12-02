"""从看板上开 / 关示教：起控制端、起示教进程（headless）、转发按键、收回断力。看板自己仍然不碰串口。"""
from __future__ import annotations

import os
import subprocess
import sys
import threading
import time
from pathlib import Path

from . import child_env

ROOT = Path(__file__).resolve().parents[2]
PY = os.environ.get("R1_PY") or sys.executable
CTL = ROOT / "state" / "teach.ctl"
LOG = ROOT / "state" / "teach.log"


class Teach:
    def __init__(self):
        self.proc: subprocess.Popen | None = None
        self.busy = ""              # 正在做的慢动作（起控制端 / 收回）
        self.msg = ""

    def _arm_running(self) -> bool:
        return subprocess.run(["pgrep", "-x", "slow_move"], capture_output=True).returncode == 0

    @property
    def active(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def status(self) -> dict:
        tail = ""
        try:
            tail = LOG.read_text(encoding="utf-8", errors="replace").strip().splitlines()[-1][-120:]
        except (OSError, IndexError):
            pass
        return {"active": self.active, "arm": self._arm_running(), "busy": self.busy, "msg": self.msg, "log": tail}

    def start(self, name: str) -> dict:
        if self.active or self.busy:
            return self.status()

        def work():
            self.busy = "正在给机械臂上电（约 12 秒）"
            try:
                if not self._arm_running():
                    subprocess.run([str(ROOT / "scripts" / "start_arm.sh")], cwd=ROOT, capture_output=True, timeout=30)
                    time.sleep(13)
                CTL.write_text("")
                self.proc = subprocess.Popen([PY, "-u", "-m", "r1task.real.teach", name or "web", "--headless"], cwd=ROOT, env=child_env(),
                                             stdout=open(LOG, "w"), stderr=subprocess.STDOUT, start_new_session=True)
                self.msg = "示教中：推着走，松手停"
            except Exception as e:      # 起不来要让页面看到原因
                self.msg = f"示教没起来：{e}"
            finally:
                self.busy = ""

        threading.Thread(target=work, daemon=True).start()
        return self.status()

    def key(self, k: str) -> dict:
        if self.active and k in (" ", "1", "2", "3", "k", "q"):
            with open(CTL, "a") as f:
                f.write(k)
            if k == "q":
                self.msg = "示教结束，机械臂锁在当前位置"
        return self.status()

    def home(self) -> dict:
        if self.busy:
            return self.status()

        def work():
            self.busy = "正在收回折叠位并断力"
            try:
                if self.active:
                    self.key("q")
                    self.proc.wait(timeout=5)
                r = subprocess.run([str(ROOT / "scripts" / "teach.sh"), "--home"], cwd=ROOT, capture_output=True, text=True, timeout=120)
                self.msg = "已收回并断力" if r.returncode == 0 else f"收回失败：{(r.stdout + r.stderr).strip()[-160:]}"
            except Exception as e:
                self.msg = f"收回失败：{e}"
            finally:
                self.busy = ""

        threading.Thread(target=work, daemon=True).start()
        return self.status()
