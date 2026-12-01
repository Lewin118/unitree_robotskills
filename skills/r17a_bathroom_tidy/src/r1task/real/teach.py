"""手把手示教并录制：机械臂进入「推着走、松手停」模式，录关节角 / 夹爪 / 腕部相机画面。

    scripts/teach.sh <名字>          # 在你自己的终端里跑（要读键盘）

键：空格 = 夹爪 合 / 开；1 / 2 / 3 = 夹力 轻 0.3 / 中 0.5 / 重 0.8；k = 打一个关键点（「到这一步了」）；q 或回车 = 结束。
录到 state/demo/<名字>/：traj.jsonl（20 Hz：t、q、tau、夹口、事件）、frames/*.jpg（5 Hz，腕部相机）、meta.json。
结束后机械臂锁在最后的位置，不会自己回去。
"""
from __future__ import annotations

import json
import select
import sys
import termios
import time
import tty
from pathlib import Path

import numpy as np

from dashboard.frame_io import read_frame

from .link import FRAME, GRIP_CLOSED, GRIP_KP, GRIP_MAX_GAP, GRIP_OPEN, RealArm

FORCES = {"1": 0.3, "2": 0.5, "3": 0.8}


def record(name: str, band: float = 0.04, kp: float = 40.0, max_s: float = 600.0, headless: bool = False) -> Path:
    out = Path("state/demo") / name
    (out / "frames").mkdir(parents=True, exist_ok=True)
    arm = RealArm()
    arm._send(f"k {60.0}")
    s0 = arm.state()
    print(f"温度 {s0['temp'].tolist()}  电压 {s0['volt'].min():.1f} V")
    arm._send(f"teach on {band} {kp}")
    closed, force, events, n_frames, last_frame = arm.gap < 0.02, 0.5, [], 0, 0.0
    print("示教开始：握住小臂 / 手腕推着走，松手它会停住。空格 夹爪，1/2/3 夹力，k 关键点，q 结束。")
    # headless（从看板上开的）：按键从 state/teach.ctl 里读，看板每按一下往里追加一个字符
    ctl = Path("state/teach.ctl")
    ctl_pos = ctl.stat().st_size if (headless and ctl.exists()) else 0
    fd = None if headless else sys.stdin.fileno()
    old = None if headless else termios.tcgetattr(fd)
    t0 = time.time()
    try:
        if not headless:
            tty.setcbreak(fd)
        with open(out / "traj.jsonl", "w") as f:
            while time.time() - t0 < max_s:
                tick = time.time()
                d = arm.raw_state()
                j = d["joints"]
                q = np.array([x["q"] for x in j])
                if any(x["mode"] != 1 or int(str(x["err"]), 0) for x in j):
                    print("\n有关节退出 FOC / 报故障，停止录制")
                    break
                arm._send("tq " + " ".join(f"{v:.3f}" for v in arm.gravity.torque(q)))
                g = d.get("gripper", {})
                row = {"t": round(tick - t0, 3), "q": q.round(4).tolist(), "tau": [round(x["tau"], 2) for x in j],
                       "grip_q": g.get("q"), "gap": None if "q" not in g else round((g["q"] - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED) * GRIP_MAX_GAP, 4),
                       "grip_tau": g.get("tau"), "closed_cmd": closed, "temp": max(x.get("temp", 0) for x in j)}
                ev = None
                c = ""
                if headless:
                    try:
                        data = ctl.read_text()
                        c, ctl_pos = (data[ctl_pos], ctl_pos + 1) if len(data) > ctl_pos else ("", ctl_pos)
                    except OSError:
                        pass
                elif select.select([sys.stdin], [], [], 0)[0]:
                    c = sys.stdin.read(1)
                if c:
                    if c in ("q", "\n", "\r"):
                        break
                    if c == " ":
                        closed = not closed
                        tgt = (GRIP_CLOSED - 0.5) if closed else GRIP_OPEN - 0.25
                        for line in (f"gk {GRIP_KP} 0.05", f"gl {force / GRIP_KP:.4f}", "gv 3.0", f"g {tgt:.3f}"):
                            arm._send(line)
                        ev = "close" if closed else "open"
                    elif c in FORCES:
                        force = FORCES[c]
                        if closed:
                            arm._send(f"gl {force / GRIP_KP:.4f}")
                        ev = f"force {force}"
                    elif c == "k":
                        ev = "key"
                if ev:
                    row["event"] = ev
                    events.append((row["t"], ev))
                    print(f"\r[{row['t']:6.1f}s] {ev}                    ")
                if tick - last_frame > 0.2:
                    data = read_frame(FRAME)
                    if data:
                        (out / "frames" / f"{n_frames:05d}.jpg").write_bytes(data)
                        row["frame"] = n_frames
                        n_frames += 1
                        last_frame = tick
                f.write(json.dumps(row) + "\n")
                if not headless:
                    print(f"\r{row['t']:6.1f}s  夹口 {1000 * (row['gap'] or 0):3.0f} mm  最高 {row['temp']}°C  ", end="", flush=True)
                if row["temp"] >= 68:
                    print("\n电机太热了（≥ 68°C），先停")
                    break
                time.sleep(max(0.0, 0.05 - (time.time() - tick)))
    finally:
        if not headless:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        arm._send("teach off")
    (out / "meta.json").write_text(json.dumps({"name": name, "t": time.strftime("%F %T"), "seconds": round(time.time() - t0, 1),
                                               "frames": n_frames, "events": events, "band": band, "kp": kp}, ensure_ascii=False, indent=1))
    print(f"\n录完：{out}（{time.time() - t0:.0f} s，{n_frames} 帧，事件 {len(events)} 个）。机械臂锁在当前位置。")
    return out


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    record(args[0] if args else time.strftime("demo_%H%M%S"), headless="--headless" in sys.argv)
