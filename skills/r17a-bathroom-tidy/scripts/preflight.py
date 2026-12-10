"""Pre-run check for the R1-7a bathroom counter tidy skill. Read-only: it moves nothing and never opens the serial port.

    scripts/py scripts/preflight.py            # environment, files, devices, services, arm state
    scripts/py scripts/preflight.py --model    # also one small real call through the perception code path

Each line is ok / WARN / FAIL. FAIL means a run will not work; WARN means it will work with a limitation.
Exit code 1 if anything FAILs.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
OK, WARN, FAIL = "ok", "WARN", "FAIL"
KEYS = ("ANTHROPIC_API_KEY", "ANTHROPIC_AUTH_TOKEN")


def _pids(pattern: str, exact: bool = False) -> list[int]:
    r = subprocess.run(["pgrep", "-x" if exact else "-f", pattern], capture_output=True, text=True)
    return [int(p) for p in r.stdout.split() if int(p) != os.getpid()]


def _age(path: Path) -> float | None:
    try:
        return time.time() - path.stat().st_mtime
    except OSError:
        return None


def packages() -> list[tuple]:
    rows = []
    for mod, need, why in (("numpy", FAIL, ""), ("scipy", FAIL, ""), ("cv2", FAIL, "opencv-python-headless"),
                           ("anthropic", FAIL, "perception and verification"), ("langgraph", FAIL, "the run graph"),
                           ("langchain_core", FAIL, "the run graph"), ("langchain_anthropic", WARN, "tune and settings.agent.reason = llm"),
                           ("langchain_openai", WARN, "only for settings.agent.backend = deepseek"), ("mcp", WARN, "only for the MCP server"),
                           ("PIL", WARN, "captions in exported videos")):
        if importlib.util.find_spec(mod) is None:
            rows.append((need, f"python package {mod}", f"missing ({why or 'required'}): pip install -r requirements.txt"))
    return rows or [(OK, "python packages", f"all present ({sys.version.split()[0]}, {sys.executable})")]


def files() -> list[tuple]:
    rows = []
    need = ["config/workflow.json", "config/scene.json", "config/wrist_camera.json", "config/wrist_fingers_open.png",
            "assets/r1_7a_dex1/r1_7a_dex1.urdf"]
    missing = [f for f in need if not (ROOT / f).is_file()]
    rows.append((FAIL, "shipped data", "missing: " + ", ".join(missing)) if missing else (OK, "shipped data", "workflow, calibration, URDF"))
    mem = Path(os.environ.get("R1_MEMORY") or ROOT / "state/memory/stage1.json")
    rows.append((OK, "memory map", str(mem.relative_to(ROOT)) if mem.is_relative_to(ROOT) else str(mem)) if mem.is_file() else
                (FAIL, "memory map", f"not built yet ({mem if not mem.is_relative_to(ROOT) else mem.relative_to(ROOT)}): lay the items out at their home positions, then scripts/py -m r1task.real.pipeline remember "
                                     "(or write it by hand from docs/examples/stage1.example.json), see docs/new-site.md"))
    try:
        from r1task.real import workflow
        bad = workflow.validate(workflow.load())
        rows.append((FAIL, "workflow", "; ".join(bad)) if bad else (OK, "workflow", "config/workflow.json is valid"))
    except Exception as e:                                      # noqa: BLE001  (report, do not crash the check)
        rows.append((FAIL, "workflow", f"cannot be loaded: {e}"))
    return rows


def controller() -> list[tuple]:
    rows = []
    exe = Path(os.environ.get("R1_SDK_DIR") or ROOT / "r1-7a_sdk") / "bin" / "slow_move"
    if not (exe.is_file() and os.access(exe, os.X_OK)):
        rows.append((FAIL, "controller", f"no {exe}: clone r1-7a_sdk, apply patches/r1-7a_sdk.patch, build (docs/development.md)"))
    elif "夹爪零位偏移".encode() not in exe.read_bytes():
        rows.append((FAIL, "controller", f"{exe} was built without the gripper zero-offset command: re-apply the patch and rebuild"))
    else:
        rows.append((OK, "controller", str(exe)))
    port = os.environ.get("R1_ARM_PORT") or ("/dev/r1arm" if os.path.exists("/dev/r1arm") else "/dev/ttyUSB0")
    if not os.path.exists(port):
        rows.append((FAIL, "arm serial port", f"{port} does not exist: is the arm's USB adapter plugged in? (set R1_ARM_PORT)"))
    elif not os.access(port, os.R_OK | os.W_OK):
        rows.append((FAIL, "arm serial port", f"no read/write permission on {port}: add yourself to the dialout group, then log in again"))
    else:
        rows.append((OK, "arm serial port", port))
    return rows


def cameras() -> list[tuple]:
    rows = []
    if not shutil.which("ffmpeg"):
        rows.append((FAIL, "ffmpeg", "not on PATH: the camera publishers need it"))
    dev = os.environ.get("R1_WRIST_CAM") or "/dev/v4l/by-id/usb-JR0002_JR0002_JR0002-video-index0"
    age = _age(ROOT / "frames" / "wrist.jpg")
    if not os.path.exists(dev):
        rows.append((FAIL, "wrist camera", f"{dev} does not exist (set R1_WRIST_CAM)"))
    elif age is None or age > 2:
        rows.append((WARN, "wrist camera", "device present, but frames/wrist.jpg is not being updated: scripts/start_all.sh"))
    else:
        rows.append((OK, "wrist camera", f"frames/wrist.jpg updated {age:.1f} s ago"))
    live = [n for n in ("scene", "top") if (_age(ROOT / "frames" / f"{n}.jpg") or 99) < 2]
    rows.append((OK, "recording cameras", f"live: {', '.join(live) or 'none'} (optional; only the recording uses them)"))
    return rows


def dashboard() -> list[tuple]:
    port = os.environ.get("R1_PORT", "8099")
    try:
        urllib.request.urlopen(f"http://127.0.0.1:{port}/api/meta", timeout=2).read()
    except OSError:
        return [(WARN, "dashboard", f"not reachable on port {port}: scripts/start_all.sh (a run from the command line works without it, unrecorded)")]
    rows = [(OK, "dashboard", f"http://127.0.0.1:{port}/")]
    # A run started from the dashboard inherits the dashboard's environment, not this shell's.
    for pid in _pids(f"dashboard[.]server .*--port {port}"):
        try:
            if Path(f"/proc/{pid}/cwd").resolve() != ROOT:      # e.g. a second checkout of this skill on the same machine
                rows.append((FAIL, "dashboard directory", f"the dashboard on port {port} runs from {Path(f'/proc/{pid}/cwd').resolve()}, not from here: "
                                                          "runs started from it use that directory's code and state. Stop it, or set R1_PORT"))
                continue
            env = dict(kv.split("=", 1) for kv in Path(f"/proc/{pid}/environ").read_bytes().decode(errors="replace").split("\0") if "=" in kv)
        except OSError:
            continue
        if not any(env.get(k) for k in KEYS):
            rows.append((FAIL, "dashboard environment", "the dashboard process has no model credentials: runs started from it cannot see; restart it"))
        elif any(env.get(k, "") != os.environ.get(k, "") for k in (*KEYS, "ANTHROPIC_BASE_URL", "R1_VLM_MODEL", "R1_JUDGE_MODEL")):
            rows.append((WARN, "dashboard environment", "model settings of the dashboard process differ from this shell; runs started from it use its own"))
    return rows


def model(call: bool) -> list[tuple]:
    if not any(os.environ.get(k) for k in KEYS):
        return [(FAIL, "model credentials", "set ANTHROPIC_API_KEY, or ANTHROPIC_AUTH_TOKEN with ANTHROPIC_BASE_URL (.env.example)")]
    if not call:
        return [(OK, "model credentials", "set (not tested: add --model for one real call)")]
    try:
        import numpy as np

        from r1task.real import vlm
        schema = {"type": "object", "additionalProperties": False, "required": ["blank"], "properties": {"blank": {"type": "boolean"}}}
        out = vlm._ask(np.full((120, 160, 3), 255, np.uint8), "Is this image blank? Answer in the given format.", schema, "low", 40.0)
    except Exception as e:                                      # noqa: BLE001
        return [(FAIL, "model call", str(e)[:200])]
    if "error" in out:
        return [(FAIL, "model call", f"{vlm.MODEL}: {out['error'][:200]}")]
    return [(OK, "model call", f"{vlm.MODEL} answered through the perception code path in {out['secs']} s")]


def arm_state() -> list[tuple]:
    rows = []
    if _pids("r1task[.](agent run|core trial)"):
        rows.append((FAIL, "other task", "a run or a trial is already active; wait for it or stop it"))
    if not _pids("slow_move", exact=True):
        return rows + [(OK, "arm", "controller not running (torque off); a run starts it on demand")]
    try:
        d = json.loads((ROOT / "state" / "arm.json").read_text())
        temps = [j.get("temp", 0) for j in d["joints"]]
        bad = [i + 1 for i, j in enumerate(d["joints"]) if j["mode"] != 1 or j["timeout"] or int(str(j["err"]), 0)]
        g = d.get("gripper") or {}
    except (OSError, ValueError, KeyError) as e:
        return rows + [(WARN, "arm", f"controller is running but state/arm.json cannot be read ({e}): was it started from another directory?")]
    if time.time() - d.get("t", 0) > 1.5:
        rows.append((FAIL, "arm", "controller process exists but state/arm.json is stale"))
    elif bad:
        rows.append((FAIL, "arm", f"joints {bad} are not in FOC or report a fault: docs/hardware.md, fault recovery"))
    else:
        rows.append((FAIL if max(temps) >= 60 else OK, "arm", f"powered, hottest driver {max(temps)}°C" + (" (a run does not start at 60°C or above)" if max(temps) >= 60 else "")))
        rows.append((OK, "gripper", "homed" if g.get("zeroed") else "not homed yet (the run homes it: it opens fully, anything held drops)"))
    return rows


def host() -> list[tuple]:
    try:
        kb = int(next(ln for ln in Path("/proc/meminfo").read_text().splitlines() if ln.startswith("MemAvailable")).split()[1])
    except (OSError, StopIteration, ValueError):
        return []
    gb = kb / 1e6
    return [(WARN if gb < 10 else OK, "host memory", f"{gb:.0f} GB available" + (": a stalled control loop makes the arm lose torque" if gb < 10 else ""))]


def collect(call_model: bool = False) -> list[tuple]:
    rows = []
    for part in (packages, files, controller, cameras, dashboard, lambda: model(call_model), arm_state, host):
        rows += part()
    return rows


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--model", action="store_true", help="also make one small real model call through the perception code path")
    a = ap.parse_args()
    rows = collect(a.model)
    for status, name, detail in rows:
        print(f"{status:4s}  {name:22s} {detail}")
    fails = sum(s == FAIL for s, *_ in rows)
    print(f"\n{fails} FAIL, {sum(s == WARN for s, *_ in rows)} WARN" + ("" if fails else ": ready (the on-site checks in SKILL.md still apply)"))
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
