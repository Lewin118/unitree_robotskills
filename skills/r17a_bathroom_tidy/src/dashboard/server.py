"""R1-7a 机械臂看板服务端。

零第三方依赖（只用 stdlib）：起一个 HTTP 服务，把三路数据推给浏览器。

    GET /                    看板页面
    GET /api/meta            模式、URDF 链、串口、相机配置
    GET /api/state           SSE：关节状态（5 Hz）
    GET /api/agent           SSE：agent 思考链路（workflow 事件）
    GET /frames/<name>.jpg   相机画面（name = scene | wrist）
    GET /mesh/<file>         URDF 网格 STL

三种模式：
    real  真机：读控制端 slow_move 写出的状态文件 state/arm.json（不碰串口）；任务由页面上的按钮起子进程去做
    sim   仿真：读外部仿真的控制面（TCP JSON 行协议，默认 55610）/ ZMQ 相机。仿真环境不在本技能里
    twin  数字孪生：真机读 + 仿真读，并排对比偏差

用法：
    scripts/start_all.sh                                        # 真机：相机发布 + 看板（端口 R1_PORT，默认 8099）
    scripts/py -m dashboard.server --mode real --port 8099      # 只起看板
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import re
import sys
import threading
import time
import urllib.request
import xml.etree.ElementTree as ET
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from . import child_env
from . import recorder as rec_mod
from .frame_io import read_frame
from .teach_ctl import Teach

ROOT = Path(__file__).resolve().parents[2]
WEB = Path(__file__).resolve().parent / "web"
AGENT_PY = os.environ.get("R1_PY") or sys.executable     # 任务子进程用的解释器（scripts/env.sh 里定；默认和看板同一个）



def _agent_cli(*args: str, timeout: float = 150) -> dict:
    """在 agent 环境里跑一条 r1task.agent 命令，取它打印的 JSON。"""
    import subprocess
    r = subprocess.run([str(AGENT_PY), "-m", "r1task.agent", *args], cwd=ROOT, env=child_env(), capture_output=True, text=True, timeout=timeout)
    try:
        return json.loads(r.stdout)
    except json.JSONDecodeError:
        return {"ok": False, "errors": [(r.stderr or r.stdout).strip().splitlines()[-1] if (r.stderr or r.stdout).strip() else f"退出码 {r.returncode}"]}


def _agent_running() -> bool:
    import subprocess
    return subprocess.run(["pgrep", "-f", "r1task[.]agent run"], capture_output=True).returncode == 0
URDF_PATH = ROOT / "assets" / "r1_7a_dex1" / "r1_7a_dex1.urdf"
MESH_DIR = ROOT / "assets" / "r1_7a_dex1" / "meshes"

#: 机器人 link 树里可动的关节，顺序与 SDK / URDF 一致
JOINT_ORDER = ["J1", "J2", "J3", "J4", "J5", "J6", "J7"]


# ---------------------------------------------------------------------------
# URDF：解析成前端能直接搭场景的链
# ---------------------------------------------------------------------------

def _floats(text: str | None, default=(0.0, 0.0, 0.0)) -> tuple:
    if not text:
        return default
    return tuple(float(x) for x in text.split())


def load_layout() -> dict:
    """台面几何：优先读仿真仓的 vanity_r1_layout.py（唯一真源），回落到 config/base.yaml。"""
    base = {"top_z": 0.80, "arm_base_z": 0.826, "wall_face_x": -0.62,
            "front_x": 0.112, "end_y": -0.42, "far_y": 0.80,
            "basin_xy": [-0.29, 0.43], "basin_size": [0.26, 0.34],
            "faucet_xy": [-0.455, 0.43]}

    # 1) 仿真仓的布局定义
    try:
        import yaml
        cfg = yaml.safe_load((ROOT / "config" / "base.yaml").read_text(encoding="utf-8")) or {}
        sim_root = os.environ.get("R1_SIM_ROOT") or (cfg.get("sim_root") or "")
        layout_py = Path(os.path.expanduser(sim_root)) / "tasks" / "common_scene" / "vanity_r1_layout.py" if sim_root else None
    except (OSError, ImportError):
        layout_py = None

    if layout_py and layout_py.is_file():
        try:
            import importlib.util
            spec = importlib.util.spec_from_file_location("_vanity_r1_layout", layout_py)
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return {
                "top_z": float(mod.TOP_Z),
                "arm_base_z": float(mod.ARM_BASE_Z),
                "wall_face_x": float(mod.WALL_FACE_X),
                "front_x": float(mod.FRONT_X),
                "end_y": float(mod.END_Y),
                "far_y": float(mod.FAR_Y),
                "basin_xy": list(mod.BASIN_XY),
                "basin_size": list(mod.BASIN_SIZE),
                "faucet_xy": list(mod.FAUCET_XY),
                "source": "sim:layout",
            }
        except Exception:
            pass

    # 2) 回落：config/base.yaml
    try:
        import yaml
        cfg = yaml.safe_load((ROOT / "config" / "base.yaml").read_text(encoding="utf-8")) or {}
        lay = cfg.get("layout") or {}
        base.update({
            "top_z": float(lay.get("top_z", base["top_z"])),
            "arm_base_z": float(lay.get("arm_base_z", base["arm_base_z"])),
            "wall_face_x": float(lay.get("wall_face_x", base["wall_face_x"])),
        })
        base["source"] = "config/base.yaml"
    except (OSError, ImportError, ValueError, AttributeError):
        base["source"] = "default"
    return base


def load_urdf() -> dict:
    """URDF -> {links, joints, tree}，供 three.js 建关节链。"""
    tree = ET.parse(URDF_PATH)
    root = tree.getroot()

    links: dict[str, dict] = {}
    for link in root.findall("link"):
        name = link.attrib["name"]
        vis = link.find("visual")
        entry = {"name": name, "mesh": None, "origin": [0, 0, 0], "rpy": [0, 0, 0]}
        if vis is not None:
            origin = vis.find("origin")
            if origin is not None:
                entry["origin"] = list(_floats(origin.get("xyz")))
                entry["rpy"] = list(_floats(origin.get("rpy")))
            geo = vis.find("geometry")
            if geo is not None:
                mesh = geo.find("mesh")
                if mesh is not None:
                    entry["mesh"] = Path(mesh.get("filename", "")).name
        links[name] = entry

    joints: dict[str, dict] = {}
    for joint in root.findall("joint"):
        name = joint.attrib["name"]
        parent = joint.find("parent")
        child = joint.find("child")
        origin = joint.find("origin")
        axis = joint.find("axis")
        limit = joint.find("limit")
        joints[name] = {
            "name": name,
            "type": joint.attrib.get("type", "fixed"),
            "parent": parent.get("link") if parent is not None else None,
            "child": child.get("link") if child is not None else None,
            "xyz": list(_floats(origin.get("xyz"))) if origin is not None else [0, 0, 0],
            "rpy": list(_floats(origin.get("rpy"))) if origin is not None else [0, 0, 0],
            "axis": list(_floats(axis.get("xyz"))) if axis is not None else [0, 0, 1],
            "lower": float(limit.get("lower", 0)) if limit is not None else 0.0,
            "upper": float(limit.get("upper", 0)) if limit is not None else 0.0,
        }

    return {"links": links, "joints": joints, "joint_order": JOINT_ORDER}


# ---------------------------------------------------------------------------
# 数据源：每个源实现 read() -> {"joints": [...], "ok": bool, ...}
# ---------------------------------------------------------------------------

class RealSource:
    """真机：读 slow_move 写出的状态文件，绝不碰串口。

    为什么不再直接跑 `test_arm_lowlevel --state`：两个进程同时读一个 tty
    会互相抢字节，导致 CRC 错包、FOC 握手失败，机械臂就不动了。
    控制端（slow_move）每 100 ms 把状态原地写进 state/arm.json，看板只读文件。
    """

    name = "real"

    def __init__(self, port: str | None = None, rate_hz: int = 20,
                 state_file: Path | None = None, max_age_s: float = 1.5):
        self.port = port or os.environ.get("R1_ARM_PORT") or "/dev/r1arm"
        self.rate_hz = rate_hz
        self.path = state_file or (ROOT / "state" / "arm.json")
        self.max_age_s = max_age_s
        self.last: dict = {"ok": False, "joints": [], "error": "等待控制端启动"}

    def start(self) -> None:
        # 不再启动任何子进程：状态文件由 slow_move 写
        pass

    def read(self) -> dict:
        try:
            mtime = self.path.stat().st_mtime
        except OSError:
            return {"ok": False, "joints": [],
                    "error": f"没有状态文件（{self.path.name}）——控制端未运行"}
        age = time.time() - mtime
        if age > self.max_age_s:
            return {"ok": False, "joints": [], "age": round(age, 1),
                    "error": "控制端已停止"}
        # 控制端原地覆盖这个文件：首尾序号（n / n2）不一致就是撞上了写，重读
        data = None
        for _ in range(4):
            try:
                got = json.loads(self.path.read_text())
            except (OSError, json.JSONDecodeError):
                got = None
            if got is not None and got.get("n") == got.get("n2"):
                data = got
                break
            time.sleep(0.003)
        if data is None:
            # 连着几次都撞上写：先用上一帧，不让页面闪「离线」
            return self.last if self.last.get("ok") else {"ok": False, "joints": [], "error": "状态文件读取失败"}
        data["ok"] = True
        data["age"] = round(age, 2)
        data["source"] = "real"
        data["crc_errors"] = 0
        self.last = data
        return data

    def stop(self) -> None:
        pass


class SimSource:
    """仿真：外部仿真的控制面（TCP JSON 行协议，默认 55610）。"""

    name = "sim"

    def __init__(self, host: str = "127.0.0.1", port: int = 55610):
        self.host, self.port = host, port
        self.last: dict = {"ok": False, "joints": [], "error": "未连接"}

    def start(self) -> None:
        threading.Thread(target=self._pump, daemon=True).start()

    def _call(self, op: str) -> dict | None:
        import socket
        try:
            with socket.create_connection((self.host, self.port), timeout=2.0) as s:
                s.sendall((json.dumps({"op": op}) + "\n").encode())
                buf = b""
                while not buf.endswith(b"\n"):
                    chunk = s.recv(65536)
                    if not chunk:
                        break
                    buf += chunk
                return json.loads(buf.decode() or "{}")
        except (OSError, json.JSONDecodeError):
            return None

    def _pump(self) -> None:
        while True:
            st = self._call("state")
            if st is None:
                self.last = {"ok": False, "joints": [], "error": f"连不上 {self.host}:{self.port}",
                             "source": "sim"}
            else:
                q = st.get("q") or []
                joints = [{"q": float(v), "dq": 0.0, "tau": 0.0, "mode": 1, "timeout": 0, "err": 0}
                          for v in q]
                self.last = {"ok": bool(joints), "joints": joints, "source": "sim",
                             "sim_time": st.get("sim_time")}
            time.sleep(0.1)

    def read(self) -> dict:
        return dict(self.last)

    def stop(self) -> None:
        pass


# ---------------------------------------------------------------------------
# Agent 思考链路：读 workflow 写出的 JSONL 事件
# ---------------------------------------------------------------------------

class AgentLog:
    """agent 的思考 / 输出 / 计划动作。读 JSONL，每行一个事件。

    事件格式（workflow 侧写）：
        {"t": 1234.5, "kind": "think"|"act"|"observe"|"stage"|"done",
         "stage": "explore", "text": "...", "detail": {...}}
    默认文件 logs/agent.jsonl；不存在时给一条说明事件，页面不会空白。
    """

    def __init__(self, path: Path | None = None):
        self.path = path or (ROOT / "logs" / "agent.jsonl")
        self.events: list[dict] = []
        self._pos = 0
        self._init = False
        self.total = 0          # 一共读到过多少条（events 只留最后 500 条，流要按这个序号续传）
        self._lock = threading.Lock()

    def poll(self) -> list[dict]:
        if not self.path.exists():
            if not self._init:
                self._init = True
                self.events.append({
                    "t": time.time(), "kind": "info", "stage": "-",
                    "text": f"还没有 agent 事件（等待 {self.path}）",
                })
            return self.events
        with self._lock:                                # 每个浏览器连接一个线程，都会来读
            try:
                if self.path.stat().st_size < self._pos:    # 文件被清空 / 换了：从头读
                    self._pos = 0
                with self.path.open("rb") as fh:
                    fh.seek(self._pos)
                    data = fh.read()
                end = data.rfind(b"\n") + 1                 # 只吃完整的行（写端可能正写到一半）
                for line in data[:end].decode("utf-8", "replace").splitlines():
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        ev = json.loads(line)
                    except json.JSONDecodeError:
                        continue
                    ev.setdefault("t", time.time())
                    self.total += 1
                    ev["n"] = self.total
                    self.events.append(ev)
                self._pos += end
            except OSError:
                pass
            if len(self.events) > 500:
                self.events = self.events[-500:]
            return list(self.events)


# ---------------------------------------------------------------------------
# 相机：外部进程写 JPEG，这里只读最新一帧
# ---------------------------------------------------------------------------

class CameraRelay:
    """读 frames/<name>.jpg（外部进程持续覆盖写）。

    帧有保鲜期：文件超过 max_age_s 没更新就当作离线，不再返回旧画面。
    否则发布进程停掉后，磁盘上最后一帧（可能是仿真的）会被当成实时画面一直显示。
    """

    def __init__(self, name: str, max_age_s: float = 2.0):
        self.path = ROOT / "frames" / f"{name}.jpg"
        self.name = name
        self.max_age_s = max_age_s

    def _age(self) -> float | None:
        try:
            return time.time() - self.path.stat().st_mtime
        except OSError:
            return None

    def jpeg(self) -> bytes | None:
        age = self._age()
        if age is None or age > self.max_age_s:
            return None
        return read_frame(self.path)

    def meta(self) -> dict:
        age = self._age()
        if age is None or age > self.max_age_s:
            return {"name": self.name, "ok": False,
                    "age_s": None if age is None else round(age, 1),
                    "stale": age is not None}
        try:
            return {"name": self.name, "ok": True, "age_s": round(age, 2),
                    "size": self.path.stat().st_size}
        except OSError:
            return {"name": self.name, "ok": False}


# ---------------------------------------------------------------------------
# 拍摄模式的设置（state/film.json）：开着时录制按 15 帧存画面；views = 成片里放哪几路画面（第一路是大画面）
# ---------------------------------------------------------------------------
FILM = ROOT / "state" / "film.json"


def film_settings() -> dict:
    fs = {"on": True, "fps": 15, "views": ["scene", "wrist"], "target": 45, "title": "",      # on：高帧率录制，默认开（11-26 操作者定）
          "bright": {"scene": 140, "wrist": 125, "top": 125}}       # 画面亮度（%）：全景 140、腕部 125 是 11-26 定的默认
    try:
        fs.update(json.loads(FILM.read_text(encoding="utf-8")))
    except (OSError, json.JSONDecodeError):
        pass
    return fs


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------

class Hub:
    """三模式的数据汇总。"""

    def __init__(self, mode: str, real_port: str | None, sim_host: str, sim_port: int):
        self.mode = mode
        self.real = RealSource(real_port)
        self.sim = SimSource(sim_host, sim_port)
        self.agent = AgentLog()
        self.cams = {"scene": CameraRelay("scene"), "wrist": CameraRelay("wrist"), "top": CameraRelay("top")}      # top = 俯视相机（可选，没接就是离线）
        self.urdf = load_urdf()
        self.layout = load_layout()
        self.rec = rec_mod.Recorder(self)
        self.teach = Teach()

    def start(self) -> None:
        if self.mode in ("real", "twin"):
            self.real.start()
        if self.mode in ("sim", "twin"):
            self.sim.start()

    def state(self) -> dict:
        out = {"mode": self.mode, "t": time.time()}
        if self.mode == "real":
            out["real"] = self.real.read()
        elif self.mode == "sim":
            out["sim"] = self.sim.read()
            out["real"] = {"ok": False, "joints": [], "error": "sim 模式不连真机"}
        else:  # twin
            r = self.real.read()
            s = self.sim.read()
            out["real"], out["sim"] = r, s
            if r.get("joints") and s.get("joints"):
                n = min(len(r["joints"]), len(s["joints"]))
                out["delta"] = [round(r["joints"][i]["q"] - s["joints"][i]["q"], 4) for i in range(n)]
        out["cams"] = {k: v.meta() for k, v in self.cams.items()}
        return out

    def world(self) -> dict:
        """世界模型（r1task.real.world 写的 state/world.json）：记得的摆放、现在看到的、计划。
        写端是直接覆盖文件，撞上写的时候解析会失败，用上一份。"""
        try:
            self._world = json.loads((ROOT / "state" / "world.json").read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            pass
        return getattr(self, "_world", {})

    def real_layout(self) -> dict:
        """真机：台面按实测高度（base_link 下 22 mm）画，不画仿真里的墙和台盆。"""
        table_z = self.world().get("table_z", -0.022)
        base_z = float(self.layout.get("arm_base_z", 0.826))
        return {"real": True, "arm_base_z": base_z, "table_z": table_z, "top_z": base_z + table_z}

    def stop(self) -> None:
        self.real.stop()
        self.sim.stop()


HUB: Hub | None = None


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt, *args):
        pass

    # -- helpers ----------------------------------------------------------
    def _send(self, code: int, body: bytes, ctype: str, extra: dict | None = None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        if "Cache-Control" not in (extra or {}):
            self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj) -> None:
        self._send(200, json.dumps(obj, ensure_ascii=False).encode(), "application/json; charset=utf-8")

    def _sse_head(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.end_headers()

    # -- routes -----------------------------------------------------------
    def do_GET(self):
        assert HUB is not None
        from urllib.parse import unquote
        path = unquote(self.path.split("?")[0])       # 录制的编号里有中文名

        if path in ("/arch", "/arch.html"):
            return self._send(200, (WEB / "arch.html").read_bytes(), "text/html; charset=utf-8")
        if path in ("/film", "/film.html"):               # 拍摄模式：对外视频的版式（实时预览 / 录制 / 导出成片）
            return self._send(200, (WEB / "film.html").read_bytes(), "text/html; charset=utf-8")
        if path == "/api/film":
            return self._json({**film_settings(), "cams": {k: v.meta().get("ok", False) for k, v in HUB.cams.items()}})
        if path in ("/", "/index.html"):
            body = (WEB / "index.html").read_bytes()
            return self._send(200, body, "text/html; charset=utf-8")

        if path == "/api/meta":
            return self._json({
                "mode": HUB.mode,
                "urdf": HUB.urdf,
                "layout": HUB.real_layout() if HUB.mode == "real" else HUB.layout,
                "serial_port": HUB.real.port,
                "sim": {"host": HUB.sim.host, "port": HUB.sim.port},
                "cams": list(HUB.cams),
            })

        if path == "/api/world":
            return self._json(HUB.world())

        if path == "/api/live":
            try:
                return self._json(json.loads((ROOT / "state" / "live.json").read_text(encoding="utf-8")))
            except (OSError, json.JSONDecodeError):
                return self._json({})

        if path == "/api/packs":
            # 任务模块 = src/r1task/packs/ 下的场景包（每个导出一个 PACK）。只读源码里的名字和标题，不在看板进程里导入它们
            import re
            packs = []
            for f in sorted((ROOT / "src" / "r1task" / "packs").glob("*.py")):
                m = re.search(r'Pack\(name="([^"]+)",\s*title="([^"]+)"', f.read_text(encoding="utf-8"))
                if m:
                    packs.append({"name": m.group(1), "title": m.group(2), "file": f"src/r1task/packs/{f.name}"})
            return self._json({"packs": packs, "current": "bathroom"})
        if path == "/api/graph":
            f = ROOT / "state" / "agent_graph.json"
            try:
                g = json.loads(f.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                g = {}
            if g and not g.get("done") and not _agent_running():
                g["done"] = True                      # 进程已经不在了（被停 / 崩了）：别一直显示在跑
            return self._json(g)

        if path == "/api/ask":
            from r1task.real import judge
            return self._json(judge.pending())

        if path == "/api/workflow":
            from r1task.real import workflow
            return self._json({"workflow": workflow.load(), "stats": workflow.stats()})

        if path == "/api/rec":
            return self._json({"status": HUB.rec.status(), "teach": HUB.teach.status(), "list": rec_mod.list_recordings()})

        if path.startswith("/api/rec/"):
            parts = path.split("/")[3:]
            try:
                if len(parts) == 2 and parts[1] == "data":
                    return self._json(rec_mod.load_rows(parts[0]))
                if len(parts) == 2 and parts[1] == "film":       # 成片导出进度（scripts/demo_video.mjs 在后台写 film.json）
                    f = rec_mod.REC / Path(parts[0]).name / "film.json"
                    return self._json(json.loads(f.read_text(encoding="utf-8")) if f.is_file() else {})
                if len(parts) == 2 and parts[1] == "export":
                    # 导出进度（scripts/export_video.py 在后台写 export.json）
                    f = rec_mod.REC / Path(parts[0]).name / "export.json"
                    return self._json(json.loads(f.read_text(encoding="utf-8")) if f.is_file() else {})
                if len(parts) == 3 and parts[1] == "video" and parts[2].endswith(".mp4"):
                    f = rec_mod.REC / Path(parts[0]).name / Path(parts[2]).name
                    return self._send(200, f.read_bytes(), "video/mp4",
                                      {"Content-Disposition": f'attachment; filename="{Path(parts[0]).name}_{f.name}"'.encode("utf-8").decode("latin-1", "ignore")})
                if len(parts) == 4 and parts[1] == "frame":
                    return self._send(200, rec_mod.frame_path(parts[0], parts[2], parts[3].split(".")[0]).read_bytes(), "image/jpeg",
                                      {"Cache-Control": "max-age=3600"})
            except (OSError, ValueError):
                pass
            return self._send(404, b"no such recording", "text/plain")

        if path == "/api/state":
            return self._stream_state()

        if path == "/api/agent":
            return self._stream_agent()

        if path.startswith("/frames/"):
            name = path.rsplit("/", 1)[-1].split(".")[0]
            cam = HUB.cams.get(name)
            if cam is None:
                return self._send(404, b"no such camera", "text/plain")
            data = cam.jpeg()
            if data is None:
                return self._send(404, b"no frame yet", "text/plain")
            return self._send(200, data, "image/jpeg")

        if path.startswith("/mesh/"):
            name = Path(path.rsplit("/", 1)[-1]).name
            f = MESH_DIR / name
            if not f.is_file():
                return self._send(404, b"no such mesh", "text/plain")
            return self._send(200, f.read_bytes(), "model/stl")

        # 静态文件（app.js / arm-view.js / 图标等）
        static = WEB / Path(path.lstrip("/")).name
        if static.is_file() and static.suffix in (".js", ".css", ".svg", ".png", ".ico", ".json"):
            ctype = {".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
                     ".svg": "image/svg+xml", ".png": "image/png",
                     ".ico": "image/x-icon", ".json": "application/json"}[static.suffix]
            return self._send(200, static.read_bytes(), ctype)

        return self._send(404, b"not found", "text/plain")

    def do_POST(self):
        assert HUB is not None
        from urllib.parse import parse_qs, urlparse
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        n = int(self.headers.get("Content-Length") or 0)
        body = self.rfile.read(n) if n else b""
        if u.path == "/api/workflow":
            from r1task.real import workflow
            try:
                return self._json(workflow.save(json.loads(body.decode("utf-8"))))
            except (json.JSONDecodeError, UnicodeDecodeError) as e:
                return self._json({"ok": False, "errors": [f"不是合法的 JSON：{e}"]})
        if u.path == "/api/agent/run":
            import subprocess
            if _agent_running():
                return self._json({"ok": False, "error": "已经在跑了"})
            args = [str(AGENT_PY), "-m", "r1task.agent", "run"]
            for k in ("backend", "reason"):
                if q.get(k):
                    args += [f"--{k}", q[k]]
            args += [n for n in q.get("items", "").split(",") if n]
            log = open(ROOT / "state" / "agent_run.log", "w")
            subprocess.Popen(args, cwd=ROOT, env=child_env(), stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            return self._json({"ok": True})
        if u.path == "/api/rec/auto":
            from r1task.real import workflow
            wf = workflow.load()
            if "on" in q:
                wf["settings"]["auto_record"] = q["on"] == "1"
                workflow.save(wf, who="web：自动录制开关")
            return self._json({"on": bool(wf["settings"].get("auto_record", True))})
        if u.path == "/api/agent/stop":
            (ROOT / "state" / "agent.stop").write_text(time.strftime("%T"))
            return self._json({"ok": True, "msg": "做完手上这件就停"})
        if u.path == "/api/agent/tune":
            d = json.loads(body.decode("utf-8") or "{}")
            if d.get("apply"):
                return self._json(_agent_cli("tune", "--apply"))
            return self._json(_agent_cli("tune", d.get("instruction", ""), "--backend", d.get("backend", "claude")))
        if u.path == "/api/ask":
            from r1task.real import judge
            return self._json(judge.answer(q.get("id", ""), q.get("answer", "")))
        if u.path == "/api/rec/edit":
            try:
                d = json.loads(body.decode("utf-8"))
                return self._json(rec_mod.edit(d["id"], d.get("name"), d.get("note"), d.get("result")))
            except (OSError, KeyError, json.JSONDecodeError) as e:
                return self._json({"ok": False, "error": repr(e)})
        if u.path == "/api/rec/export":
            # 剪视频：后台跑 scripts/export_video.py（动的时候 speed 倍速、停着的时候 idle 倍速），进度写 export.json
            import subprocess
            rid = Path(q.get("id", "")).name
            if not (rec_mod.REC / rid / "meta.json").is_file():
                return self._json({"ok": False, "error": "没有这条录制"})
            args = [str(AGENT_PY), str(ROOT / "scripts" / "export_video.py"), rid, "--speed", q.get("speed", "2"), "--idle", q.get("idle", "6"), "--json"]
            for k in ("start", "end"):
                if q.get(k):
                    args += [f"--{k}", q[k]]
            subprocess.Popen(args, cwd=ROOT, env=child_env(), stdout=subprocess.DEVNULL, stderr=open(ROOT / "state" / "export.log", "w"), start_new_session=True)
            return self._json({"ok": True})
        if u.path == "/api/rec/delete":
            st = HUB.rec.status()
            return self._json(rec_mod.delete(q.get("id", ""), st.get("id") if st.get("active") else None))
        if u.path == "/api/rec/start":
            # 拍摄模式开着：这条录制按 15 帧存画面（自动录制走的也是这个接口，所以开着拍摄模式跑任务就是高帧率）
            fs = film_settings()
            fps = q.get("fps") or (fs["fps"] if fs["on"] else None)
            st = HUB.rec.start(q.get("name", ""), teach=HUB.teach.active, fps=float(fps) if fps else None)
            return self._json({**st, "missing": HUB.rec.missing})        # 开录时没画面的相机：页面上要提醒
        if u.path == "/api/film":
            fs = film_settings()
            if "on" in q:
                fs["on"] = q["on"] == "1"
            if q.get("views"):
                fs["views"] = [v for v in q["views"].split(",") if v in HUB.cams][:3] or fs["views"]
            if q.get("target"):
                fs["target"] = max(15, min(180, int(float(q["target"]))))
            for kv in q.get("bright", "").split(","):
                c, _, v = kv.partition(":")
                if c in HUB.cams and v.replace(".", "", 1).isdigit():
                    fs["bright"][c] = max(50, min(300, int(float(v))))
            if "title" in q:
                fs["title"] = q["title"][:40]
            FILM.write_text(json.dumps(fs, ensure_ascii=False, indent=1), encoding="utf-8")
            return self._json(fs)
        if u.path == "/api/cams/swap":                     # 全景 / 俯视两路画面对调（两个相机同型号同序列号，只能这样认）
            f = ROOT / "state" / "cams.json"
            try:
                d = json.loads(f.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                d = {}
            d["swap"] = not d.get("swap")
            f.write_text(json.dumps(d), encoding="utf-8")
            return self._json({"ok": True, **d})
        if u.path == "/api/film/export":
            # 出成片：后台跑 scripts/demo_video.mjs（无头浏览器逐帧渲染拍摄版式），进度写 state/rec/<编号>/film.json
            import shutil
            import subprocess
            rid = Path(q.get("id", "")).name
            d = rec_mod.REC / rid
            if not (d / "meta.json").is_file():
                return self._json({"ok": False, "error": "没有这条录制"})
            node = shutil.which("node")
            if not node or not shutil.which("google-chrome") or not shutil.which("ffmpeg"):
                return self._json({"ok": False, "error": "缺 node / google-chrome / ffmpeg"})
            st = d / "film.json"
            if st.is_file() and json.loads(st.read_text()).get("state") == "run" and time.time() - st.stat().st_mtime < 120:
                return self._json({"ok": False, "error": "这条正在导出"})
            fs = film_settings()
            views = ",".join(v for v in q.get("views", ",".join(fs["views"])).split(",") if v in HUB.cams) or "scene,wrist"
            target = str(max(15, min(180, int(float(q.get("target") or fs["target"])))))
            out = d / f"film_{views.replace(',', '+')}_{target}s.mp4"
            st.write_text(json.dumps({"state": "run", "progress": 0}), encoding="utf-8")
            args = [node, str(ROOT / "scripts" / "demo_video.mjs"), rid, str(out), "--port", str(HUB.port), "--style", "film",
                    "--views", views, "--target", target, "--json", str(st),
                    "--bright", ",".join(f"{c}:{v}" for c, v in fs["bright"].items())]
            if fs.get("title"):
                args += ["--title", fs["title"]]
            subprocess.Popen(args, cwd=ROOT, stdout=open(ROOT / "state" / "film_export.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
            return self._json({"ok": True, "file": out.name})
        if u.path == "/api/rec/stop":
            return self._json(HUB.rec.stop())
        if u.path == "/api/rec/mark":
            HUB.rec.mark(q.get("text", "标记"))
            return self._json(HUB.rec.status())
        if u.path == "/api/teach/start":
            return self._json(HUB.teach.start(q.get("name", "")))
        if u.path == "/api/teach/key":
            k = {"space": " "}.get(q.get("k", ""), q.get("k", ""))
            if HUB.rec.active:
                HUB.rec.mark({" ": "夹爪 合/开", "1": "夹力 轻", "2": "夹力 中", "3": "夹力 重", "k": "关键点", "q": "示教结束"}.get(k, k))
            return self._json(HUB.teach.key(k))
        if u.path == "/api/teach/home":
            return self._json(HUB.teach.home())
        return self._send(404, b"not found", "text/plain")

    def _stream_state(self):
        assert HUB is not None
        self._sse_head()
        try:
            while True:
                payload = json.dumps(HUB.state(), ensure_ascii=False)
                self.wfile.write(f"data: {payload}\n\n".encode())
                self.wfile.flush()
                time.sleep(0.2)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def _stream_agent(self):
        assert HUB is not None
        self._sse_head()
        sent = 0                                        # 已经发到第几条（事件的序号 n）。之前按列表下标记，
        try:                                            # 事件超过 500 条后列表不再变长 → 新事件永远发不出去（11-24 思考链路不更新）
            while True:
                new = [ev for ev in HUB.agent.poll() if ev.get("n", 0) > sent]
                for ev in new[-150:]:
                    self.wfile.write(f"data: {json.dumps(ev, ensure_ascii=False)}\n\n".encode())
                if new:
                    sent = new[-1]["n"]
                else:
                    self.wfile.write(b": keepalive\n\n")     # 断开的连接靠它及时发现
                self.wfile.flush()
                time.sleep(0.3)
        except (BrokenPipeError, ConnectionResetError, OSError):
            return


def main() -> None:
    global HUB
    ap = argparse.ArgumentParser(description="R1-7a 机械臂看板")
    ap.add_argument("--mode", choices=["real", "sim", "twin"], default="real")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default=os.environ.get("R1_HOST", "127.0.0.1"),
                    help="监听地址。默认只本机；0.0.0.0 = 局域网可见（页面能起任务、改工作流，没有鉴权，只在可信网络里开）")
    ap.add_argument("--serial", default=None, help="真机串口（默认按序列号自动找）")
    ap.add_argument("--sim-host", default="127.0.0.1")
    ap.add_argument("--sim-port", type=int, default=55610)
    args = ap.parse_args()

    HUB = Hub(args.mode, args.serial, args.sim_host, args.sim_port)
    HUB.port = args.port
    HUB.start()

    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    srv.daemon_threads = True
    print(f"[dashboard] mode={args.mode}  http://localhost:{args.port}")
    if args.mode in ("real", "twin"):
        print(f"[dashboard] 真机串口 {HUB.real.port}（只读，不下发指令）")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n[dashboard] 退出")
    finally:
        HUB.stop()


if __name__ == "__main__":
    main()
