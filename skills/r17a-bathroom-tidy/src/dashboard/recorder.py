"""把看板上的所有信息录下来、供回放：关节 / 夹爪状态、两路相机画面、世界模型（记忆地图）、agent 思考链路、手动打的标记。

录到 state/rec/<编号>/：
    data.jsonl      每 0.1 s 一行 {t, real, wrist?, scene?, top?, world?, agent?, mark?}（wrist / scene / top 是帧号；world 只在变化时带）
                    拍摄模式（fps=15）：每 1/15 s 一行、每行都带各路相机的帧 —— 几路画面是同一拍取的，时间对齐
    wrist/ scene/   相机帧，每 0.2 s 一张（原样的 JPEG）
    meta.json       名字、起止时间、行数、帧数、标记
agent 分析示教时直接读这个目录。
"""
from __future__ import annotations

import json
import re
import threading
import time
from pathlib import Path

from .frame_io import read_frame

ROOT = Path(__file__).resolve().parents[2]
REC = ROOT / "state" / "rec"


class Recorder:
    def __init__(self, hub):
        self.hub = hub
        self.dir: Path | None = None
        self.meta: dict = {}
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._marks: list[str] = []
        self._lock = threading.Lock()
        self.live: dict = {}
        self.missing: list = []
        self._last_ok: dict = {}

    @property
    def active(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self, name: str = "", teach: bool = False, fps: float | None = None) -> dict:
        """fps：画面每秒存几帧。不给 = 平时的 5 帧（行 10 Hz）；拍摄模式给 15（行也是 15 Hz，每行都有画面）。"""
        if self.active:
            return self.status()
        n = 1 + max([int(m.group(1)) for d in list_recordings() for m in [re.match(r"episode (\d+)", d.get("name") or "")] if m] or [0])
        name = f"episode {n}" + (f" {name.strip()}" if name.strip() and not name.strip().startswith("episode") else "")
        safe = re.sub(r"[^\w一-鿿-]+", "_", name).strip("_")[:40]
        rid = time.strftime("%m%d_%H%M%S") + (f"_{safe}" if safe else "")
        self.dir = REC / rid
        for cam in self.hub.cams:
            (self.dir / cam).mkdir(parents=True, exist_ok=True)
        self.fps = float(fps) if fps and 1 <= float(fps) <= 30 else None
        # 开录时哪几路相机有画面记下来：少了哪路，看板 / 拍摄页当场就能看到（不是录完才发现少一路）
        self.live = {cam: 0 for cam in self.hub.cams}
        self.missing = [cam for cam, relay in self.hub.cams.items() if relay.jpeg() is None]
        self.meta = {"id": rid, "name": name or rid, "start": time.time(), "teach": teach, "rows": 0, "frames": {}, "marks": [],
                     "missing_at_start": self.missing,
                     "fps": self.fps or 5, "cams": list(self.hub.cams)}
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return self.status()

    def mark(self, text: str) -> None:
        with self._lock:
            self._marks.append(text)

    def stop(self) -> dict:
        if self.active:
            self._stop.set()
            self._thread.join(timeout=3)
        return self.status()

    def status(self) -> dict:
        st = {"active": self.active, "id": self.meta.get("id"), "name": self.meta.get("name"),
              "seconds": round(time.time() - self.meta["start"], 1) if self.active else self.meta.get("seconds")}
        if self.active:
            # 每路相机录了多少帧；最近 2 秒没进帧的那几路 = 这一路现在没在录（相机掉了 / 没接）
            now = time.time()
            st["frames"] = dict(self.live)
            st["fps"] = self.meta.get("fps")
            st["stalled"] = [c for c in self.live if now - self._last_ok.get(c, self.meta["start"]) > 2.0]
        return st

    def _run(self) -> None:
        t0 = self.meta["start"]
        n_frame = {cam: 0 for cam in self.hub.cams}
        self._last_ok = {}
        last_frame, last_world_t, rows = 0.0, None, 0
        row_dt = 1.0 / self.fps if self.fps else 0.1          # 一行多久
        frame_dt = 0.0 if self.fps else 0.2                   # 画面多久存一帧（0 = 每行都存）
        # 按事件序号 n 续传：服务端只留最后 500 条，满了以后条数不再变，按条数比会把之后的事件全漏掉（episode 71 一条没录上）
        sent = max((e.get("n", 0) for e in self.hub.agent.poll()), default=0)
        with open(self.dir / "data.jsonl", "w", encoding="utf-8") as f:
            while not self._stop.is_set():
                tick = time.time()
                row = {"t": round(tick - t0, 3), "real": self.hub.real.read()}
                if tick - last_frame >= frame_dt:
                    last_frame = tick
                    for cam, relay in self.hub.cams.items():
                        data = relay.jpeg()
                        if data:
                            (self.dir / cam / f"{n_frame[cam]:05d}.jpg").write_bytes(data)
                            row[cam] = n_frame[cam]
                            n_frame[cam] += 1
                            self.live[cam] = n_frame[cam]
                            self._last_ok[cam] = tick
                w = self.hub.world()
                if w and w.get("t") != last_world_t:
                    last_world_t = w.get("t")
                    row["world"] = w
                new = [e for e in self.hub.agent.poll() if e.get("n", 0) > sent]
                if new:
                    row["agent"] = new
                    sent = new[-1]["n"]
                with self._lock:
                    if self._marks:
                        row["mark"] = self._marks
                        self.meta["marks"] += [[row["t"], m] for m in self._marks]
                        self._marks = []
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
                rows += 1
                time.sleep(max(0.0, row_dt - (time.time() - tick)))
        self.meta.update({"rows": rows, "frames": n_frame, "seconds": round(time.time() - t0, 1), "end": time.time()})
        (self.dir / "meta.json").write_text(json.dumps(self.meta, ensure_ascii=False, indent=1), encoding="utf-8")


def list_recordings() -> list[dict]:
    out = []
    for m in sorted(REC.glob("*/meta.json"), reverse=True):
        try:
            d = json.loads(m.read_text(encoding="utf-8"))
            out.append({k: d.get(k) for k in ("id", "name", "start", "seconds", "rows", "teach", "marks", "note", "result")})
        except (OSError, json.JSONDecodeError):
            pass
    return out


def edit(rid: str, name: str | None = None, note: str | None = None, result: str | None = None) -> dict:
    """改一条录制的名字 / 备注 / 结果标签（成功、部分、失败）。只改 meta.json，数据不动。"""
    p = REC / Path(rid).name / "meta.json"
    d = json.loads(p.read_text(encoding="utf-8"))
    if name is not None and name.strip():
        d["name"] = name.strip()[:80]
    if note is not None:
        d["note"] = note[:2000]
    if result is not None:
        d["result"] = result[:20]
    d["edited"] = time.time()
    p.write_text(json.dumps(d, ensure_ascii=False, indent=1), encoding="utf-8")
    return {k: d.get(k) for k in ("id", "name", "note", "result")}


def delete(rid: str, active_id: str | None = None) -> dict:
    """删掉一条录制（整个目录：画面 + 数据）。正在录的那条不能删。"""
    import shutil
    rid = Path(rid).name
    p = REC / rid
    if not rid or not (p / "meta.json").is_file():
        return {"ok": False, "error": "没有这条录制"}
    if rid == active_id:
        return {"ok": False, "error": "这条正在录，先停止录制"}
    if json.loads((p / "meta.json").read_text(encoding="utf-8")).get("keep"):
        return {"ok": False, "error": "这条标了保留（成功示范），不能删"}
    shutil.rmtree(p)
    return {"ok": True, "id": rid}


def load_rows(rid: str) -> list[dict]:
    p = REC / Path(rid).name / "data.jsonl"
    rows = []
    with open(p, encoding="utf-8") as f:
        for line in f:
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    return rows


def frame_path(rid: str, cam: str, n: str) -> Path:
    return REC / Path(rid).name / Path(cam).name / f"{int(n):05d}.jpg"
