"""把一条录制剪成演示视频（mp4）：第三视角 + 腕部相机左右拼在一起，加时间、倍速角标和当时的进度字幕。

    python scripts/export_video.py <录制 id> [--speed 2] [--idle 6] [--start 30] [--end 600] [--out x.mp4]

--speed  机械臂在动时的倍速（默认 2×）
--idle   机械臂停着（扫描后在想、等模型、等人确认）时的倍速（默认 6×；设成和 --speed 一样就是匀速）
--start / --end  只要这一段（录制里的秒数）
看板回放栏的「导出视频」按钮调的就是它，输出在 state/rec/<id>/export_<倍速>.mp4。
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
REC = ROOT / "state" / "rec"
FPS = 30
H = 720                                     # 输出高度：第三视角 1280×720 + 腕部 960×720 → 2240×720


def _moving(rows: list[dict]) -> np.ndarray:
    """每一行时机械臂在不在动（任一关节 |dq| > 0.03，前后各放宽 0.6 s，免得起停处突然变速）。"""
    mv = np.zeros(len(rows), bool)
    for i, r in enumerate(rows):
        j = (r.get("real") or {}).get("joints") or []
        mv[i] = any(abs(x.get("dq", 0)) > 0.03 for x in j)
    k = 6                                   # 行间隔 0.1 s
    return np.convolve(mv.astype(int), np.ones(2 * k + 1, int), "same") > 0


def _font():
    """中文字体：有 PIL 就用 Noto / 文泉驿画字幕，没有就只画英文角标。"""
    try:
        from PIL import ImageFont
        for f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                  "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc"):
            if Path(f).is_file():
                return ImageFont.truetype(f, 28), ImageFont.truetype(f, 22)
    except ImportError:
        pass
    return None


def _captions(rid: str, start: float) -> list[tuple[float, str]]:
    """思考链路里「下一件 / 动作 / 结果」这几类事件当字幕（按录制时间对齐）。"""
    out = []
    try:
        for line in open(ROOT / "logs" / "agent.jsonl", encoding="utf-8"):
            e = json.loads(line)
            if e.get("t", 0) < start or e.get("kind") not in ("act", "done", "error"):
                continue
            t = e.get("text", "")
            if t.startswith(("扫描台面", "计划")):
                continue
            out.append((e["t"] - start, t.split("：", 1)[0] if e["kind"] == "act" and "→" in t else t))
    except OSError:
        pass
    return out


def export(rid: str, speed: float = 2.0, idle: float = 6.0, t0: float = 0.0, t1: float | None = None, out: Path | None = None,
           progress=None) -> Path:
    d = REC / Path(rid).name
    meta = json.loads((d / "meta.json").read_text(encoding="utf-8"))
    rows = [json.loads(l) for l in open(d / "data.jsonl", encoding="utf-8") if l.strip()]
    mv = _moving(rows)
    # 每一行对应的画面编号（只有部分行带画面，往后沿用最近一帧）
    sc = wr = 0
    frames = []
    for r, m in zip(rows, mv):
        sc = r.get("scene", sc) if r.get("scene") is not None else sc
        wr = r.get("wrist", wr) if r.get("wrist") is not None else wr
        frames.append((r["t"], sc, wr, m))
    t1 = frames[-1][0] if t1 is None else min(t1, frames[-1][0])
    # 输出时间轴：录制时间按「动 = speed、停 = idle」压缩，每 1/FPS 秒取一帧
    out = out or d / f"export_{speed:g}x.mp4"
    caps, fonts = _captions(rid, meta["start"]), _font()
    W = 1280 + int(640 * H / 480)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-",
                           "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out)],
                          stdin=subprocess.PIPE)
    t, i, n_out, cache = t0, 0, 0, {}
    total = sum((frames[k + 1][0] - frames[k][0]) / (speed if frames[k][3] else idle)
                for k in range(len(frames) - 1) if t0 <= frames[k][0] < t1) * FPS
    while t < t1:
        while i + 1 < len(frames) and frames[i + 1][0] <= t:
            i += 1
        _, sc, wr, m = frames[i]
        key = (sc, wr)
        if key not in cache:
            a = cv2.imread(str(d / "scene" / f"{sc:05d}.jpg"))
            b = cv2.imread(str(d / "wrist" / f"{wr:05d}.jpg"))
            a = np.zeros((720, 1280, 3), np.uint8) if a is None else cv2.resize(a, (1280, 720))
            b = np.zeros((H, W - 1280, 3), np.uint8) if b is None else cv2.resize(b, (W - 1280, H))
            cache = {key: np.hstack([a, b])}
        img = cache[key].copy()
        k_ = speed if m else idle
        cap = next((c for tc, c in reversed(caps) if tc <= t), "")
        img = _overlay(img, f"{t:6.1f} s   {k_:g}×", cap, fonts)
        ff.stdin.write(img.tobytes())
        n_out += 1
        if progress and n_out % 30 == 0:
            progress(min(1.0, n_out / max(total, 1)))
        t += k_ / FPS
    ff.stdin.close()
    ff.wait()
    if ff.returncode:
        raise RuntimeError("ffmpeg 出错")
    return out


def _overlay(img: np.ndarray, tag: str, cap: str, fonts) -> np.ndarray:
    # 右上角：录制时间 + 当前倍速；底部：这一刻在做什么
    cv2.rectangle(img, (img.shape[1] - 250, 14), (img.shape[1] - 16, 54), (0, 0, 0), -1)
    cv2.putText(img, tag, (img.shape[1] - 238, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    if cap and fonts:
        from PIL import Image, ImageDraw
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        dr = ImageDraw.Draw(pil, "RGBA")
        text = cap[:60]
        w = dr.textlength(text, font=fonts[0])
        x, y = (pil.width - w) / 2, pil.height - 70
        dr.rounded_rectangle((x - 20, y - 10, x + w + 20, y + 44), 22, fill=(0, 0, 0, 150))
        dr.text((x, y), text, font=fonts[0], fill=(255, 255, 255))
        img = cv2.cvtColor(np.asarray(pil), cv2.COLOR_RGB2BGR)
    return img


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("rid")
    ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--idle", type=float, default=6.0)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--end", type=float, default=None)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--json", action="store_true", help="进度写到 state/rec/<id>/export.json（看板用）")
    a = ap.parse_args()
    st = REC / Path(a.rid).name / "export.json"

    def report(**kw):
        if a.json:
            st.write_text(json.dumps(kw, ensure_ascii=False), encoding="utf-8")
    report(state="running", progress=0.0, speed=a.speed, idle=a.idle)
    try:
        p = export(a.rid, a.speed, a.idle, a.start, a.end, a.out,
                   progress=lambda f: (report(state="running", progress=round(f, 3), speed=a.speed, idle=a.idle),
                                       print(f"\r{f:5.0%}", end="", file=sys.stderr)))
    except Exception as e:
        report(state="error", error=str(e))
        raise
    report(state="done", progress=1.0, file=p.name, mb=round(p.stat().st_size / 1e6, 1), speed=a.speed, idle=a.idle)
    print(f"\n{p}")
