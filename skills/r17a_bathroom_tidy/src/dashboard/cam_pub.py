"""把相机帧写进 frames/<name>.jpg，看板据此显示画面。

来源：
    --source test          生成测试图（不需要相机，验证通路用）
    --source zmq:端口      teleimager ZMQ PUB 流（仿真用 55555 前视 / 55557 腕部）
    --source dir:路径      监视目录里最新的 jpg 并转发
    --source v4l2:设备     用 ffmpeg 抓 UVC 相机
    --source mjpeg:设备    MJPEG 直通（真机用这个）；设备掉线会一直等它回来再接上
    --source auto:scene | auto:top   自己找 UGREEN 相机（全景 / 俯视是两个同型号、同序列号的，按 USB 口排序：
                           第一个当全景、第二个当俯视；state/cams.json 里 swap=true 就对调）。换口、重插都不用改配置

用法：
    python -m dashboard.cam_pub --name wrist --source zmq:55557
    python -m dashboard.cam_pub --name scene --source zmq:55555
    python -m dashboard.cam_pub --name scene --source test

zmq: 这个来源需要 pyzmq（别的来源不需要）。
"""

from __future__ import annotations

import argparse
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "frames"


def write_test_pattern(path: Path, name: str, w: int = 800, h: int = 480) -> None:
    """手写一张 PPM 测试图（不用 PIL），再让看板原样返回。"""
    t = time.time()
    rows = []
    for y in range(h):
        row = bytearray()
        for x in range(w):
            # 动态棋盘 + 色条，能看出帧是否在更新
            bar = (x * 7 // w) % 7
            checker = ((x // 40) + (y // 40) + int(t * 3)) % 2
            r = [30, 220, 40, 240, 60, 200, 120][bar]
            g = [40, 60, 200, 180, 220, 120, 200][bar]
            b = [200, 50, 60, 30, 180, 220, 160][bar]
            if checker:
                r, g, b = int(r * .55), int(g * .55), int(b * .55)
            row += bytes((r, g, b))
        rows.append(bytes(row))
    path.write_bytes(b"")


def test_loop(name: str, fps: float) -> None:
    """不依赖图片库：生成纯色渐变 JPEG 太麻烦，改为直接写一张小 BMP 转成 JPEG。

    为了零依赖，这里用 ffmpeg 的 lavfi 生成测试图；没有 ffmpeg 就写一个
    占位的 JPEG（1x1），页面显示「相机未接入」而不是报错。
    """
    out = OUT / f"{name}.jpg"
    out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        "ffmpeg", "-loglevel", "error", "-re",
        "-f", "lavfi", "-i", f"testsrc=size=800x480:rate={fps}",
        "-vf", "drawtext=text='CAMERA %s':x=20:y=20:fontsize=32:fontcolor=white" % name
        if name.isalnum() else "null",
        "-f", "image2", "-update", "1", "-q:v", "5", str(out),
    ]
    try:
        subprocess.run(cmd, check=True)
    except (FileNotFoundError, subprocess.CalledProcessError):
        # 没有 ffmpeg：写一个静止的 JPEG 占位
        _fallback_jpeg(out)


def _fallback_jpeg(path: Path) -> None:
    """最小合法 JPEG（8x8 深灰），证明文件通路可用。"""
    data = bytes.fromhex(
        "ffd8ffe000104a46494600010100000100010000ffdb004300"
        "080606070605080707070909080a0c140d0c0b0b0c1912130f14"
        "1d1a1f1e1d1a1c1c20242e2720222c231c1c2837292c30313434"
        "341f27393d38323c2e333432ffc0000b080008000801011100ff"
        "c40014000100000000000000000000000000000009ffda000801"
        "0100003f001a5e9fffd9"
    )
    path.write_bytes(data)


def zmq_loop(name: str, port: int) -> None:
    """订阅 teleimager 的 ZMQ PUB，把最新 JPEG 落地。"""
    import zmq
    out = OUT / f"{name}.jpg"
    ctx = zmq.Context()
    sock = ctx.socket(zmq.SUB)
    sock.setsockopt(zmq.CONFLATE, 1)          # 只要最新一帧，不排队
    sock.setsockopt(zmq.LINGER, 0)
    sock.connect(f"tcp://127.0.0.1:{port}")
    sock.setsockopt_string(zmq.SUBSCRIBE, "")
    while True:
        try:
            buf = sock.recv()
        except KeyboardInterrupt:
            break
        if buf[:3] == b"\xff\xd8\xff":         # 确认是 JPEG
            out.write_bytes(buf)


CAMS_CFG = ROOT / "state" / "cams.json"


def find_auto(role: str) -> str | None:
    """auto:scene / auto:top 现在该用哪个设备。没接够就返回 None（只接了一个时它是全景）。"""
    import json
    devs = []
    for link in sorted(Path("/dev/v4l/by-path").glob("*-video-index0")):
        try:
            if "UGREEN" in (Path("/sys/class/video4linux") / link.resolve().name / "name").read_text():
                devs.append(str(link))
        except OSError:
            pass
    try:
        swap = bool(json.loads(CAMS_CFG.read_text()).get("swap"))
    except (OSError, ValueError):
        swap = False
    if swap and len(devs) >= 2:
        devs[0], devs[1] = devs[1], devs[0]
    k = {"scene": 0, "top": 1}[role]
    return devs[k] if k < len(devs) else None


def v4l2_copy_loop(name: str, dev: str, size: str, fps: int, changed=None) -> None:
    """MJPEG 直通采集：相机吐的 JPEG 原样落盘，不解码、不重编码。

    ffmpeg 只负责把 V4L2 的 MJPEG 流原样搬到管道（-c:v copy），这里按 SOI / EOI 切帧，
    用 FrameWriter 原地写进 frames/<name>.jpg（不 rename，原因见 frame_io.py）。
    """
    from .frame_io import FrameWriter

    out = OUT / f"{name}.jpg"
    cmd = [
        "ffmpeg", "-hide_banner", "-loglevel", "error",
        "-fflags", "nobuffer", "-flags", "low_delay",
        "-f", "v4l2", "-input_format", "mjpeg",
        "-video_size", size, "-framerate", str(fps),
        "-i", dev,
        "-c:v", "copy", "-f", "mjpeg", "pipe:1",
    ]
    print(f"[cam_pub] {dev} {size} MJPEG 直通 → {out}", flush=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
    if changed is not None:                  # auto：该用的设备变了（对调 / 重插后顺序变了）就停掉这一路，外层重新接
        import threading

        def watch() -> None:
            while proc.poll() is None:
                time.sleep(1.0)
                if changed():
                    proc.terminate()
        threading.Thread(target=watch, daemon=True).start()
    writer = FrameWriter(out)
    buf = b""
    n = 0
    try:
        while True:
            chunk = proc.stdout.read(65536)
            if not chunk:
                break
            buf += chunk
            while True:
                a = buf.find(b"\xff\xd8")
                b = buf.find(b"\xff\xd9", a + 2) if a >= 0 else -1
                if b < 0:
                    if a > 0:
                        buf = buf[a:]
                    break
                frame, buf = buf[a:b + 2], buf[b + 2:]
                if buf.find(b"\xff\xd9") < 0:          # 管道里没有更新的完整帧了：这一帧就是最新的
                    writer.write(frame)
                    n += 1
                    if n == 1:
                        print(f"[cam_pub] 首帧 {len(frame)} 字节", flush=True)
            if len(buf) > 8 << 20:
                buf = b""
    except KeyboardInterrupt:
        pass
    finally:
        if proc.poll() is None:
            proc.terminate()
        err = proc.stderr.read().decode(errors="replace") if proc.stderr else ""
        if err.strip():
            print(err.strip()[-500:], flush=True)
        writer.close()


def main() -> None:
    ap = argparse.ArgumentParser(description="相机帧发布")
    ap.add_argument("--name", required=True, choices=["scene", "wrist", "top"])
    ap.add_argument("--source", required=True,
                    help="test | zmq:<port> | dir:<path> | v4l2:<dev> | mjpeg:<dev>")
    ap.add_argument("--size", default="800x480")
    ap.add_argument("--fps", type=float, default=15.0)
    args = ap.parse_args()
    OUT.mkdir(exist_ok=True)

    # mjpeg:<dev> / auto:<全景|俯视>：MJPEG 直通。相机被拔掉、换口时不退出，等它回来再接上（11-26 换了口两路都没画面）
    if args.source.startswith(("mjpeg:", "auto:")):
        auto = args.source[5:] if args.source.startswith("auto:") else None
        waiting = False
        while True:
            dev = find_auto(auto) if auto else args.source[6:]
            if dev is None or not os.path.exists(dev):
                if not waiting:
                    print(f"[cam_pub] {args.name}：没找到相机，等它接上…", flush=True)
                waiting = True
                time.sleep(2.0)
                continue
            waiting = False
            try:
                v4l2_copy_loop(args.name, dev, args.size, int(args.fps), changed=(lambda d=dev: find_auto(auto) != d) if auto else None)
            except KeyboardInterrupt:
                return
            time.sleep(1.5)

    if args.source == "test":
        test_loop(args.name, args.fps)
        return

    if args.source.startswith("zmq:"):
        zmq_loop(args.name, int(args.source[4:]))
        return

    if args.source.startswith("dir:"):
        src = Path(args.source[4:])
        out = OUT / f"{args.name}.jpg"
        last = None
        while True:
            try:
                files = sorted(src.glob("*.jpg"), key=lambda p: p.stat().st_mtime)
                if files and files[-1] != last:
                    out.write_bytes(files[-1].read_bytes())
                    last = files[-1]
            except OSError:
                pass
            time.sleep(0.1)

    if args.source.startswith("v4l2:"):
        dev = args.source[5:]
        out = OUT / f"{args.name}.jpg"
        # 关键点：
        #  - 用 MJPEG 采集（相机直接吐 JPEG，省掉解码再编码的开销）
        #  - -fflags nobuffer + -flags low_delay 降低启动/中间缓冲
        #  - -q:v 提高压缩比，文件小、传输快
        #  - -update 1 让 image2 反复覆盖同一个文件（而不是编号序列）
        cmd = [
            "ffmpeg", "-hide_banner", "-loglevel", "error",
            "-fflags", "nobuffer", "-flags", "low_delay",
            "-f", "v4l2", "-input_format", "mjpeg",
            "-video_size", args.size, "-framerate", str(args.fps),
            "-i", dev,
            "-vf", f"fps={args.fps}",
            "-f", "image2", "-update", "1", "-q:v", "7",
            "-compression_level", "1",
            str(out),
        ]
        subprocess.run(cmd, check=False)
        return

    raise SystemExit(f"未知来源：{args.source}")


if __name__ == "__main__":
    main()
