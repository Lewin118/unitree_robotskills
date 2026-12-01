"""SAM3 常驻服务：模型只加载一次（约 15 s），之后每张图每件物品约 0.4 s。

    python -m r1task.real.seg_server            # 起服务（127.0.0.1:55720）
    from r1task.real.seg_server import segment_remote

请求一行 JSON {"img": 图片路径, "names": [物品名] | null, "out": 结果路径}，掩码打包（packbits）写进 out（pickle），
回一行 {"ok": true}。走文件是因为掩码大（每张 30 万像素）。
"""
from __future__ import annotations

import json
import pickle
import socket
import socketserver
import tempfile
from pathlib import Path

import numpy as np

HOST, PORT = "127.0.0.1", 55720


def pack(cands: dict) -> dict:
    return {n: [(float(s), np.packbits(m)) for s, m in lst] for n, lst in cands.items()}


def unpack(raw: dict, shape) -> dict:
    return {n: [(s, np.unpackbits(m)[:shape[0] * shape[1]].reshape(shape).astype(bool)) for s, m in lst]
            for n, lst in raw.items()}


def alive() -> bool:
    try:
        socket.create_connection((HOST, PORT), timeout=0.3).close()
        return True
    except OSError:
        return False


def segment_remote(img_path, names=None, shape=(480, 640), timeout: float = 120.0, prompts=None,
                   min_score: float = 0.3) -> dict:
    """{物品名（或提示词）: [(score, mask)]}"""
    out = Path(tempfile.gettempdir()) / f"r1seg_{abs(hash(str(img_path))) % 10 ** 8}.pkl"
    with socket.create_connection((HOST, PORT), timeout=timeout) as s:
        s.sendall((json.dumps({"img": str(Path(img_path).resolve()), "names": names, "out": str(out),
                               "prompts": prompts, "min_score": min_score}) + "\n").encode())
        reply = json.loads(s.makefile().readline())
    if not reply.get("ok"):
        raise RuntimeError(f"分割服务出错：{reply}")
    raw = pickle.loads(out.read_bytes())
    out.unlink(missing_ok=True)
    return unpack(raw, shape)


def serve() -> None:
    import cv2

    from ..common.segmenter import ArmSegmenter
    from .items import PROMPTS
    seg = ArmSegmenter()

    class H(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                req = json.loads(self.rfile.readline())
                img = cv2.cvtColor(cv2.imread(req["img"]), cv2.COLOR_BGR2RGB)
                cands = {}
                if req.get("prompts"):              # 直接给提示词（找物品的某个部位：泵头、杯口、刷头……）
                    for p in req["prompts"]:
                        cands[p] = [(s, m) for m, s in seg.instances(img, p, min_score=req.get("min_score", 0.3), max_area=0.6)]
                else:
                    for name in (req.get("names") or list(PROMPTS)):
                        cands[name] = [(s, m) for p in PROMPTS[name] for m, s in seg.instances(img, p, min_score=0.3, max_area=0.6)]
                Path(req["out"]).write_bytes(pickle.dumps(pack(cands)))
                self.wfile.write(b'{"ok": true}\n')
            except Exception as e:      # 一张图坏了不能把服务带倒
                self.wfile.write((json.dumps({"ok": False, "error": repr(e)}) + "\n").encode())

    socketserver.TCPServer.allow_reuse_address = True
    with socketserver.TCPServer((HOST, PORT), H) as srv:
        print(f"[seg_server] SAM3 就绪 {HOST}:{PORT}", flush=True)
        srv.serve_forever()


if __name__ == "__main__":
    serve()
