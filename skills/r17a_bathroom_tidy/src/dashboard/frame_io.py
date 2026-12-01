"""相机帧文件的读写：原地覆盖 + 帧尾校验，不建临时文件、不 rename。

为什么不用「写临时文件再 rename」：有的机器上 rename 偶尔会把发起它的进程挂起几十秒，
每秒 30 帧地 rename 风险太大。所以帧直接写进同一个文件，
JPEG 后面跟 12 字节帧尾（魔数 + 长度 + CRC32）；读端校验不过就是撞上了写，重读。
JPEG 解码器和浏览器都忽略 EOI 之后的字节，带着帧尾的文件照样能直接打开。
"""
from __future__ import annotations

import os
import struct
import time
import zlib
from pathlib import Path

MAGIC = b"R1FR"
TAIL = 12


class FrameWriter:
    def __init__(self, path: Path):
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        self.fd = os.open(path, os.O_WRONLY | os.O_CREAT, 0o664)
        self.size = -1

    def write(self, jpeg: bytes) -> None:
        data = jpeg + MAGIC + struct.pack("<II", len(jpeg), zlib.crc32(jpeg))
        os.pwrite(self.fd, data, 0)
        if len(data) != self.size:
            os.ftruncate(self.fd, len(data))
            self.size = len(data)

    def close(self) -> None:
        os.close(self.fd)


def read_frame(path: Path, tries: int = 4) -> bytes | None:
    """最新一帧 JPEG（不含帧尾）；文件不存在 / 一直校验不过返回 None。没有帧尾的旧式文件原样返回。"""
    for _ in range(tries):
        try:
            data = Path(path).read_bytes()
        except OSError:
            return None
        if len(data) > TAIL and data[-TAIL:-8] == MAGIC:
            n, crc = struct.unpack("<II", data[-8:])
            if n == len(data) - TAIL and zlib.crc32(data[:n]) == crc:
                return data[:n]
        elif MAGIC not in data[-64:] and data[:3] == b"\xff\xd8\xff" and data[-2:] == b"\xff\xd9":
            return data
        time.sleep(0.003)
    return None
