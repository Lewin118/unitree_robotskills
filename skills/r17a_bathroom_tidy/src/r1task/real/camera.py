"""腕部相机模型（针孔 + 径向畸变）和它相对 wrist_camera_link 的安装修正。标定结果存 config/wrist_camera.json。"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
CALIB = ROOT / "config" / "wrist_camera.json"
#: link 轴（x 朝前、y 朝左、z 朝上）-> 光学轴（z 朝前、x 朝右、y 朝下）
LINK_TO_OPTICAL = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def rodrigues(r) -> np.ndarray:
    r = np.asarray(r, float)
    a = np.linalg.norm(r)
    if a < 1e-12:
        return np.eye(3)
    k = r / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * (K @ K)


class Camera:
    def __init__(self, fx=384.0, fy=384.0, cx=320.0, cy=240.0, k1=0.0, k2=0.0, rot=(0, 0, 0), pos=(0, 0, 0),
                 size=(640, 480)):
        self.fx, self.fy, self.cx, self.cy, self.k1, self.k2 = fx, fy, cx, cy, k1, k2
        self.rot, self.pos = np.asarray(rot, float), np.asarray(pos, float)     # 安装修正（link 系里的小转动 / 平移）
        self.size = tuple(size)

    @classmethod
    def load(cls, path: Path = CALIB) -> "Camera":
        return cls(**json.loads(Path(path).read_text())["camera"]) if Path(path).is_file() else cls()

    def save(self, path: Path = CALIB, **info) -> None:
        d = {"camera": {"fx": self.fx, "fy": self.fy, "cx": self.cx, "cy": self.cy, "k1": self.k1, "k2": self.k2,
                        "rot": self.rot.tolist(), "pos": self.pos.tolist(), "size": list(self.size)}, **info}
        Path(path).write_text(json.dumps(d, indent=1))

    # link 位姿（FK）-> 光学系位姿
    def optical(self, p_link, R_link):
        R = np.asarray(R_link) @ rodrigues(self.rot)
        return np.asarray(p_link) + np.asarray(R_link) @ self.pos, R @ LINK_TO_OPTICAL.T

    def project(self, p_link, R_link, pts) -> np.ndarray:
        """世界点 -> 像素 (u, v) 和深度。"""
        p, Ro = self.optical(p_link, R_link)
        c = (np.atleast_2d(pts) - p) @ Ro
        z = c[:, 2]
        x, y = c[:, 0] / z, c[:, 1] / z
        r2 = x * x + y * y
        d = 1 + self.k1 * r2 + self.k2 * r2 * r2
        return np.stack([self.fx * x * d + self.cx, self.fy * y * d + self.cy, z], 1)

    def rays(self, p_link, R_link, uv):
        """像素 -> 世界系里的射线（起点, 单位方向）。去畸变用迭代。"""
        p, Ro = self.optical(p_link, R_link)
        uv = np.atleast_2d(np.asarray(uv, float))
        xd, yd = (uv[:, 0] - self.cx) / self.fx, (uv[:, 1] - self.cy) / self.fy
        x, y = xd.copy(), yd.copy()
        for _ in range(8):
            r2 = x * x + y * y
            d = 1 + self.k1 * r2 + self.k2 * r2 * r2
            x, y = xd / d, yd / d
        dirs = np.stack([x, y, np.ones_like(x)], 1) @ Ro.T
        return p, dirs / np.linalg.norm(dirs, axis=1, keepdims=True)

    def to_plane(self, p_link, R_link, uv, z_plane: float) -> np.ndarray:
        """像素的射线和水平面 z = z_plane 的交点。"""
        p, d = self.rays(p_link, R_link, uv)
        t = (z_plane - p[2]) / d[:, 2]
        return p + d * t[:, None]


def triangulate(origins, dirs) -> tuple[np.ndarray, float]:
    """多条射线的最小二乘交点和平均垂距。"""
    A, b = np.zeros((3, 3)), np.zeros(3)
    for o, d in zip(origins, dirs):
        M = np.eye(3) - np.outer(d, d)
        A += M
        b += M @ o
    x = np.linalg.solve(A, b)
    res = float(np.mean([np.linalg.norm((np.eye(3) - np.outer(d, d)) @ (x - o)) for o, d in zip(origins, dirs)]))
    return x, res
