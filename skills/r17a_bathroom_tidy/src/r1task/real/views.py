"""扫描视角：给定相机位置和注视点，解出关节角，并检查整条臂离台面 / 物品区够远。"""
from __future__ import annotations

import math

import numpy as np

from ..common import kin
from .scene import SCENE

#: base_link 坐标系：z 朝上，工作区在 -x 一侧。台面高度 = 指尖轻触量到的（2026-11-20，motion.probe_down）；
#: 底座安装面按网格在 base_link 下 26 mm，差 4 mm。
TABLE_Z = float(SCENE["table_z"])          # config/scene.json
#: 物品区（没建图之前按「这里可能立着 22 cm 高的东西」处理）
ITEM_ZONE_X = -0.24
ITEM_ZONE_TOP = 0.24
LOW_CLEAR = 0.07          # 其他地方离台面的最小高度
REACH_BOX = {"x": (-0.60, 0.30), "y": (-0.45, 0.45), "z_max": 0.75}

_CHECK_LINKS = ("Link2", "Link3", "Link4", "Link5", "Link6", "Link7", "dex1_base_link", "wrist_camera_link",
                "dex1_finger_link_1", "dex1_finger_link_2", "tcp")


def look_at(cam_pos, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """相机旋转（world 约定：x 朝前 y 朝左 z 朝上），从 cam_pos 看向 target。"""
    x = np.asarray(target, float) - cam_pos
    x /= np.linalg.norm(x)
    y = np.cross(up, x)
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


class Views:
    def __init__(self):
        self.ik = kin.PoseIk(kin.URDF, "tcp")
        self.cam = kin.Chain(kin.URDF, "wrist_camera_link")
        self.links = [kin.Chain(kin.URDF, n) for n in _CHECK_LINKS]
        # 相机相对 TCP 的固定变换
        z = np.zeros((1, 7))
        pt, Rt = self.ik.chain.fk(z)
        pc, Rc = self.cam.fk(z)
        self.R_tc = Rt[0].T @ Rc[0]
        self.p_tc = Rt[0].T @ (pc[0] - pt[0])

    def points(self, q) -> np.ndarray:
        """臂上的检查点（各 link 原点 + 相邻原点的中点）。"""
        q = np.asarray(q, float)[None]
        pts = [c.fk(q[:, :len(c.active)])[0][0] for c in self.links]
        mids = [(a + b) / 2 for a, b in zip(pts[:6], pts[1:7])]
        return np.array(pts + mids)

    def clear(self, q, table_z: float = TABLE_Z) -> bool:
        for p in self.points(q):
            if not (REACH_BOX["x"][0] < p[0] < REACH_BOX["x"][1] and REACH_BOX["y"][0] < p[1] < REACH_BOX["y"][1]
                    and p[2] < REACH_BOX["z_max"]):
                return False
            if p[2] < table_z + (ITEM_ZONE_TOP if p[0] < ITEM_ZONE_X else LOW_CLEAR):
                return False
        return True

    def path_clear(self, qa, qb, step: float = 0.05, table_z: float = TABLE_Z) -> bool:
        n = max(2, int(np.abs(np.asarray(qb) - qa).max() / step) + 1)
        return all(self.clear(qa + (qb - qa) * t, table_z) for t in np.linspace(0, 1, n))

    def solve(self, cam_pos, target, q0, max_travel: float = 2.5):
        """相机放在 cam_pos 看向 target 的关节角；到不了 / 会碰 / 要绕大圈就返回 None。"""
        Rc = look_at(np.asarray(cam_pos, float), target)
        R_tcp = Rc @ self.R_tc.T
        p_tcp = np.asarray(cam_pos, float) - R_tcp @ self.p_tc
        q, pe, re = self.ik.solve_pose(p_tcp, R_tcp, q0=q0, seeds=6)
        if q is None or pe > 4e-3 or re > 0.03:
            return None
        lim = self.ik.lim
        if np.any(q < lim[:, 0] + 0.06) or np.any(q > lim[:, 1] - 0.06):
            return None
        if np.abs(q - q0).max() > max_travel or not self.clear(q):
            return None
        return q
