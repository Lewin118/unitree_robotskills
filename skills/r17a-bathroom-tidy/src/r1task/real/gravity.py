"""重力补偿力矩：URDF 里各 link 的质量 / 质心 → 势能对关节角的梯度。底座竖直安装（base_link z 朝上）。"""
from __future__ import annotations

import xml.etree.ElementTree as ET

import numpy as np

from ..common import kin

G = 9.81


class Gravity:
    def __init__(self, urdf=kin.URDF, payload_kg: float = 0.0):
        root = ET.parse(urdf).getroot()
        self.bodies = []        # (chain to the link, mass, com in the link frame)
        for link in root.findall("link"):
            inertial = link.find("inertial")
            if inertial is None or link.get("name") == "base_link":
                continue
            m = float(inertial.find("mass").get("value"))
            o = inertial.find("origin")
            com = np.array([float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()])
            if m > 0:
                self.bodies.append((kin.Chain(urdf, link.get("name")), m, com))
        self.tcp = kin.Chain(urdf, "tcp")
        self.payload = payload_kg

    def energy(self, q: np.ndarray) -> np.ndarray:
        """q (N, 7) -> 势能 (N,)"""
        u = np.zeros(q.shape[0])
        for chain, m, com in self.bodies:
            n = len(chain.active)
            p, R = chain.fk(q[:, :n])
            u += m * G * (p + R @ com)[:, 2]
        if self.payload:
            u += self.payload * G * self.tcp.fk(q)[0][:, 2]
        return u

    def torque(self, q) -> np.ndarray:
        """保持 q 不动需要的关节力矩（Nm）。"""
        q = np.asarray(q, float)
        h = 1e-4
        qs = np.repeat(q[None], 14, 0)
        for i in range(7):
            qs[2 * i, i] += h
            qs[2 * i + 1, i] -= h
        u = self.energy(qs)
        return (u[0::2] - u[1::2]) / (2 * h)

    @property
    def mass(self) -> float:
        return sum(m for _, m, _ in self.bodies)
