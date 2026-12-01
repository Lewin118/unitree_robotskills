# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License 2.0
"""R1-7a + Dex1 kinematics in pure numpy (no Isaac): batched forward kinematics of the composed URDF
(assets/robots/r1-7a-dex1, tools/build_r1_7a_dex1.py) and a damped least-squares IK for the TCP.
Used by the reach analysis (tools/r1_7a_reach.py), the counter layout and the scripted grasps."""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

URDF = Path(os.environ.get("R1_URDF") or Path(__file__).resolve().parents[3] / "assets" / "r1_7a_dex1" / "r1_7a_dex1.urdf")
ARM = ("J1", "J2", "J3", "J4", "J5", "J6", "J7")
#: The base mesh reaches 0.026 m below base_link: that is the mounting face.
BASE_BELOW = 0.026
#: Dex1-1 fingers (the URDF's dex1_finger_joint_[12]: 0 closed .. 0.041 open, pad gap 2 q - 2 mm, measured on the
#: meshes) vs the planner's finger value f (m per finger, the older Dex1's convention: pad gap 2 f + 45.9 mm).
#: Same gap: q = f + 0.02395. The Dex1-1 opens to 80 mm, so f above 0.017 is clipped (was 95 mm at 0.0245).
FINGER_Q_OFFSET, FINGER_Q_MAX = 0.02395, 0.041


def finger_joint(f: float) -> float:
    """Planner finger value -> URDF finger joint value."""
    return min(max(f + FINGER_Q_OFFSET, 0.0), FINGER_Q_MAX)


def finger_value(q: float) -> float:
    """URDF finger joint value -> planner finger value."""
    return q - FINGER_Q_OFFSET


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


class Chain:
    """Serial chain from base_link to one link of a URDF; revolute joints take values, fixed ones none."""

    def __init__(self, urdf: Path, tip: str):
        root = ET.parse(urdf).getroot()
        by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
        steps = []
        link = tip
        while link in by_child:
            j = by_child[link]
            o = j.find("origin")
            xyz = np.array([float(v) for v in (o.get("xyz") if o is not None else "0 0 0").split()])
            rpy = [float(v) for v in (o.get("rpy") if o is not None else "0 0 0").split()]
            axis = j.find("axis")
            lim = j.find("limit")
            steps.append(dict(name=j.get("name"), type=j.get("type"), xyz=xyz, R=_rpy(*rpy),
                              axis=np.array([float(v) for v in axis.get("xyz").split()]) if axis is not None else None,
                              lo=float(lim.get("lower")) if lim is not None else 0.0,
                              hi=float(lim.get("upper")) if lim is not None else 0.0))
            link = j.find("parent").get("link")
        self.steps = steps[::-1]
        self.active = [s for s in self.steps if s["type"] == "revolute"]

    @property
    def limits(self) -> np.ndarray:
        return np.array([[s["lo"], s["hi"]] for s in self.active])

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Batched: q (N, 7) -> positions (N, 3), rotations (N, 3, 3) of the tip in base_link."""
        n = q.shape[0]
        R = np.broadcast_to(np.eye(3), (n, 3, 3)).copy()
        p = np.zeros((n, 3))
        k = 0
        for s in self.steps:
            p = p + R @ s["xyz"]
            R = R @ s["R"]
            if s["type"] == "revolute":
                a = s["axis"] / np.linalg.norm(s["axis"])
                t = q[:, k]
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                Rj = np.eye(3) + np.sin(t)[:, None, None] * K + (1 - np.cos(t))[:, None, None] * (K @ K)
                R = R @ Rj
                k += 1
        return p, R



def _rot_err(R: np.ndarray, Rd: np.ndarray) -> np.ndarray:
    """Axis-angle vector taking R to Rd, in the base frame."""
    E = Rd @ R.T
    v = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2.0
    c = (np.trace(E) - 1.0) / 2.0
    s = np.linalg.norm(v)
    if s < 1e-9:
        return np.zeros(3) if c > 0 else np.pi * np.array([1.0, 0.0, 0.0])
    return v / s * math.atan2(s, c)


class Ik:
    """TCP position + tool axis (and optionally the finger opening direction) by damped least squares, with joint
    limits enforced by clipping; restarts from random seeds when it stalls."""

    def __init__(self, urdf: Path = URDF, tip: str = "tcp"):
        self.chain = Chain(urdf, tip)
        self.lim = self.chain.limits

    def fk1(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        p, R = self.chain.fk(np.asarray(q, float)[None])
        return p[0], R[0]

    def solve(self, pos, tool=(0.0, 0.0, -1.0), finger=None, q0=None, iters=300, tol=1e-3, seeds=12, rng=None):
        """Joint vector putting the TCP at `pos` with Dex1 x along `tool` (and Dex1 y along `finger` when given).
        Returns (q, position error m, angle error rad)."""
        pos, tool = np.asarray(pos, float), np.asarray(tool, float) / np.linalg.norm(tool)
        rng = rng or np.random.default_rng(0)
        mid = self.lim.mean(1)
        best = (None, 1e9, 1e9)
        for k in range(seeds):
            q = np.array(q0, float) if (k == 0 and q0 is not None) else (mid if k == 1 else rng.uniform(self.lim[:, 0], self.lim[:, 1]))
            for _ in range(iters):
                p, R = self.fk1(q)
                ep = pos - p
                x = R[:, 0]
                er = np.cross(x, tool)
                if finger is not None:
                    f = np.asarray(finger, float)
                    f = f - f.dot(tool) * tool
                    f /= np.linalg.norm(f)
                    er = er + np.cross(R[:, 1], f)
                err = np.concatenate([ep, 0.3 * er])
                if np.linalg.norm(ep) < tol and np.linalg.norm(er) < 2e-3:
                    break
                J = np.zeros((6, len(q)))
                for i in range(len(q)):
                    dq = np.zeros(len(q)); dq[i] = 1e-5
                    p2, R2 = self.fk1(q + dq)
                    er2 = np.cross(R2[:, 0], tool)
                    if finger is not None:
                        er2 = er2 + np.cross(R2[:, 1], f)
                    J[:3, i] = (p2 - p) / 1e-5
                    J[3:, i] = 0.3 * (er2 - er) / -1e-5
                lam = 0.02
                q = q + J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), err)
                q = np.clip(q, self.lim[:, 0], self.lim[:, 1])
            p, R = self.fk1(q)
            pe = float(np.linalg.norm(pos - p))
            ae = float(math.acos(max(-1.0, min(1.0, R[:, 0].dot(tool)))))
            if pe + 0.05 * ae < best[1] + 0.05 * best[2]:
                best = (q.copy(), pe, ae)
            if pe < tol and ae < 0.01:
                break
        return best


def frame(tool, finger) -> np.ndarray:
    """Rotation whose columns are the Dex1 axes: x = `tool` (toward the fingertips), y = `finger` (the closing axis,
    made orthogonal to the tool), z = x cross y."""
    x = np.asarray(tool, float) / np.linalg.norm(tool)
    y = np.asarray(finger, float) - np.dot(finger, x) * x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


class PoseIk(Ik):
    """Full 6-D TCP pose (position + rotation) by damped least squares with an analytic Jacobian, seeded from the
    current joints first: consecutive waypoints stay on one branch, so joint interpolation between them is smooth."""

    def __init__(self, urdf: Path = URDF, tip: str = "tcp"):
        super().__init__(urdf, tip)
        self.n = len(self.chain.active)

    def jacobian(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        R = np.eye(3)
        p = np.zeros(3)
        axes, origins = [], []
        k = 0
        for s in self.chain.steps:
            p = p + R @ s["xyz"]
            R = R @ s["R"]
            if s["type"] == "revolute":
                a = s["axis"] / np.linalg.norm(s["axis"])
                axes.append(R @ a)
                origins.append(p.copy())
                t = q[k]
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                R = R @ (np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * (K @ K))
                k += 1
        J = np.zeros((6, self.n))
        for i, (w, o) in enumerate(zip(axes, origins)):
            J[:3, i] = np.cross(w, p - o)
            J[3:, i] = w
        return p, R, J

    def solve_pose(self, pos, Rd, q0=None, iters=200, tol_p=1e-3, tol_r=0.01, seeds=10, rng=None, w_rot=0.25):
        """Joints for TCP at `pos` with rotation `Rd`. Returns (q, position error m, rotation error rad)."""
        pos, Rd = np.asarray(pos, float), np.asarray(Rd, float)
        rng = rng or np.random.default_rng(0)
        best = (None, 1e9, 1e9, 1e9)
        for k in range(seeds):
            if k == 0 and q0 is not None:
                q = np.clip(np.array(q0, float), self.lim[:, 0], self.lim[:, 1])
            else:
                q = rng.uniform(self.lim[:, 0], self.lim[:, 1])
            for _ in range(iters):
                p, R, J = self.jacobian(q)
                e = np.concatenate([pos - p, w_rot * _rot_err(R, Rd)])
                if np.linalg.norm(e[:3]) < tol_p and np.linalg.norm(e[3:]) / w_rot < tol_r:
                    break
                Jw = J.copy()
                Jw[3:] *= w_rot
                dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + 1e-4 * np.eye(6), e)
                q = np.clip(q + np.clip(dq, -0.3, 0.3), self.lim[:, 0], self.lim[:, 1])
            p, R, _ = self.jacobian(q)
            pe, re = float(np.linalg.norm(pos - p)), float(np.linalg.norm(_rot_err(R, Rd)))
            dist = float(np.abs(q - q0).max()) if q0 is not None else 0.0
            score = pe + 0.02 * re + (0.002 * dist)
            if score < best[3]:
                best = (q.copy(), pe, re, score)
            if pe < tol_p and re < tol_r and k == 0:
                break   # the seed's own branch reached it: keep continuity
        return best[0], best[1], best[2]


def joint_margin(q, lim) -> float:
    """Smallest distance to a joint limit, as a fraction of that joint's range."""
    return float(np.min(np.minimum(q - lim[:, 0], lim[:, 1] - q) / (lim[:, 1] - lim[:, 0])))


def solve_pose_roomy(ik: "PoseIk", pos, Rd, seeds: int = 16, rng=None, nominal=None, min_margin: float = 0.06):
    """Like PoseIk.solve_pose from scratch (no seed to stay near). Without `nominal`: of the solutions that reach the
    pose, the one farthest from its joint limits (a grasp that starts with J1 near its stop cannot carry the item
    round). With `nominal` (a natural posture, the ready pose): of those with at least `min_margin` of room, the one
    closest to it, the shoulder and elbow weighted over the wrist - every pose of a task then shares one arm
    configuration, and the moves between them look like reaching, not like the elbow flipping (2026-11-16)."""
    rng = rng or np.random.default_rng(1)
    starts = [] if nominal is None else [np.asarray(nominal, float)]
    starts += [rng.uniform(ik.lim[:, 0], ik.lim[:, 1]) for _ in range(seeds)]
    sols = []
    for q0 in starts:
        q, pe, re = ik.solve_pose(pos, Rd, q0=q0, seeds=1, rng=rng)
        if pe < 2e-3 and re < 0.02:
            sols.append((q, pe, re, joint_margin(q, ik.lim)))
    if not sols:
        return ik.solve_pose(pos, Rd, seeds=8, rng=rng)
    if nominal is None:
        q, pe, re, _ = max(sols, key=lambda x: x[3])
        return q, pe, re
    w = np.array([1.0, 1.0, 1.0, 1.0, 0.9, 0.9, 0.9])    # (the wrist too: a free wrist flipped between poses)
    roomy = [x for x in sols if x[3] >= min_margin] or sols
    q, pe, re, _ = min(roomy, key=lambda x: float(np.sum(w * np.abs(x[0] - nominal))))
    return q, pe, re
