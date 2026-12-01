"""用一次扫描自标定腕部相机：各视角的相机位姿由关节角 FK 给出，SIFT 匹配成多视角轨迹，
联合优化内参（f、主点、径向畸变）、安装修正（小转动 + 平移）和各轨迹的三维点。

    python -m r1task.real.calibrate state/scan/s1
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

from ..common import kin
from .camera import Camera, triangulate


def load_views(folder) -> list[dict]:
    chain = kin.Chain(kin.URDF, "wrist_camera_link")
    views = []
    for js in sorted(Path(folder).glob("*.json")):
        m = json.loads(js.read_text())
        img = cv2.imread(str(js.with_name(js.stem + ".jpg")))
        p, R = chain.fk(np.array(m["q"])[None])
        views.append({"name": js.stem, "img": img, "q": np.array(m["q"]), "p": p[0], "R": R[0]})
    return views


def gripper_mask(views) -> np.ndarray:
    """夹爪在画面里不动：各视角间亮度几乎不变且偏暗的像素。返回可用区域（255）。"""
    g = np.stack([cv2.cvtColor(v["img"], cv2.COLOR_BGR2GRAY).astype(np.float32) for v in views])
    static = (g.std(0) < 14) & (g.mean(0) < 90)
    static = cv2.dilate(static.astype(np.uint8), np.ones((15, 15), np.uint8))
    return np.where(static > 0, 0, 255).astype(np.uint8)


def tracks(views, mask, min_views: int = 2) -> list[dict]:
    sift = cv2.SIFT_create(nfeatures=3000, contrastThreshold=0.02)
    feats = [sift.detectAndCompute(cv2.cvtColor(v["img"], cv2.COLOR_BGR2GRAY), mask) for v in views]
    bf = cv2.BFMatcher(cv2.NORM_L2)
    parent = {}

    def find(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for i in range(len(views)):
        for j in range(i + 1, len(views)):
            if feats[i][1] is None or feats[j][1] is None:
                continue
            m = bf.knnMatch(feats[i][1], feats[j][1], k=2)
            back = bf.knnMatch(feats[j][1], feats[i][1], k=1)
            good = [a for a, b in m if a.distance < 0.75 * b.distance and back[a.trainIdx][0].trainIdx == a.queryIdx]
            if len(good) < 12:
                continue
            # 对极几何筛一遍（畸变没标之前阈值放宽）：错配进了轨迹会把整个标定带偏
            pa = np.array([feats[i][0][a.queryIdx].pt for a in good])
            pb = np.array([feats[j][0][a.trainIdx].pt for a in good])
            _, inl = cv2.findFundamentalMat(pa, pb, cv2.FM_RANSAC, 3.0, 0.999)
            if inl is None or inl.sum() < 12:
                continue
            for a, ok in zip(good, inl.ravel()):
                if ok:
                    parent[find((i, a.queryIdx))] = find((j, a.trainIdx))
    groups = {}
    for node in list(parent):
        groups.setdefault(find(node), []).append(node)
    out = []
    for nodes in groups.values():
        vs = [n[0] for n in nodes]
        if len(nodes) >= min_views and len(set(vs)) == len(vs):       # 一个视角里只能出现一次
            out.append({v: np.array(feats[v][0][k].pt) for v, k in nodes})
    return out


def solve(views, trs, f0: float, level: int = 1):
    """level 0：只有 f；1：f + k1 + 安装转动；2：再放开主点、fy、k2、安装平移。

    三维点不进优化变量：每组相机参数下各轨迹直接用射线三角化（变量投影），未知数只剩相机这十来个。"""
    vi = np.array([v for tr in trs for v in tr])
    ti = np.array([k for k, tr in enumerate(trs) for _ in tr])
    uv = np.array([p for tr in trs for p in tr.values()])
    P, R = np.array([v["p"] for v in views]), np.array([v["R"] for v in views])
    free = np.zeros(12, bool)
    free[[0] + ([4, 6, 7, 8] if level >= 1 else []) + ([1, 2, 3, 5, 9, 10, 11] if level >= 2 else [])] = True
    base = np.array([f0, f0, 320, 240, 0, 0, 0, 0, 0, 0, 0, 0], float)
    eye = np.eye(3)

    def unpack(x):
        c = base.copy()
        c[free] = x
        if not free[1]:
            c[1] = c[0]
        return Camera(fx=c[0], fy=c[1], cx=c[2], cy=c[3], k1=c[4], k2=c[5], rot=c[6:9], pos=c[9:12])

    def points(c):
        o, d = np.zeros((len(uv), 3)), np.zeros((len(uv), 3))
        for v in range(len(views)):
            s = vi == v
            if s.any():
                o[s], d[s] = c.rays(P[v], R[v], uv[s])
        M = eye[None] - d[:, :, None] * d[:, None, :]
        A, b = np.zeros((len(trs), 3, 3)), np.zeros((len(trs), 3))
        np.add.at(A, ti, M)
        np.add.at(b, ti, np.einsum("nij,nj->ni", M, o))
        return np.linalg.solve(A + 1e-9 * eye, b[:, :, None])[:, :, 0]

    def resid(x):
        c = unpack(x)
        X = points(c)
        r = np.zeros((len(uv), 2))
        for v in range(len(views)):
            s = vi == v
            if s.any():
                r[s] = c.project(P[v], R[v], X[ti[s]])[:, :2] - uv[s]
        return np.concatenate([np.nan_to_num(r, nan=50.0, posinf=50.0, neginf=-50.0).clip(-50, 50).ravel(), c.pos / 0.01])

    sol = least_squares(resid, base[free], loss="soft_l1", f_scale=1.5, x_scale=np.array(
        [50, 50, 20, 20, 0.05, 0.05, 0.02, 0.02, 0.02, 0.005, 0.005, 0.005])[free], max_nfev=200)
    c = unpack(sol.x)
    err = np.linalg.norm(resid(sol.x)[:2 * len(uv)].reshape(-1, 2), axis=1)
    return c, points(c), err, ti


def main(folder: str) -> None:
    views = load_views(folder)
    mask = gripper_mask(views)
    cv2.imwrite(str(Path(folder).parent / "gripper_mask.png"), mask)
    trs = tracks(views, mask)
    print(f"{len(views)} 个视角，{len(trs)} 条轨迹，{sum(len(t) for t in trs)} 个观测")
    best = None
    for level in (0, 1, 2):
        for f0 in (260.0, 340.0, 440.0):
            c, X, err, ti = solve(views, trs, f0, level)
            print(f"L{level} f0={f0:.0f}: fx {c.fx:.1f} fy {c.fy:.1f} c ({c.cx:.1f},{c.cy:.1f}) k1 {c.k1:+.3f} k2 {c.k2:+.3f} "
                  f"rot {np.degrees(c.rot).round(2)} deg pos {(c.pos * 1000).round(1)} mm | 重投影 中位 {np.median(err):.2f} px "
                  f"90% {np.percentile(err, 90):.2f} px")
            if level == 1 and (best is None or np.median(err) < np.median(best[2])):
                best = (c, X, err, ti)
    c, X, err, ti = best
    # 剔掉错配的轨迹（任一观测差 8 px 以上）再解一遍：重复纹理（牙膏上的点阵）会配错
    for _ in range(2):
        keep = [k for k in range(len(trs)) if err[ti == k].max() < 8.0]
        trs = [trs[k] for k in keep]
        c, X, err, ti = solve(views, trs, c.fx, 1)
        print(f"剔外点后 {len(trs)} 条轨迹: f {c.fx:.1f} k1 {c.k1:+.3f} rot {np.degrees(c.rot).round(2)} deg | "
              f"重投影 中位 {np.median(err):.2f} px 90% {np.percentile(err, 90):.2f} px")
    good = np.array([np.median(err[ti == k]) < 3.0 for k in range(len(X))])
    Xg = X[good]
    print(f"内点轨迹 {good.sum()} / {len(X)}；点云范围 x {Xg[:, 0].min():.3f}..{Xg[:, 0].max():.3f} "
          f"y {Xg[:, 1].min():.3f}..{Xg[:, 1].max():.3f} z {Xg[:, 2].min():.3f}..{Xg[:, 2].max():.3f}")
    c.save(reproj_median_px=float(np.median(err)), tracks=int(good.sum()), source=str(folder))
    np.save(Path(folder).parent / "points.npy", Xg)
    print("已存 config/wrist_camera.json")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "state/scan/s1")
