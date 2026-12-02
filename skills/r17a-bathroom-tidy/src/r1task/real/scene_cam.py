"""第三视角相机对到机械臂坐标系：用一张棋盘格做中介。只在分析 / 迭代时当参考用，干活时的感知仍然只靠腕部相机。

    python -m r1task.real.scene_cam state/calib/board        # 目录里是 link.shot() 拍的腕部视角 + scene.jpg

腕部相机的位姿由关节角算出（已标定），从几个位姿看同一张棋盘格 → 角点射线求交得到它们在 base_link 里的三维位置
（不需要知道格子多大、板子多高，反而能把这两个量算出来，当作对腕部标定的独立检验）→ 第三视角对着这些点解位姿。
结果存 config/scene_camera.json。
"""
from __future__ import annotations

import itertools
import json
import sys
from pathlib import Path

import cv2
import numpy as np

from .camera import Camera, triangulate
from .scan import load_glance

OUT = Path(__file__).resolve().parents[3] / "config" / "scene_camera.json"
SB = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY


def partial_corners(img) -> np.ndarray:
    """画面里看得见的棋盘格角点。腕部视角里板子总是被夹爪挡掉一块、还有一部分出画，OpenCV 的整板检测用不了，
    所以直接找「鞍点」：黑白格交叉处的二阶导数行列式是很强的负值，别的地方（边、纹理）不是。亚像素细化后返回。"""
    g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32), (0, 0), 2.0)
    lxx = cv2.Sobel(g, cv2.CV_32F, 2, 0, ksize=3)
    lyy = cv2.Sobel(g, cv2.CV_32F, 0, 2, ksize=3)
    lxy = cv2.Sobel(g, cv2.CV_32F, 1, 1, ksize=3)
    resp = -(lxx * lyy - lxy * lxy)                      # 鞍点处为正
    resp[resp < 0] = 0
    peak = (resp == cv2.dilate(resp, np.ones((11, 11), np.uint8))) & (resp > 0.25 * np.percentile(resp, 99.9))
    ys, xs = np.nonzero(peak)
    h, w = g.shape
    keep = (xs > 8) & (xs < w - 9) & (ys > 8) & (ys < h - 9)
    pts = np.stack([xs[keep], ys[keep]], 1).astype(np.float32)
    if len(pts) < 9:
        return np.zeros((0, 2))
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    pts = cv2.cornerSubPix(gray, pts.reshape(-1, 1, 2), (5, 5), (-1, -1),
                           (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01)).reshape(-1, 2)
    # 真的格子角：周围一圈是 黑-白-黑-白 交替四段
    out = []
    ang = np.linspace(0, 2 * np.pi, 32, endpoint=False)
    for x, y in pts:
        ring = np.array([gray[int(round(y + 6 * np.sin(a))), int(round(x + 6 * np.cos(a)))] for a in ang], float)
        if np.ptp(ring) < 60:
            continue
        b = ring > (ring.max() + ring.min()) / 2
        if int(np.sum(b != np.roll(b, 1))) == 4:
            out.append((x, y))
    return np.array(out) if out else np.zeros((0, 2))


def wrist_points(views, cam: Camera):
    """→ (角点的三维位置 N×3, 每个点的求交残差, 板面高度的初值)。先假设板面水平、扫高度让各视角的投影点对上，再逐点求交。"""
    det = [(v, partial_corners(v["img"])) for v in views]
    det = [(v, c) for v, c in det if len(c) >= 9]

    def cast(h):
        return [cam.to_plane(v["p"], v["R"], c, h) for v, c in det]

    def cost(h):
        P = cast(h)
        d = []
        for a, b in itertools.combinations(range(len(P)), 2):
            D = np.linalg.norm(P[a][:, None, :2] - P[b][None, :, :2], axis=2).min(1)
            d += D[D < 0.008].tolist()
        return (np.mean(d) if len(d) > 20 else 1.0), len(d)

    hs = np.arange(-0.03, 0.12, 0.002)
    h0 = min(hs, key=lambda h: cost(h)[0])
    P = cast(h0)
    # 并查集：不同视角里落在同一处（< 7 mm）的角点是同一个
    nodes = [(i, k) for i, p in enumerate(P) for k in range(len(p))]
    xy = np.array([P[i][k][:2] for i, k in nodes])
    parent = list(range(len(nodes)))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    for a in range(len(nodes)):
        near = np.nonzero(np.linalg.norm(xy - xy[a], axis=1) < 0.005)[0]
        for b in near:
            if nodes[b][0] != nodes[a][0]:
                parent[find(a)] = find(b)
    groups = {}
    for a in range(len(nodes)):
        groups.setdefault(find(a), []).append(nodes[a])
    pts, res = [], []
    for g in groups.values():
        if len({i for i, _ in g}) < 3 or len({i for i, _ in g}) != len(g):
            continue
        o, d = [], []
        for i, k in g:
            p, dirs = cam.rays(det[i][0]["p"], det[i][0]["R"], det[i][1][k][None])
            o.append(p)
            d.append(dirs[0])
        x, r = triangulate(o, d)
        pts.append(x)
        res.append(r)
    return np.array(pts), np.array(res), float(h0), len(det)


def fit_lattice(pts: np.ndarray):
    """三维点 → 平面上的规则网格：原点 o、两个基向量 a b（长度 = 格子边长）、每个点的整数下标。"""
    c = pts.mean(0)
    _, _, Vt = np.linalg.svd(pts - c)
    n = Vt[2] * (1 if Vt[2][2] > 0 else -1)
    e1, e2 = Vt[0], np.cross(n, Vt[0])
    uv = np.stack([(pts - c) @ e1, (pts - c) @ e2], 1)
    D = np.linalg.norm(uv[:, None] - uv[None], axis=2)
    np.fill_diagonal(D, 9)
    s = float(np.median(D.min(1)))
    # 最近邻方向（模 90°）定网格的朝向
    nb = [(uv[j] - uv[i]) for i in range(len(uv)) for j in np.nonzero(D[i] < 1.25 * s)[0]]
    ang = np.array([np.arctan2(v[1], v[0]) for v in nb])
    th = np.angle(np.mean(np.exp(4j * ang))) / 4
    A = np.array([[np.cos(th), np.sin(th)], [-np.sin(th), np.cos(th)]])
    g = uv @ A.T
    ij = np.round((g - g[0]) / s).astype(int)
    for _ in range(3):                                   # 最小二乘细化 原点 / 基向量，再重新取整
        M = np.column_stack([np.ones(len(ij)), ij])
        coef, *_ = np.linalg.lstsq(M, uv, rcond=None)
        o2, a2, b2 = coef
        ij = np.round(np.linalg.solve(np.column_stack([a2, b2]), (uv - o2).T).T).astype(int)
    ij -= ij.min(0)
    M = np.column_stack([np.ones(len(ij)), ij])
    coef, *_ = np.linalg.lstsq(M, pts, rcond=None)       # 直接在三维里拟合
    o, a, b = coef
    fit_err = np.linalg.norm(M @ coef - pts, axis=1)
    return o, a, b, ij, n, fit_err


def solve_scene(scene_img, o, a, b, shape_ij):
    """第三视角：整板角点 ↔ 网格点，试各种对应方式（行列互换 / 翻转），内参只估焦距和一个径向畸变。"""
    g = cv2.cvtColor(scene_img, cv2.COLOR_BGR2GRAY)
    ni, nj = shape_ij
    best = None
    for size in {(ni, nj), (nj, ni)}:
        ok, c = cv2.findChessboardCornersSB(g, size, flags=SB)
        if not ok:
            continue
        c = c.reshape(-1, 2).astype(np.float32)
        cols, rows = size
        idx = [(r, k) for r in range(rows) for k in range(cols)]          # 检测结果按行排，每行 cols 个
        h, w = g.shape
        for swap, fi, fj in itertools.product((False, True), (False, True), (False, True)):
            obj = []
            for r, k in idx:
                i, j = (r, k) if swap else (k, r)
                if i >= ni or j >= nj:
                    obj = None
                    break
                i, j = (ni - 1 - i if fi else i), (nj - 1 - j if fj else j)
                obj.append(o + i * a + j * b)
            if obj is None:
                continue
            obj = np.array(obj, np.float32)
            # 平面点做内参标定要用板子自己的坐标（z = 0）
            flat = np.array([[np.dot(p - o, a) / np.dot(a, a), np.dot(p - o, b) / np.dot(b, b), 0] for p in obj], np.float32) * float(np.linalg.norm(a))
            K0 = np.array([[w, 0, w / 2], [0, w, h / 2], [0, 0, 1]], float)
            fl = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO |
                  cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
            _, K, dist, _, _ = cv2.calibrateCamera([flat], [c], (w, h), K0, None, flags=fl)
            ok2, rvec, tvec = cv2.solvePnP(obj.astype(np.float64), c.astype(np.float64), K, dist)
            proj = cv2.projectPoints(obj.astype(np.float64), rvec, tvec, K, dist)[0].reshape(-1, 2)
            err = float(np.sqrt(np.mean(np.sum((proj - c) ** 2, 1))))
            R = cv2.Rodrigues(rvec)[0]
            pos = (-R.T @ tvec).ravel()
            cand = {"K": K, "dist": dist.ravel(), "rvec": rvec.ravel(), "tvec": tvec.ravel(), "err": err, "pos": pos,
                    "right": R[0], "corners": c, "obj": obj}
            if best is None or err < best[0]["err"] - 1e-6:
                best = [cand]
            elif abs(err - best[0]["err"]) < 0.3:
                best.append(cand)
    return best


def project(calib: dict, pts) -> np.ndarray:
    return cv2.projectPoints(np.asarray(pts, float).reshape(-1, 3), np.array(calib["rvec"]), np.array(calib["tvec"]),
                             np.array(calib["K"]), np.array(calib["dist"]))[0].reshape(-1, 2)


def load() -> dict:
    return json.loads(OUT.read_text())


def main(folder: str) -> None:
    cam = Camera.load()
    views = load_glance(folder)
    pts, res, h0, n_views = wrist_points(views, cam)
    print(f"腕部：{n_views} 个视角里找到棋盘格，{len(pts)} 个角点至少被三个视角看到；求交残差 中位 {np.median(res) * 1000:.1f} mm，最大 {res.max() * 1000:.1f} mm")
    good = res < max(0.004, 3 * np.median(res))
    o, a, b, ij, n, fit = fit_lattice(pts[good])
    for _ in range(3):                                   # 误检的点（纸盒上的字、杂物）不在网格上：剔掉再拟合
        keep = fit < 0.004
        if keep.all():
            break
        good[np.nonzero(good)[0][~keep]] = False
        o, a, b, ij, n, fit = fit_lattice(pts[good])
    ni, nj = ij.max(0) + 1
    print(f"网格：{ni} × {nj} 个内角点，边长 {np.linalg.norm(a) * 1000:.2f} / {np.linalg.norm(b) * 1000:.2f} mm，两轴夹角 "
          f"{np.degrees(np.arccos(np.dot(a, b) / np.linalg.norm(a) / np.linalg.norm(b))):.2f}°；点到理想网格 中位 {np.median(fit) * 1000:.1f} mm，最大 {fit.max() * 1000:.1f} mm")
    print(f"板面：中心高度 z = {(o + (ni - 1) / 2 * a + (nj - 1) / 2 * b)[2]:+.4f} m，法向和竖直方向差 {np.degrees(np.arccos(abs(n[2]))):.2f}°")
    scene = cv2.imread(str(Path(folder) / "scene.jpg"))
    cands = solve_scene(scene, o, a, b, (int(ni), int(nj)))
    if not cands:
        raise SystemExit("第三视角里没找到整张棋盘格，或者腕部没覆盖到整张板")
    # 旋转 180° 的两种对应拟合得一样好：用「机械臂底座应该出现在画面里它实际在的位置」来挑
    cands = [c for c in cands if c["pos"][2] > o[2] + 0.05]         # 镜像的对应方式拟合得一样好，但相机会落到板面下面
    # 转 180° 的两种对应拟合得一样好。用格子的黑白来分：同一个格子中心，在腕部画面里和在第三视角里应该同为黑或同为白。
    centres = np.array([o + (i + 0.5) * a + (j + 0.5) * b for i in range(int(ni) - 1) for j in range(int(nj) - 1)])
    sg = cv2.cvtColor(scene, cv2.COLOR_BGR2GRAY)

    def agree(c) -> float:
        uv_s = cv2.projectPoints(centres, c["rvec"], c["tvec"], c["K"], c["dist"])[0].reshape(-1, 2)
        best_r = 0.0
        for v in views:
            uv_w = cam.project(v["p"], v["R"], centres)
            wg = cv2.cvtColor(v["img"], cv2.COLOR_BGR2GRAY)
            ok = (uv_w[:, 2] > 0) & (uv_w[:, 0] > 5) & (uv_w[:, 0] < wg.shape[1] - 5) & (uv_w[:, 1] > 5) & (uv_w[:, 1] < wg.shape[0] - 5) & \
                 (uv_s[:, 0] > 5) & (uv_s[:, 0] < sg.shape[1] - 5) & (uv_s[:, 1] > 5) & (uv_s[:, 1] < sg.shape[0] - 5)
            if ok.sum() < 20:
                continue
            w_ = wg[uv_w[ok, 1].astype(int), uv_w[ok, 0].astype(int)].astype(float)
            s_ = sg[uv_s[ok, 1].astype(int), uv_s[ok, 0].astype(int)].astype(float)
            r = float(np.corrcoef(w_, s_)[0, 1])
            best_r = r if abs(r) > abs(best_r) else best_r
        return best_r

    for c in cands:
        c["agree"] = agree(c)
    print("候选相机位置 / 黑白一致性", [(c["pos"].round(2).tolist(), round(c["agree"], 2)) for c in cands])
    c = max(cands, key=lambda c: c["agree"])
    calib = {"K": c["K"].tolist(), "dist": c["dist"].tolist(), "rvec": c["rvec"].tolist(), "tvec": c["tvec"].tolist(),
             "size": [scene.shape[1], scene.shape[0]], "reproj_rms_px": round(c["err"], 2), "cam_pos_base": c["pos"].round(4).tolist(), "parity_agreement": round(c["agree"], 2),
             "board": {"origin": o.tolist(), "a": a.tolist(), "b": b.tolist(), "shape": [int(ni), int(nj)],
                       "square_mm": round(float((np.linalg.norm(a) + np.linalg.norm(b)) / 2 * 1000), 2)},
             "source": str(folder), "note": "只作分析参考：相机被碰过就要重做"}
    OUT.write_text(json.dumps(calib, indent=1))
    print(f"第三视角：焦距 {c['K'][0, 0]:.0f} px，k1 {c['dist'][0]:+.3f}，重投影 RMS {c['err']:.2f} px，相机在 base_link 的 {c['pos'].round(3)}（{len(cands)} 个候选）")
    vis = scene.copy()
    for p in project(calib, c["obj"]):
        cv2.circle(vis, (int(p[0]), int(p[1])), 4, (0, 255, 0), 1)
    ax = project(calib, [[0, 0, -0.022], [-0.15, 0, -0.022], [0, 0.15, -0.022], [0, 0, 0.13]])
    for k, col, name in ((1, (0, 0, 255), "-x"), (2, (0, 200, 0), "+y"), (3, (255, 0, 0), "+z")):
        cv2.arrowedLine(vis, tuple(ax[0].astype(int)), tuple(ax[k].astype(int)), col, 2)
        cv2.putText(vis, name, tuple(ax[k].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    cv2.imwrite(str(Path(folder) / "scene_check.jpg"), vis)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "state/calib/board")


def check_map(mem_path="state/memory/stage1.json", out="state/memory/stage1_scene_check.jpg", table_z: float = -0.022) -> str:
    """把记忆地图（腕部相机建的）画到第三视角的当前画面上：每件物品一个落在台面上的圈 + 一根到顶高的竖线。
    圈套在物品底上、线顶在物品顶上，说明位置对；这是给人和 agent 看的核对图，第三视角不参与建图。"""
    from dashboard.frame_io import read_frame

    from .items import INFO
    calib = load()
    img = cv2.imdecode(np.frombuffer(read_frame(Path("frames/scene.jpg")), np.uint8), cv2.IMREAD_COLOR)
    mem = json.loads(Path(mem_path).read_text())["items"]
    for name, it in mem.items():
        col = tuple(int(INFO[name]["color"][i:i + 2], 16) for i in (5, 3, 1))
        x, y = it.get("base_xy") or it["xyz"][:2]
        if it.get("inside"):
            x, y = it["xyz"][:2]                         # 杯里的东西画它自己露出来那截的位置
        r = it.get("base_r") or max(it.get("width", 0.04), 0.015) / 2
        if it.get("inside"):
            r = 0.008
        ring = project(calib, [[x + r * np.cos(a), y + r * np.sin(a), table_z] for a in np.linspace(0, 2 * np.pi, 24)]).astype(np.int32)
        cv2.polylines(img, [ring], True, col, 2)
        top = project(calib, [[x, y, table_z], [x, y, it.get("z_top") or 0.1]]).astype(int)
        cv2.line(img, tuple(top[0]), tuple(top[1]), col, 2)
        cv2.circle(img, tuple(top[1]), 5, col, -1)
        cv2.putText(img, INFO[name]["zh"] if False else name, (int(top[1][0]) + 8, int(top[1][1])), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
    cv2.imwrite(out, img)
    return out


def recalibrate_with_arm(out_dir="state/calib/arm_tip") -> dict:
    """第三视角相机被挪动之后重新定外参，不用棋盘格：合拢的夹爪指尖当靶点。
    机械臂把指尖送到工作区上方十几个位置（正运动学给三维坐标），每个位置和「手臂让开」的参考帧做差找到黑色指尖在画面里的位置，
    内参沿用原来的，solvePnP 只解外参（原外参作初值）。

        python -m r1task.real.scene_cam arm
    """
    import shutil
    import time

    from dashboard.frame_io import read_frame

    from .motion import Planner
    from .pipeline import ensure_arm
    old = load()
    K, dist = np.array(old["K"]), np.array(old["dist"])
    P, arm = Planner(), ensure_arm()
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    def frame():
        time.sleep(0.9)
        return cv2.imdecode(np.frombuffer(read_frame(Path("frames/scene.jpg")), np.uint8), cv2.IMREAD_COLOR)

    arm.grip(0.0)
    arm.move(np.array([1.35, 0.20, 0.0, 0.20, 0.0, -0.30, 0.0]))
    ref = frame()
    obj, pix, vis = [], [], None
    # 夹爪尽量放平（俯角小）：相机近似俯视时，指尖才是沿伸出方向最远的黑点；俯 45° 时腕部相机盒会比指尖更「远」（11-24 认错过）
    for z in (0.30, 0.21):
        for x, y in ((-0.24, -0.24), (-0.31, -0.16), (-0.33, -0.04), (-0.25, 0.0), (-0.24, 0.14), (-0.31, 0.1), (-0.22, 0.26), (-0.30, 0.22)):
            q = next((qq for qq in (P.reach([x, y, z], pt) for pt in (12, 20, 30)) if qq is not None), None)
            if q is None:
                continue
            arm.move(q)
            img = frame()
            pts = P.gripper_points(q, 0.0)
            tip, root = pts[16:24].mean(0), pts[0:8].mean(0)
            g = project(old, [root, tip])
            d = (g[1] - g[0]) / np.linalg.norm(g[1] - g[0])
            dark = (cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) < 75) & (cv2.absdiff(img, ref).max(2) > 35)
            dark = cv2.morphologyEx(dark.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
            n, lab, stats, cen = cv2.connectedComponentsWithStats(dark)
            near = [k for k in range(1, n) if stats[k, cv2.CC_STAT_AREA] > 400 and np.linalg.norm(cen[k] - g[1]) < 260]
            if not near:
                continue
            k = max(near, key=lambda k: stats[k, cv2.CC_STAT_AREA])
            vv, uu = np.nonzero(lab == k)
            s = np.stack([uu, vv], 1) @ d
            sel = s >= np.percentile(s, 99.3)
            uv = np.array([uu[sel].mean(), vv[sel].mean()])
            obj.append(tip)
            pix.append(uv)
            vis = img.copy() if vis is None else vis
            cv2.circle(vis, (int(uv[0]), int(uv[1])), 6, (0, 0, 255), 2)
            cv2.circle(img, (int(uv[0]), int(uv[1])), 6, (0, 0, 255), 2)
            cv2.imwrite(str(out_dir / f"{len(obj):02d}.jpg"), img)
    arm.move(np.zeros(7), tol=0.08)
    obj, pix = np.array(obj), np.array(pix)
    np.savez(out_dir / "points.npz", obj=obj, pix=pix)
    ok, rvec, tvec = cv2.solvePnP(obj, pix, K, dist, np.array(old["rvec"]).reshape(3, 1), np.array(old["tvec"]).reshape(3, 1), useExtrinsicGuess=True)
    e0 = np.linalg.norm(cv2.projectPoints(obj, rvec, tvec, K, dist)[0].reshape(-1, 2) - pix, axis=1)
    inl = np.arange(len(obj))
    for _ in range(4):                                  # 指尖没找准的点（被挡 / 出画）逐轮扔掉再解
        keep = np.nonzero(e0 < max(6.0, 2.5 * np.median(e0[inl])))[0]
        if len(keep) < 6 or len(keep) == len(inl):
            break
        inl = keep
        ok, rvec, tvec = cv2.solvePnP(obj[inl], pix[inl], K, dist, rvec, tvec, useExtrinsicGuess=True)
        e0 = np.linalg.norm(cv2.projectPoints(obj, rvec, tvec, K, dist)[0].reshape(-1, 2) - pix, axis=1)
    err = np.linalg.norm(cv2.projectPoints(obj, rvec, tvec, K, dist)[0].reshape(-1, 2) - pix, axis=1)
    R = cv2.Rodrigues(rvec)[0]
    new = {**old, "rvec": rvec.ravel().tolist(), "tvec": tvec.ravel().tolist(), "reproj_rms_px": round(float(np.sqrt((err[inl] ** 2).mean())), 2),
           "cam_pos_base": (-R.T @ tvec.ravel()).round(4).tolist(), "source": f"{out_dir}（夹爪指尖 {len(inl)}/{len(obj)} 点，{time.strftime('%F %T')}）"}
    shutil.copy(OUT, OUT.with_name(f"scene_camera_before_{time.strftime('%m%d_%H%M')}.json"))
    OUT.write_text(json.dumps(new, indent=1, ensure_ascii=False))
    print(f"{len(inl)}/{len(obj)} 点，重投影 {new['reproj_rms_px']} px，各点误差 {err.round(1).tolist()}，相机位置 {old['cam_pos_base']} → {new['cam_pos_base']}")
    return new
