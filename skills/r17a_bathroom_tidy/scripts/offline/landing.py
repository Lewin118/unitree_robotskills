"""回放量落点补偿：立着放的东西（洗面奶、洗手液）松手那一刻夹点在哪（关节角正解），对比放完后那一眼里量到的落脚点。
得到「下端落在夹点前面多远（lead）、偏左多远（side）」，填进 config/workflow.json。不动机械臂，每条录制调两次模型。

    scripts/py scripts/offline/landing.py <录制 id> [<录制 id> …]      # 不给 = 最近 4 条
"""
import json, glob, os, numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
from r1task.real import belief as B, vlm
from r1task.real.motion import Planner
from r1task.common import kin
from r1task.real.views import TABLE_Z
ch = kin.Chain(kin.URDF, "wrist_camera_link"); cam = B.Camera.load(); P = Planner()
import sys
EPS = sys.argv[1:] or [os.path.basename(d.rstrip("/")) for d in sorted(glob.glob("state/rec/*整理*/"), key=os.path.getmtime)[-4:]]
def jobs(ep):
    d = f"state/rec/{ep}/"; rows = [json.loads(l) for l in open(d + "data.jsonl")]
    g = [(r["t"], r["real"]["gripper"]["q"], np.array([x["q"] for x in r["real"]["joints"][:7]]), np.abs([x["dq"] for x in r["real"]["joints"][:7]]).max())
         for r in rows if (r.get("real") or {}).get("gripper") and len(r["real"].get("joints") or []) >= 7]
    wr, w = {}, None
    for r in rows:
        if r.get("wrist") is not None: w = r["wrist"]
        wr[r["t"]] = w
    out, last, done = [], -99, set()
    ts = np.array([x[0] for x in g])
    for i, (t, qg, q, dq) in enumerate(g):
        j = int(np.searchsorted(ts, t + 0.5))
        if j >= len(g) or t - last < 8: continue
        if qg > 14.6 or g[j][1] - qg < 0.25: continue
        pt = P.tcp(q)[0]                                    # 按松手时夹点在哪分：洗面奶落位 y ≈ -0.07，洗手液 y ≈ -0.17，都在离台面 9~18 cm
        key = None if not (0.08 < pt[2] - TABLE_Z < 0.19) else "cleanser" if -0.115 < pt[1] < -0.02 else "handwash" if -0.25 < pt[1] <= -0.115 else None
        if key is None or key in done: continue
        last = t; done.add(key)
        # 松手之后 3~50 s 里最长的一段静止（手抬着）= 复看那一眼
        best, cur = None, None
        for (t2, _, q2, dq2) in g[j:]:
            if t2 > t + 50: break
            if t2 < t + 3 or dq2 > 0.01 or q2[1] < 0.5: cur = None; continue
            cur = (cur[0], t2, q2) if cur else (t2, t2, q2)
            if best is None or cur[1] - cur[0] > best[1] - best[0]: best = cur
        if best is not None: out.append((ep, d, key, t, q, best, wr[best[0]]))
    return out
def one(job):
    ep, d, key, t, q, (ta, tb, q2), w = job
    p_t, R_t = P.tcp(q); u = np.array([R_t[0, 0], R_t[1, 0]]); u /= np.linalg.norm(u)
    img = cv2.imread(f"{d}wrist/{w:05d}.jpg"); p, R = ch.fk(q2[None]); p, R = p[0], R[0]
    r = vlm.point_items(img)
    if "error" in r or not r[key]["visible"]: return ep[5:11], key, None
    o = r[key]; pts = np.array([o["a"], o["b"]], float)
    foot = cam.to_plane(p, R, pts[np.argmax(pts[:, 1])][None], TABLE_Z)[0][:2]
    e = foot - p_t[:2]
    return ep[5:11], key, {"松手 t": round(t), "夹点": p_t[:2].round(3).tolist(), "夹点离台面": round(p_t[2] - TABLE_Z, 3), "看到的姿态": o["pose"], "落脚点": foot.round(3).tolist(),
                           "沿夹爪朝向 cm": round(float(e @ u) * 100, 1), "横向 cm": round(float(e @ np.array([-u[1], u[0]])) * 100, 1), "落脚点 x": round(float(foot[0]), 3)}
J = [j for ep in EPS for j in jobs(ep)]
with ThreadPoolExecutor(4) as ex:
    for r in ex.map(one, J): print(*r)
