"""用录像里的画面离线跑一遍 belief.stand_check（假机械臂：不动，按要去的位姿从录像里取那一刻的画面）。
时间段里要有一次三眼扫描（手在扫描位停过）。不动机械臂，调两次模型。

    scripts/py scripts/offline/replay_stand_check.py <录制 id> <t0> <t1>
    例：… 1126_200111_episode_74_整理 715 800     # 洗面奶立着 → standing，上端差约 10 cm
        … 1126_202649_episode_75_整理 8 64        # 洗面奶躺着 → lying，差不到 1 cm
"""
import sys, json, glob, os, numpy as np, cv2, time
from r1task.real import belief as B
from r1task.common import kin
ep, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
d = f"state/rec/{ep}/"; rows = [json.loads(l) for l in open(d + "data.jsonl")]
ch = kin.Chain(kin.URDF, "wrist_camera_link")
frames, w = {}, None
for r in rows:
    j = (r.get("real") or {}).get("joints") or []
    if r.get("wrist") is not None: w = r["wrist"]
    if not (t0 <= r["t"] <= t1) or len(j) < 7: continue
    q = np.array([x["q"] for x in j[:7]])
    for k, sw in enumerate(B.SWEEP):
        if np.abs(q - sw).max() < 0.03 and np.abs([x["dq"] for x in j[:7]]).max() < 0.01: frames[k] = (q, w)
class FakeArm:
    payload_kg = 0
    def __init__(self): self._q = None
    def grip(self, *a, **k): return 0.078
    def move(self, q, **k):
        self._k = int(np.argmin([np.abs(np.asarray(q) - sw).max() for sw in B.SWEEP])); self._q = frames[self._k][0]
    def camera(self, q): p, R = ch.fk(np.asarray(q, float)[None]); return p[0], R[0]
    def shot(self, path):
        img = cv2.imread(f"{d}wrist/{frames[self._k][1]:05d}.jpg"); cv2.imwrite(f"{path}.jpg", img)
        return {"q": self._q.round(4).tolist(), "img": cv2.cvtColor(img, cv2.COLOR_BGR2RGB)}
print("录像里找到的视角", sorted(frames))
ts = time.time(); sc = B.stand_check(FakeArm(), "cleanser")
print("stand_check →", {k: sc[k] for k in ("pose", "disc", "xy")}, "看到的", {n: x["pose"] for n, x in sc["det"].items()}, f"{time.time() - ts:.1f} s")
