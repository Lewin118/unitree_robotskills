"""把最近一条录制里「放入」那一段的第三视角画面拼成一张图（学习阶段复盘用）：scripts/py scripts/offline/seq.py [起始关键词] → state/review/seq.jpg"""
import glob, json, os, sys, time
import cv2, numpy as np
d = max(glob.glob("state/rec/*/"), key=os.path.getmtime)
meta = json.load(open(d + "meta.json"))
key = sys.argv[1] if len(sys.argv) > 1 else "竖直放入"
t0 = None
for l in open("logs/agent.jsonl").read().splitlines()[-400:]:
    e = json.loads(l)
    if key in e.get("text", "") and e["t"] >= meta["start"]:
        t0 = e["t"] - meta["start"]
rows = [json.loads(l) for l in open(d + "data.jsonl")]
tf = [(r["t"], r["scene"]) for r in rows if r.get("scene") is not None]
if t0 is None:
    t0 = tf[-1][0] - 120
ims = []
for dt in (26, 32, 38, 42, 46, 49, 52, 55, 58, 61, 64, 70):
    t, n = min(tf, key=lambda x: abs(x[0] - (t0 + dt)))
    im = cv2.resize(cv2.imread(f"{d}scene/{n:05d}.jpg")[40:640, 300:1280], (490, 300))
    cv2.putText(im, f"+{dt}s", (6, 22), 0, 0.7, (0, 0, 255), 2)
    ims.append(im)
os.makedirs("state/review", exist_ok=True)
cv2.imwrite("state/review/seq.jpg", np.vstack([np.hstack(ims[i:i + 4]) for i in range(0, 12, 4)]))
print(d, meta.get("result"), round(t0))
