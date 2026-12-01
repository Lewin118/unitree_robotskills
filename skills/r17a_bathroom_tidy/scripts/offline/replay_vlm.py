"""用录制里的腕部画面重放一次三眼扫描（走当前 settings.segment 的后端），打印每眼看到了什么、杯子拟合、立躺 / 朝向的最终判定。不动机械臂。
   scripts/py scripts/offline/replay_vlm.py <t0> <t1> [第几条录制，默认 -1]"""
import sys, json, glob, os, time
import numpy as np, cv2
from concurrent.futures import ThreadPoolExecutor
from r1task.real import belief as B
from r1task.real.items import INFO
from r1task.common import kin
FILES = sys.argv[2] if sys.argv[1] == "files" else None       # replay_vlm.py files <目录>：目录里的 wl_0..2.jpg，按标准三眼位姿算
d = FILES + "/" if FILES else sorted(glob.glob("state/rec/*/"), key=os.path.getmtime)[int(sys.argv[3]) if len(sys.argv) > 3 else -1]
rows = [] if FILES else [json.loads(l) for l in open(d + "data.jsonl")]
t0, t1 = (0, 0) if FILES else (float(sys.argv[1]), float(sys.argv[2]))
class Arm:
    def camera(self, q):
        ch = kin.Chain(kin.URDF, "wrist_camera_link"); p, R = ch.fk(np.asarray(q, float)[None]); return p[0], R[0]
arm, cam, fing = Arm(), B.Camera.load(), B._fingers()
last, w = {}, None
for r in rows:
    j = (r.get("real") or {}).get("joints") or []
    if "wrist" in r: w = r["wrist"]
    if not (t0 <= r["t"] <= t1) or len(j) < 7: continue
    q = np.array([x["q"] for x in j[:7]]); dq = np.abs([x["dq"] for x in j[:7]]).max()
    for k, sw in enumerate(B.SWEEP):
        if np.abs(q - sw).max() < 0.03 and dq < 0.01: last[k] = (r["t"], q, w)
B.CUP_VIEWS.clear(); B.BOX_PTS.clear()
if FILES:
    last = {k: (0, np.array(B.SWEEP[k], float), None) for k in range(3)}
def one(k):
    t, q, n = last[k]
    img = cv2.imread(f"{d}wl_{k}.jpg" if FILES else f"{d}wrist/{n:05d}.jpg"); cv2.imwrite(str(B.OUT / f"wl_{k}.jpg"), img)
    return B._process(arm, k, {"img": cv2.cvtColor(img, cv2.COLOR_BGR2RGB), "q": q.tolist()}, cam, fing, True)
ts = time.time()
with ThreadPoolExecutor(3) as ex: done = list(ex.map(one, sorted(last)))
print(os.path.basename(d.rstrip("/")), "后端", B.seg_backend(), f"三眼并行 {time.time() - ts:.1f} s")
for k, (det, _) in zip(sorted(last), done):
    for n, x in det.items():
        f = x if x["pose"] == "lying" or "alt" not in x else x["alt"]
        ext = f" 远端 {np.round(f['top'], 3)} 近端 {np.round(f['bottom'], 3)} 长 {f['length']:.3f} 朝外端是头 {f.get('head_out')} 远端拍全 {f.get('top_clean')}" if f.get("top") is not None else f" xy {np.round(x['xy'], 3)}"
        print(f"  视角 {k} {n:11s} {x['pose']:8s}" + (f" iou {x.get('iou')} xy {np.round(x['xy'], 3)}" if n.startswith("cup") else ext))
mem = json.loads(B.MEMORY.read_text())["items"]
for n in ("handwash", "cleanser"):
    obs = [det[n] for det, _ in done if n in det]
    if obs: print(n, "各眼:", [o["pose"] for o in obs], "→", B.decide_pose(n, obs, mem[n].get("base_xy") or mem[n]["xyz"][:2]))
