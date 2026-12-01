"""真机链路：往 slow_move 的指令 FIFO 写关节目标，从 state/arm.json 读反馈，从 frames/wrist.jpg 取图。

串口只有 slow_move 一个进程在用（scripts/start_arm.sh 起），这里不碰串口。
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

import numpy as np

from dashboard.frame_io import read_frame

from ..common import kin
from .gravity import Gravity

ROOT = Path(__file__).resolve().parents[3]
FIFO = ROOT / "state" / "arm.cmd"
STATE = ROOT / "state" / "arm.json"
FRAME = ROOT / "frames" / "wrist.jpg"

#: slow_move 的关节限位（URDF）和它自己留的边距：超出的目标会被它裁掉，这里先裁好，等到位时才对得上
LIMITS = np.array([[-2.723, 2.723], [0.0, 3.1416], [-0.349, 3.491], [0.0, 3.1415],
                   [-2.269, 2.269], [-0.785, 0.785], [-1.571, 1.571]])
LIMIT_MARGIN = 0.05
#: 折叠静止位：J2 / J4 贴着下限位，断电 / 失力也不会掉
REST_Q = np.array([0.0, 0.05, 0.0, 0.05, 0.0, -0.61, 0.0])
#: 位置刚度（厂商示例的默认值；25 时 J2 约 1 Nm 的静摩擦会留下 0.04 rad 的误差）和前馈修正量的上限
KP, TRIM_MAX = 60.0, 3.0
#: 阻尼。原来 1.5（kp 从 25 提到 60 时没跟着提，位置环欠阻尼）。11-25 用 50 Hz trace 实测：关节匀速转时有一个频率跟转速成正比的
#: 速度波动（约 101 Hz·每 rad/s，电机 / 减速器自带的），kd 1.5 → 4.5 把它压掉约四成，静止时不增加噪声；再加到 6 收益很小、力矩抖动变大。
KD = 4.5
#: 夹爪 = 总线上的 7 号电机，读数是电机系 rad（2026-11-20 低力矩爬到两端堵转量的）：
#: 5.40 两指并拢，15.80 张到头；Dex1-1 的夹口 0 .. 80 mm，中间按线性算。
#: 电机断电重启后零位会变（11-30：两端变成 -6.98 / 3.40，行程没变；程序让它合到 4.9、张到 15.5，它顶在张开限位上一动不动，
#: 整轮每件都「抓空」）。所以这两个数是「回零之后」的读数：控制端每次起来先 RealArm.home_gripper() 张到头定零位（slow_move 的 go 指令）。
GRIP_CLOSED, GRIP_OPEN, GRIP_MAX_GAP = 5.40, 15.80, 0.080
GRIP_KP = 4.0
#: 回零时堵转的夹力（和当初量两端时一样的低力矩）、最后那一小段之前先退回多少（rad）
HOME_FORCE, HOME_BACKOFF = 0.30, 0.6
#: 驱动温度到这个数就不再动（2026-11-20：肘关节在 FOC 里连续撑了三个多小时到 68°C，同一时段出现母线欠压）
TEMP_STOP = 72



def plan_timing(pts, v: float, dt: float = 0.04, a_max: float = 0.6, smooth_s: float = 0.2) -> np.ndarray:
    """一串关节点 → 按 dt 采样的轨迹 (N, 7)，首尾静止。
    · 路程按「最大关节行程」算，沿路速度 ≤ v、加减速 ≤ a_max（rad/s²）；
    · 拐角（方向突变）处提前减速：突变越大越慢（急转弯全速过去就是一下冲击）；方向是在 ±4 cm 行程的窗口上量的，不受逐点求解的小抖动影响；
    · 最后做一次 smooth_s 宽的滑动平均：加速度连续（S 形起停），拐角被磨圆（偏离原路径 ≤ 过弯速度 × smooth_s / 8，约 1~2 mm）。"""
    P = [np.asarray(pts[0], float)]
    for p in pts[1:]:
        if np.abs(np.asarray(p, float) - P[-1]).max() > 1e-6:
            P.append(np.asarray(p, float))
    P = np.array(P)
    if len(P) < 2:
        return np.repeat(P, 2, 0)
    cum = np.concatenate([[0.0], np.cumsum(np.abs(np.diff(P, axis=0)).max(1))])
    S = float(cum[-1])
    n = max(8, int(math.ceil(S / 0.004)))
    sg = np.linspace(0.0, S, n + 1)
    ds = S / n
    Q = np.stack([np.interp(sg, cum, P[:, j]) for j in range(P.shape[1])], 1)
    k = max(1, min(int(round(0.04 / ds)), n // 2))
    h = k * ds
    Qp = np.pad(Q, ((k, k), (0, 0)), mode="edge")
    c = np.abs((Qp[2 * k:] - Qp[k:-k]) - (Qp[k:-k] - Qp[:-2 * k])).max(1) / h          # 窗口前后方向差（最大分量）
    c[:k] = c[-k:] = 0.0                                                             # 起点 / 终点本来就是静止的
    vlim = np.minimum(v, np.minimum(np.sqrt(a_max * h / np.maximum(c, 1e-9)), a_max * smooth_s / np.maximum(c, 1e-9)))
    vlim[0] = vlim[-1] = 0.0
    for i in range(1, n + 1):                                                        # 加速度限制：前向 + 反向各扫一遍
        vlim[i] = min(vlim[i], math.sqrt(vlim[i - 1] ** 2 + 2 * a_max * ds))
    for i in range(n - 1, -1, -1):
        vlim[i] = min(vlim[i], math.sqrt(vlim[i + 1] ** 2 + 2 * a_max * ds))
    t = np.concatenate([[0.0], np.cumsum(2 * ds / (vlim[:-1] + vlim[1:]))])
    tk = np.append(np.arange(0.0, t[-1], dt), t[-1])
    sk = np.interp(tk, t, sg)
    q = np.stack([np.interp(sk, sg, Q[:, j]) for j in range(Q.shape[1])], 1)
    w = max(1, int(round(smooth_s / dt)))
    if w > 1:
        qp = np.pad(q, ((w - 1, w - 1), (0, 0)), mode="edge")
        q = np.stack([np.convolve(qp[:, j], np.ones(w) / w, mode="valid") for j in range(q.shape[1])], 1)
    q[0], q[-1] = P[0], P[-1]
    return q


class RealArm:
    def __init__(self, speed: float = 0.10, max_age_s: float = 0.5):
        self.speed = speed
        self.max_age_s = max_age_s
        self.tcp_chain = kin.Chain(kin.URDF, "tcp")
        self.cam_chain = kin.Chain(kin.URDF, "wrist_camera_link")
        self.gravity = Gravity()
        self.payload_kg = 0.0
        self.trim = np.zeros(7)             # 重力前馈的修正量（Nm），move() 里自适应
        self._send(f"v {speed}")
        self._send(f"k {KP}")
        self._send(f"kd {KD}")

    # -- 链路 ---------------------------------------------------------------
    def _send(self, line: str) -> None:
        if not FIFO.exists():
            raise RuntimeError("没有指令 FIFO：先跑 scripts/start_arm.sh")
        fd = os.open(FIFO, os.O_WRONLY | os.O_NONBLOCK)     # 没有读端（控制端没起）时立刻报错而不是卡住
        try:
            os.write(fd, (line + "\n").encode())
        finally:
            os.close(fd)

    def raw_state(self) -> dict:
        """状态文件的内容。控制端原地覆盖它：首尾序号（n / n2）不一致就是撞上了写，重读。"""
        for _ in range(30):
            try:
                d = json.loads(STATE.read_text())
                if d.get("n") == d.get("n2"):
                    return d
            except (OSError, json.JSONDecodeError):
                pass
            time.sleep(0.005)
        raise RuntimeError("读不到 state/arm.json")

    def state(self) -> dict:
        """最新反馈；太旧（控制端停了）或有故障就抛错。"""
        d = self.raw_state()
        age = time.time() - d["t"]
        if age > self.max_age_s:
            raise RuntimeError(f"关节反馈已 {age:.1f} s 没更新：控制端停了？")
        j = d["joints"]
        bad = [i + 1 for i, x in enumerate(j) if x["mode"] != 1 or x["timeout"] or int(str(x["err"]), 0)]
        if bad:
            raise RuntimeError(f"关节 {bad} 不在 FOC / 有故障：{[j[i - 1] for i in bad]}")
        temp = np.array([x.get("temp", 0) for x in j])
        if temp.max() >= TEMP_STOP:
            raise RuntimeError(f"关节 {int(temp.argmax()) + 1} 驱动 {temp.max()}°C，过热：回折叠位、stop_arm.sh --release 断力降温")
        return {"q": np.array([x["q"] for x in j]), "dq": np.array([x["dq"] for x in j]),
                "tau": np.array([x["tau"] for x in j]), "t": d["t"], "temp": temp,
                "volt": np.array([x.get("volt", 0) for x in j])}

    @property
    def q(self) -> np.ndarray:
        return self.state()["q"]

    def set_speed(self, speed: float) -> None:
        self.speed = speed
        self._send(f"v {speed}")

    def move(self, q_goal, speed: float | None = None, settle_s: float = 0.3, tol: float = 0.05,
             trim: bool = True) -> np.ndarray:
        """七个关节同起同停走到 q_goal（余弦速度曲线，speed = 峰值 rad/s）。返回到位后的实测关节角。

        前馈 = 目标位姿的重力力矩 + 修正量 self.trim。重力模型对 J2 / J4 少算（实测稳态差到 0.09 rad），
        所以到位后把残余误差折成力矩（kp × 误差）加进 trim 再发一次；trim 记着给后面的动作用。
        trim=False：只用现有修正量、不更新（轻触探测时用，否则它会顶着接触面加力）。"""
        if speed is not None and speed != self.speed:
            self.set_speed(speed)
        goal = np.clip(np.asarray(q_goal, float), LIMITS[:, 0] + LIMIT_MARGIN, LIMITS[:, 1] - LIMIT_MARGIN)
        q0 = self.q
        dur = max(0.35, math.pi / 2 * float(np.abs(goal - q0).max()) / self.speed)
        # 手里有东西时把它的重量算上
        self.gravity.payload = self.payload_kg
        tau_g = self.gravity.torque(goal)

        def send():
            self._send("j " + " ".join(f"{v:.4f}" for v in goal) + " " + " ".join(f"{v:.3f}" for v in tau_g + self.trim))

        def settled(wait_s: float) -> dict:
            t_end = time.time() + wait_s
            while True:
                s = self.state()
                if np.abs(s["dq"]).max() < 0.03 and (time.time() > t_end or np.abs(s["q"] - goal).max() < 0.004):
                    return s
                if time.time() > t_end + 3.0:
                    return s
                time.sleep(0.04)

        send()
        time.sleep(dur)
        s = settled(0.3)
        if trim:
            for _ in range(3):
                e = goal - s["q"]
                if np.abs(e).max() < 0.010:
                    break
                self.trim = np.clip(self.trim + 0.5 * KP * e, -TRIM_MAX, TRIM_MAX)
                send()
                time.sleep(0.4)
                s = settled(0.4)
        if np.abs(s["q"] - goal).max() > tol:
            raise RuntimeError(f"没到位：误差 {np.round(s['q'] - goal, 3)}，修正量 {np.round(self.trim, 2)}")
        time.sleep(settle_s)
        return self.q

    def follow(self, qs, tol: float = 0.05, trim: bool = True, settle_s: float = 0.05, min_step: float = 0.06) -> np.ndarray:
        """连续走一串关节点（直线路径之类），中间不停：整条路先做时间参数化（见 plan_timing），一次传给 slow_move，
        由它按自己的时钟用三次样条回放（指令 tb / tp / tg）；只在最后一个点上到位 + 修正。
        之前是这边以 25 Hz 连发流式指令 s：每条指令落在控制端哪个 20 ms 周期里不固定，速度忽快忽慢；拐角处也不减速（11-25 操作者：有异响、一顿一顿）。
        路上实测和指令差太多（被挡住 / 顶到东西）就原地停下并抛「没到位」。"""
        pts = [self.q] + [np.clip(np.asarray(q, float), LIMITS[:, 0] + LIMIT_MARGIN, LIMITS[:, 1] - LIMIT_MARGIN) for q in qs]
        if len(pts) < 2:
            return self.q
        if sum(float(np.abs(b_ - a_).max()) for a_, b_ in zip(pts[:-1], pts[1:])) < 0.03:
            return self.move(pts[-1], settle_s=settle_s, tol=tol, trim=trim)
        dt = 0.04
        traj = plan_timing(pts, float(self.speed), dt)
        self.gravity.payload = self.payload_kg
        idx = np.unique(np.r_[np.arange(0, len(traj), 4), len(traj) - 1])     # 重力力矩每 4 个点算一次，中间线性插
        tg = np.array([self.gravity.torque(traj[i]) for i in idx])
        taus = np.stack([np.interp(np.arange(len(traj)), idx, tg[:, j]) for j in range(7)], 1) + self.trim
        lines = ["tb"] + ["tp " + " ".join(f"{x:.4f}" for x in q) + " " + " ".join(f"{x:.3f}" for x in tau) for q, tau in zip(traj, taus)]
        lines.append(f"tg {dt} {len(traj)}")
        self._send_many(lines)
        t0, T = time.time(), dt * (len(traj) - 1)
        while True:
            t = time.time() - t0
            if t >= T:
                break
            time.sleep(min(0.1, T - t))
            st = self.state()                                # 故障 / 过热 / 反馈断了在这里抛
            want = traj[min(len(traj) - 1, int((time.time() - t0) / dt))]
            if np.abs(st["q"] - want).max() > 0.16:          # 跟不上：被挡住了
                self._send("j " + " ".join(f"{x:.4f}" for x in st["q"]))
                raise RuntimeError(f"没到位：路上被挡住，误差 {np.round(st['q'] - want, 3)}")
        t_end = time.time() + 0.5                            # 放完：等停稳。已经到位就不再补一段（少一次停顿）
        while True:
            st = self.state()
            if np.abs(st["dq"]).max() < 0.03 or time.time() > t_end:
                break
            time.sleep(0.03)
        if np.abs(st["q"] - pts[-1]).max() < (0.010 if trim else tol):
            time.sleep(settle_s)
            return self.q
        return self.move(pts[-1], settle_s=settle_s, tol=tol, trim=trim)

    def _send_many(self, lines: list[str]) -> None:
        """一次发很多行：按整行拼成不超过 4000 字节的块写（管道对 ≤ 4096 字节的写是原子的，不会和别的进程的指令串行）。"""
        if not FIFO.exists():
            raise RuntimeError("没有指令 FIFO：先跑 scripts/start_arm.sh")
        fd = os.open(FIFO, os.O_WRONLY | os.O_NONBLOCK)
        try:
            chunk = b""
            for ln in [*lines, None]:
                b_ = b"" if ln is None else (ln + "\n").encode()
                if ln is None or len(chunk) + len(b_) > 4000:
                    for _ in range(400):
                        try:
                            os.write(fd, chunk)
                            break
                        except BlockingIOError:              # 管道满了：等控制端读走
                            time.sleep(0.005)
                    else:
                        raise RuntimeError("指令管道一直是满的：控制端卡住了？")
                    chunk = b""
                chunk += b_
        finally:
            os.close(fd)

    # -- 夹爪 ----------------------------------------------------------------
    def gripper_state(self) -> dict:
        g = self.raw_state().get("gripper")
        if g is None:
            raise RuntimeError("状态里没有夹爪：7 号电机没应答？")
        if int(str(g["err"]), 0):
            self._send("gc")                # 欠压之类的故障会锁存：清一次再看
            time.sleep(0.4)
            g = self.raw_state().get("gripper")
            if int(str(g["err"]), 0):
                raise RuntimeError(f"夹爪电机故障 {g}")
        return g

    def home_gripper(self) -> float:
        """夹爪回零：张到头堵转，把那里定成 GRIP_OPEN，返回零位偏移（标定读数 = 电机读数 + 偏移）。约 3~10 s，手里有东西会掉。

        先用大一点的力快走到头，退回一小段，再用量标定时的低力矩慢慢顶上去读数（力越大限位被顶得越开，读数偏大）。
        张开这头不怕两指之间有东西；合拢那头会被夹着的东西挡住，所以不用它定零位。"""
        def stall(target: float, force: float, timeout_s: float) -> float:
            self._send(f"gl {force / GRIP_KP:.4f}")
            self._send(f"g {target:.3f}")
            t0, hist = time.time(), []
            while time.time() - t0 < timeout_s:
                time.sleep(0.05)
                hist.append(self.gripper_state()["q"])
                if abs(hist[-1] - target) < 0.05 or (len(hist) > 10 and abs(hist[-1] - hist[-10]) < 0.005):
                    break
            time.sleep(0.2)
            return self.gripper_state()["q"]

        g = self.gripper_state()
        if "zeroed" not in g:
            raise RuntimeError("控制端是旧版本（不认夹爪零位）：按 docs/development.zh.md 重新打补丁、编译 slow_move")
        span = GRIP_OPEN - GRIP_CLOSED
        self._send(f"gk {GRIP_KP} 0.05")
        self._send("gv 4.0")
        top = stall(g["q"] + span + 2.0, 0.8, 15.0)
        stall(top - HOME_BACKOFF, 0.5, 3.0)
        top = stall(top + 2.0, HOME_FORCE, 6.0)
        zero = GRIP_OPEN - (top - float(self.gripper_state().get("zero", 0.0)))
        self._send(f"go {zero:.4f}")
        for _ in range(40):
            time.sleep(0.05)
            g = self.gripper_state()
            if g.get("zeroed") and abs(g["zero"] - zero) < 1e-3:
                return zero
        raise RuntimeError("夹爪零位没设上：控制端没应答 go 指令")

    def _zeroed(self) -> dict:
        """夹爪状态；这次控制端起来之后还没回过零就先回零（否则读数、目标都是错的）。"""
        g = self.gripper_state()
        if not g.get("zeroed"):
            self.home_gripper()
            g = self.gripper_state()
        return g

    @property
    def gap(self) -> float:
        """两指夹口（m）。"""
        return (self._zeroed()["q"] - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED) * GRIP_MAX_GAP

    def grip(self, gap_m: float, force: float = 0.6, speed: float = 4.0, timeout_s: float = 6.0) -> float:
        """夹口走到 gap_m 或者堵转（夹到东西 / 到头）为止，返回最后的夹口。

        force = 堵转时的封顶力矩（电机读数的单位）。下发位置最多超前实测 force / GRIP_KP（rad）。
        刻度（2026-11-20 实测）：空载运行摩擦 0.06，起动要 0.15~0.2；各物品要多大见 items.GRIP_FORCE。"""
        target = GRIP_CLOSED + min(max(gap_m, -0.004), GRIP_MAX_GAP) / GRIP_MAX_GAP * (GRIP_OPEN - GRIP_CLOSED)
        self._zeroed()
        self._send(f"gk {GRIP_KP} 0.05")
        self._send(f"gl {force / GRIP_KP:.4f}")
        self._send(f"gv {speed}")
        self._send(f"g {target:.3f}")
        t0, hist = time.time(), []
        while time.time() - t0 < timeout_s:
            time.sleep(0.05)
            q = self.gripper_state()["q"]
            hist.append(q)
            if abs(q - target) < 0.08:
                break
            if len(hist) > 8 and abs(hist[-1] - hist[-8]) < 0.01:      # 0.4 s 没动：堵转
                break
        return self.gap

    def grasp(self, force: float = 0.5, speed: float = 2.0) -> float:
        """合拢到夹住为止（夹口到 0 就是抓空了），返回夹口。"""
        return self.grip(-0.004, force=force, speed=speed)

    def squeeze(self, force: float) -> float:
        """已经夹着的时候改夹力（不松开）。"""
        self._send(f"gl {force / GRIP_KP:.4f}")
        time.sleep(0.5)
        return self.gap

    def open(self, gap_m: float = GRIP_MAX_GAP - 0.002) -> float:
        return self.grip(gap_m)

    def gripper_off(self) -> None:
        self._send("g off")

    def park(self) -> None:
        """空闲：整条臂断力。只有折叠位能这么做（J2 / J4 靠在下限位上，断力不会掉）。
        在 FOC 里「停着」肘关节也一直在出 4~6 Nm，放几个小时会烧到 68°C —— 不动的时候就断力。"""
        if np.abs(self.q - REST_Q).max() > 0.12:
            raise RuntimeError("不在折叠位，不能断力")
        self._send("r")

    # -- 运动学 --------------------------------------------------------------
    def tcp(self, q=None):
        p, R = self.tcp_chain.fk(np.asarray(self.q if q is None else q, float)[None])
        return p[0], R[0]

    def camera(self, q=None):
        """腕部相机在 base_link 里的位姿（"world" 约定：x 朝前、y 朝左、z 朝上）。"""
        p, R = self.cam_chain.fk(np.asarray(self.q if q is None else q, float)[None])
        return p[0], R[0]

    # -- 相机 ----------------------------------------------------------------
    def grab(self, wait_s: float = 2.0):
        """这一刻之后写出的一帧（RGB）。"""
        import cv2
        t0 = time.time()
        while time.time() - t0 < wait_s:
            try:
                fresh = FRAME.stat().st_mtime > t0 + 0.05
            except OSError:
                fresh = False
            data = read_frame(FRAME) if fresh else None
            if data is not None:
                img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                if img is not None:
                    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            time.sleep(0.01)
        raise RuntimeError("腕部相机没有新帧：cam_pub 没在跑？")

    def shot(self, path) -> dict:
        """拍一张并连同关节角 / 相机位姿存下来（path 不带扩展名）。"""
        import cv2
        time.sleep(0.15)
        img = self.grab()
        q = self.q
        p, R = self.camera(q)
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(f"{path}.jpg", cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        meta = {"q": q.round(4).tolist(), "cam_p": p.round(4).tolist(), "cam_R": R.round(5).tolist(), "t": time.time()}
        Path(f"{path}.json").write_text(json.dumps(meta))
        return {**meta, "img": img}
