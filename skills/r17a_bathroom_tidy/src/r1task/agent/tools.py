"""机器人能力的唯一出口。LangGraph 图里的节点、DSH（DeepSeek Harness，经 MCP）调的都是这里的函数，
所以两个后端看到的是同一套能力、同一份工作流、同一把锁。

每个函数返回能 JSON 化的 dict。动机械臂的函数都先拿 state/arm.lock：
同一时刻只能有一个 agent（LangGraph 跑一轮 / DSH 里的模型 / 人在看板上点）在动手。
"""
from __future__ import annotations

import contextlib
import fcntl
import json
import os
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
LOCK = ROOT / "state" / "arm.lock"
STOP = ROOT / "state" / "agent.stop"


class Busy(RuntimeError):
    pass


@contextlib.contextmanager
def arm_lock(who: str):
    """拿不到就立刻报错（不排队）：两个 agent 同时动一条臂比谁都没动更糟。"""
    LOCK.parent.mkdir(parents=True, exist_ok=True)
    f = open(LOCK, "a+")
    try:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        f.seek(0)
        raise Busy(f"机械臂正被占用：{f.read().strip() or '另一个进程'}") from None
    f.seek(0)
    f.truncate()
    f.write(f"{who} pid {os.getpid()} since {time.strftime('%T')}")
    f.flush()
    try:
        yield
    finally:
        f.seek(0)
        f.truncate()
        fcntl.flock(f, fcntl.LOCK_UN)
        f.close()


class Robot:
    """一个进程里机械臂、规划器、杯里已有几件，只建一次。"""

    def __init__(self):
        self.arm = self.P = None
        self.held: dict[str, int] = {}
        self.wf: dict = {}
        self.order: list[str] = []
        self.retries = 1

    def configure(self) -> None:
        from r1task.real import tidy_run
        self.wf, self.order, self.retries = tidy_run.configure()

    def ensure(self):
        from r1task.real.motion import Planner
        from r1task.real.pipeline import ensure_arm
        from r1task.real.tidy_run import SETTINGS
        if not self.wf:
            self.configure()
        if self.P is None:
            self.P = Planner()
        self.arm = ensure_arm()
        self.arm.set_speed(float(SETTINGS.get("speed", 0.25)))
        return self.arm


ROBOT = Robot()


# -- 只读 ------------------------------------------------------------------------
def observe() -> dict:
    """看一眼台面（腕部相机扫一圈 + SAM3 + 模型认物品），返回每件东西的姿态 / 位置 / 离原位多远，并更新位置记忆和看板。机械臂会抬起来转三个方向。"""
    from r1task.real.tidy import look, perception
    if perception() == "wrist":
        with arm_lock("observe"):
            s = look(arm=ROBOT.ensure())
    else:
        s = look()
    items = {n: {"pose": e["pose"], "xy": e["xy"], "dist_to_home_cm": round(e["dist_to_home"] * 100, 1),
                 "in_cup": s["inside"].get(n) if e["pose"] == "standing" else None}
             for n, e in s["items"].items()}
    cups = {c: {"xy": e["xy"], "standing": e["standing"]} for c, e in s["cups"].items()}
    missing = [n for n in s["home"] if n not in items and not n.startswith("cup")]
    return {"items": items, "cups": cups, "not_seen": missing}


def world() -> dict:
    """记忆地图（原位）+ 最近一次看到的 + 每件的状态（ok / lying / moved …）。不动机械臂。"""
    d = json.loads((ROOT / "state" / "world.json").read_text())
    return {"status": d.get("status", {}), "home": {n: m["xy"] for n, m in d.get("memory", {}).items()},
            "seen": {n: {"pose": o.get("pose"), "xy": o.get("xy")} for n, o in d.get("observed", {}).items()},
            "plan": d.get("plan", []), "goal": d.get("goal", "")}


def get_workflow() -> dict:
    """当前业务工作流（config/workflow.json）和每件的累计成功率。"""
    from r1task.real import workflow
    return {"workflow": workflow.load(), "stats": workflow.stats()}


def update_workflow(patch: dict, who: str = "agent") -> dict:
    """改工作流：patch 按层合并进 config/workflow.json（settings / items.<名字> / order），校验通过才保存，旧版本留档。"""
    from r1task.real import workflow
    wf = merge(workflow.load(), patch)
    return workflow.save(wf, who=who)


def merge(base: dict, patch: dict) -> dict:
    out = json.loads(json.dumps(base))
    for k, v in (patch or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = merge(out[k], v)
        else:
            out[k] = v
    return out


# -- 动手 ------------------------------------------------------------------------
def cups_home(who: str = "agent") -> dict:
    """两只空杯子摆回记忆里的位置（腕部相机量位置，捏杯壁平移）。"""
    from r1task.real import tidy_run
    with arm_lock(who):
        arm = ROBOT.ensure()
        tidy_run._cups_home(arm, ROBOT.P)
        return {"ok": True, "cups": dict(tidy_run.CUPS)}


def tidy_item(name: str, who: str = "agent") -> dict:
    """整理一件：看 → 整条路规划 → 执行（进杯 / 竖到原位）→ 看图复看。返回 {ok, why, by, …}。"""
    from r1task.real import tidy_run
    from r1task.real.items import HANDLING
    if name not in HANDLING:
        return {"ok": False, "why": f"不认识 {name}，可选：{list(HANDLING)}"}
    from r1task.real.items import INFO
    from r1task.real.world import World
    solo = not who.startswith("langgraph")              # 单件练习也要让看板知道在做哪件、做成没有（整轮时由图来发）
    with arm_lock(who):
        arm = ROBOT.ensure()
        arm = tidy_run._cool(arm)
        ROBOT.arm = arm
        if solo:
            w = World.load()
            w.plan, w.goal = tidy_run.plan_steps([name]), f"单项练习：{INFO[name]['zh']}"
            w.publish()
            w.step(1, "doing")
        try:
            r = tidy_run.do_item(arm, ROBOT.P, name, ROBOT.held)
        except Exception as e:                       # 一件出错不能让手停在半空
            import traceback
            traceback.print_exc()
            r = {"item": name, "ok": False, "why": f"异常：{e}"}
            with contextlib.suppress(Exception):         # 出错时东西可能已经被动过：把它从位置记忆里拿掉，下次用到必须重新看，不许按旧位置再抓
                from r1task.real import belief
                belief.cache_set(name, None)
            if "FOC" in str(e) or "反馈" in str(e):
                raise
            with contextlib.suppress(Exception):
                arm.trim[:] = 0.0                        # 顶着东西没到位时修正量会一路加到上限（11-25 洗面奶：J2 / J4 ±3 Nm），不能带到下一件
            with contextlib.suppress(Exception):
                tidy_run._clear_view(arm)
        tidy_run._log(r)
        if solo:
            w = World.load()
            w.step(1, "done" if r.get("ok") else "failed", f"{INFO[name]['zh']}：{'完成' if r.get('ok') else '没成 —— ' + str(r.get('why'))[:80]}")
            w.goal = f"{INFO[name]['zh']}：{'完成' if r.get('ok') else '没成'}"
            w.publish()
        return r


def park(who: str = "agent") -> dict:
    """收回折叠位并断力（空闲 / 收尾时调；肘关节一直出力会热）。"""
    from r1task.real.pipeline import park as _park
    with arm_lock(who):
        arm = ROBOT.ensure()
        _park(arm)
        return {"ok": True}


def stop_requested() -> bool:
    """看板上点了「停」：做完手上这件就停（不在半空停）。"""
    return STOP.is_file()


def ask_human(question: str, timeout_s: float = 60) -> dict:
    """在看板上挂一个「成了 / 没成」的问题，等人点。"""
    from r1task.real.judge import ask_human as _ask
    a = _ask(question, {}, timeout_s)
    return {"answer": a}


REGISTRY = {f.__name__: f for f in (observe, world, get_workflow, update_workflow, cups_home, tidy_item, park, ask_human)}
