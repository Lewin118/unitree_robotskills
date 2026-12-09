"""整理业务的 LangGraph 工作流。图的形状固定，业务参数全在 config/workflow.json（顺序、每件的参数、重试、复看方式），
看板「流程」里改、或 `python -m r1task.agent tune "一句话"` 让模型改（校验通过才落盘）。

    prepare ──► choose ──► act ──► review ──┐
                  ▲  │                       │ retry（同一件再来）
                  │  └──► finish ──► END     │
                  └──────────── next ◄───────┘

    prepare  读工作流、两只杯子先归位（settings.cups_first）
    choose   挑下一件：rule = 按工作流顺序；llm = 模型看世界模型挑（说明理由，只能从剩下的里挑）
    act      tools.tidy_item：看 → 整条路规划 → 执行 → 看图复看
    review   成了 → 下一件；没成 → 重试 / 排到最后 / 放弃（llm 模式由模型在允许的选项里选，并说明理由）
    finish   收回断力、写总结

每进一个节点都写 state/agent_graph.json（看板的流程图据此高亮）和思考链路。
"""
from __future__ import annotations

import json
import time
import uuid
from typing import TypedDict

from langgraph.checkpoint.memory import InMemorySaver
from langgraph.graph import END, START, StateGraph

from r1task.real.items import INFO
from r1task.real.world import MEMORY, NO_MEMORY, World, say

from . import tools
from .llm import structured

GRAPH_JSON = tools.ROOT / "state" / "agent_graph.json"
LABEL = {"prepare": "准备", "choose": "选下一件", "act": "执行", "review": "复盘", "finish": "收尾"}
STAGE = {"prepare": "reason", "choose": "reason", "act": "execute", "review": "verify", "finish": "verify"}
NO_RETRY = ("杯子", "没立着", "倒立")              # 这些原因重试也没用（要人或别的步骤先处理）
LATER = ("没看到", "规划不出来")                     # 可能被别的东西挡着 / 压着：排到最后再试


def recover_options(why: str, attempt: int, retries: int, queue_left: bool, deferred_before: bool) -> list[str]:
    """一件没做成之后能选什么（按优先级排，规则模式取第一个；llm 模式由模型在里面挑）。纯函数，tests/test_offline.py 里有用例。

    retry    同一件重新看、重新做
    later    排到最后（等别的东西归位、台面腾出来）；每件只排一次
    give_up  放弃这件

    · 动作没做成（抓空、掉了、没立住…）：重试到 retries 次。
    · 「没看到 / 规划不出来」：还有别的件就先做别的；已经是最后一件了就原地重看重试，最多到第 3 次 ——
      记忆地图上明明有的东西不能看一眼就不管了（操作者 11-25）。
    · 杯子倒了 / 没立着 / 东西倒立：重试也没用，要人或别的步骤先处理。规划不出来的原因里也会提到杯子
      （「去夹时手会碰到杯子」），那是规划问题，不算在这里。
    """
    later = any(k in why for k in LATER)
    hopeless = any(k in why for k in NO_RETRY) and not later
    options = []
    if not hopeless and ((not later and attempt <= retries) or (later and not queue_left and attempt <= max(retries, 2))):
        options.append("retry")
    if later and not deferred_before and queue_left:
        options.append("later")
    return [*options, "give_up"]


class TidyState(TypedDict, total=False):
    run_id: str
    backend: str
    reason: str               # "rule" | "llm"
    names: list[str]
    queue: list[str]
    current: str | None
    attempt: int
    again: list[str]
    results: list[dict]
    last: dict
    route: str
    note: str


# -- 看板上的实时状态 -------------------------------------------------------------------
class Trace:
    def __init__(self):
        self.d = {"run_id": None, "active": None, "item": None, "backend": None, "reason": None, "history": [], "t": time.time(),
                  "nodes": [{"id": k, "label": v} for k, v in LABEL.items()],
                  "edges": [["prepare", "choose", ""], ["choose", "act", "还有"], ["choose", "finish", "做完 / 停"],
                            ["act", "review", ""], ["review", "act", "重试"], ["review", "choose", "下一件"]],
                  "done": False}

    def write(self) -> None:
        self.d["t"] = time.time()
        GRAPH_JSON.write_text(json.dumps(self.d, ensure_ascii=False))       # 原地写（不 rename，见 dashboard/frame_io.py）

    def enter(self, node: str, state: TidyState) -> None:
        self.d.update(active=node, item=state.get("current"), run_id=state.get("run_id"), backend=state.get("backend"),
                      reason=state.get("reason"), done=False)
        self.d["history"].append({"node": node, "item": state.get("current"), "t": time.time(), "summary": ""})
        self.d["history"] = self.d["history"][-60:]
        self.write()

    def leave(self, summary: str) -> None:
        if self.d["history"]:
            self.d["history"][-1]["summary"] = summary
            self.d["history"][-1]["dt"] = round(time.time() - self.d["history"][-1]["t"], 1)
        self.write()


TRACE = Trace()


def node(name: str):
    def wrap(fn):
        def run(state: TidyState):
            TRACE.enter(name, state)
            out = fn(state) or {}
            if "current" in out:
                TRACE.d["item"] = out["current"]
                TRACE.d["history"][-1]["item"] = out["current"]
            TRACE.leave(out.pop("_summary", ""))
            return out
        run.__name__ = name
        return run
    return wrap


# -- 节点 ----------------------------------------------------------------------------
@node("prepare")
def prepare(state: TidyState) -> dict:
    from r1task.real.tidy_run import SETTINGS, plan_steps
    tools.ROBOT.configure()
    names = [n for n in (state.get("names") or tools.ROBOT.order) if n in INFO]
    w = World.load()
    w.plan, w.goal = plan_steps(names), "整理洗漱台"
    w.publish()
    say("think", f"工作流 v{tools.ROBOT.wf.get('version')}：{' → '.join(INFO[n]['zh'] for n in names)}；"
                 f"选件方式 {'自主判断' if state.get('reason') == 'llm' else '按顺序'}", stage="reason")
    if SETTINGS.get("cups_first", True):
        tools.cups_home(who=f"langgraph {state.get('run_id')}")
    from r1task.real import tidy_run
    tidy_run.FAST = True                                 # 开头扫这一圈，后面每件直接用位置记忆
    seen = tools.observe()
    say("think", "开头扫一圈定位：" + "，".join(f"{INFO[n]['zh']}{'躺着' if e['pose'] == 'lying' else '立着'}" for n, e in seen["items"].items())
        + (f"；没看到：{'、'.join(INFO[n]['zh'] for n in seen['not_seen'])}" if seen["not_seen"] else "") + "。之后逐件做，不再每件重扫", stage="reason")
    return {"queue": names, "names": names, "results": [], "again": [], "_summary": f"{len(names)} 件待整理"}


def _step(state: TidyState, name: str) -> int:
    return state["names"].index(name) + 1


@node("choose")
def choose(state: TidyState) -> dict:
    q = list(state.get("queue") or [])
    if not q or tools.stop_requested():
        return {"current": None, "_summary": "停止" if q else "全部过了一遍"}
    pick, why = q[0], "按工作流顺序"
    if state.get("reason") == "llm" and len(q) > 1:
        pick, why = _llm_choose(state, q)
    q.remove(pick)
    World.load().step(_step(state, pick), "doing", f"下一件：{INFO[pick]['zh']}（{why}）")
    return {"current": pick, "queue": q, "attempt": 1, "note": why, "_summary": f"{INFO[pick]['zh']} · {why}"}


@node("act")
def act(state: TidyState) -> dict:
    r = tools.tidy_item(state["current"], who=f"langgraph {state.get('run_id')}")
    return {"last": r, "_summary": "成了" if r.get("ok") else f"没成：{str(r.get('why'))[:60]}"}


@node("review")
def review(state: TidyState) -> dict:
    from r1task.real.tidy_run import SETTINGS
    name, r, att = state["current"], state["last"], state.get("attempt", 1)
    why = str(r.get("why", ""))
    retries = int(SETTINGS.get("retries", 1))
    results = list(state.get("results") or [])
    w = World.load()
    if r.get("ok"):
        w.step(_step(state, name), "done", f"{INFO[name]['zh']}：完成")
        return {"results": results + [r], "route": "next", "_summary": "完成 → 下一件"}
    if why.startswith("异常") and "没到位" not in why:      # 只认程序抛的异常（开头是「异常：」）；模型的话里也会出现「无明显异常」（11-25 误停过一次）
        # 程序自己出错（不是动作没做成）：不重试、不往下做，整轮停下来 —— 带着 bug 继续只会把台面越弄越乱（11-25）
        say("error", f"程序出错，整轮停止：{why[:120]}", stage="verify")
        w.step(_step(state, name), "failed", f"{INFO[name]['zh']}：程序出错")
        tools.STOP.write_text("bug")
        return {"results": results + [r], "queue": [], "route": "next", "_summary": "程序出错，停止"}
    options = recover_options(why, att, retries, bool(state.get("queue")), name in state.get("again", []))
    choice, reason = options[0], "规则"
    if state.get("reason") == "llm" and len(options) > 1:
        choice, reason = _llm_recover(state, options)
    if choice == "retry":
        say("info", f"{INFO[name]['zh']}没成（{why[:60]}）→ 重看再试（{reason}）", stage="verify")
        return {"attempt": att + 1, "route": "retry", "_summary": f"重试（{reason}）"}
    if choice == "later":
        say("info", f"{INFO[name]['zh']}这会儿做不了（{why[:60]}）→ 排到最后（{reason}）", stage="reason")
        w.step(_step(state, name), "todo")
        return {"queue": list(state["queue"]) + [name], "again": list(state.get("again", [])) + [name], "route": "next",
                "_summary": f"排到最后（{reason}）"}
    w.step(_step(state, name), "failed", f"{INFO[name]['zh']}：没成 —— {why}")
    return {"results": results + [r], "route": "next", "_summary": f"放弃（{reason}）"}


@node("finish")
def finish(state: TidyState) -> dict:
    tools.park(who=f"langgraph {state.get('run_id')}")
    res = state.get("results") or []
    done = sum(bool(r.get("ok")) for r in res)
    w = World.load()
    w.goal = f"整理结束：{done} / {len(state.get('names') or [])} 件完成"
    w.publish()
    say("done", w.goal, stage="verify")
    tools.STOP.unlink(missing_ok=True)
    TRACE.d["done"] = True
    return {"_summary": w.goal}


# -- 模型决策（只在允许的选项里选；拿不到结果就按规则） --------------------------------------
def _llm(state: TidyState, schema: dict, prompt: str) -> dict | None:
    try:
        m = structured(state.get("backend", "claude"), schema, 800)
        t0 = time.time()
        out = m.invoke(prompt)
        out["_secs"] = round(time.time() - t0, 1)
        return out
    except Exception as e:                                  # 网络 / 额度 / 格式：不能让整轮停下
        say("error", f"模型决策没拿到结果（{type(e).__name__}: {str(e)[:80]}），按规则走", stage="reason")
        return None


def _world_brief() -> str:
    w = tools.world()
    return "\n".join(f"- {INFO[n]['zh']}（{n}）：{s['status']}，离原位 {'' if s['dist'] is None else round(s['dist'] * 100)} cm"
                     for n, s in w["status"].items())


def _llm_choose(state: TidyState, queue: list[str]) -> tuple[str, str]:
    schema = {"title": "choice", "type": "object", "properties": {
        "item": {"type": "string", "enum": queue}, "why": {"type": "string", "description": "一句话理由（中文，20 字内）"}},
        "required": ["item", "why"]}
    done = [r["item"] for r in state.get("results", []) if r.get("ok")]
    prompt = (f"你在指挥一条单臂机械臂整理洗漱台。现在台面：\n{_world_brief()}\n已完成：{done or '无'}\n剩下要做：{queue}\n"
              "挑下一件先做哪个。原则：先做不会被别的东西挡住、也不会碰到已经放好的东西的；杯子里的东西要等杯子立好；"
              "离机械臂近、躺得顺的先做。")
    out = _llm(state, schema, prompt)
    if not out or out.get("item") not in queue:
        return queue[0], "按工作流顺序"
    say("think", f"模型选下一件：{INFO[out['item']]['zh']} —— {out['why']}（{out['_secs']} s）", stage="reason")
    return out["item"], out["why"]


def _llm_recover(state: TidyState, options: list[str]) -> tuple[str, str]:
    zh = {"retry": "重看再试", "later": "排到最后再做", "give_up": "放弃这件"}
    schema = {"title": "recover", "type": "object", "properties": {
        "choice": {"type": "string", "enum": options}, "why": {"type": "string", "description": "一句话理由（中文，20 字内）"}},
        "required": ["choice", "why"]}
    r = state["last"]
    prompt = (f"机械臂整理 {INFO[state['current']]['zh']} 没成：{r.get('why')}（第 {state.get('attempt', 1)} 次）。\n"
              f"现在台面：\n{_world_brief()}\n可选：{', '.join(f'{o}={zh[o]}' for o in options)}。选一个。")
    out = _llm(state, schema, prompt)
    if not out or out.get("choice") not in options:
        return options[0], "规则"
    say("think", f"模型决定：{zh[out['choice']]} —— {out['why']}（{out['_secs']} s）", stage="reason")
    return out["choice"], out["why"]


# -- 组图 ----------------------------------------------------------------------------
def build():
    g = StateGraph(TidyState)
    for name, fn in (("prepare", prepare), ("choose", choose), ("act", act), ("review", review), ("finish", finish)):
        g.add_node(name, fn)
    g.add_edge(START, "prepare")
    g.add_edge("prepare", "choose")
    g.add_conditional_edges("choose", lambda s: "act" if s.get("current") else "finish", {"act": "act", "finish": "finish"})
    g.add_edge("act", "review")
    g.add_conditional_edges("review", lambda s: s["route"], {"retry": "act", "next": "choose"})
    g.add_edge("finish", END)
    return g.compile(checkpointer=InMemorySaver())


def run(names: list[str] | None = None, backend: str | None = None, reason: str | None = None) -> dict:
    from r1task.real import workflow
    if not MEMORY.is_file():                             # 没有记忆地图就不知道往哪放：不录制、不动臂，直接说怎么生成
        say("error", NO_MEMORY, stage="reason")
        raise FileNotFoundError(NO_MEMORY)
    agent = workflow.load()["settings"].get("agent", {})
    state: TidyState = {"run_id": uuid.uuid4().hex[:8], "backend": backend or agent.get("backend", "claude"),
                        "reason": reason or agent.get("reason", "rule"), "names": names or []}
    tools.STOP.unlink(missing_ok=True)
    app = build()
    from . import record
    try:
        with record.session("整理") as rec:
            rec["result"] = "失败"
            final = app.invoke(state, config={"configurable": {"thread_id": state["run_id"]}, "recursion_limit": 200})
            res = final.get("results", [])
            ok, n = sum(bool(r.get("ok")) for r in res), len(final.get("names") or [])
            rec["result"] = "成功" if n and ok == n else ("部分成功" if ok else "失败")
            rec["note"] = f"自动录制 · run {state['run_id']} · {ok} / {n} 件完成\n" + "\n".join(
                f"{INFO[r['item']]['zh']}：{'成' if r.get('ok') else '没成 —— ' + str(r.get('why'))[:80]}" for r in res if r.get("item") in INFO)
    except (Exception, SystemExit) as e:                    # SystemExit：ensure_arm 拒绝开始（电机 ≥ 60°C、控制端起不来）
        say("error", f"工作流中断：{e}", stage="verify")
        TRACE.d.update(active=None, done=True)
        TRACE.write()
        # 收尾只在控制端还活着时收回断力。控制端没了就不重新起：手臂可能已经失力趴在台面上，这时候上电、回零、往折叠位走都不安全
        try:
            import subprocess
            from r1task.real.link import RealArm
            from r1task.real.pipeline import park as _park
            if subprocess.run(["pgrep", "-x", "slow_move"], capture_output=True).returncode == 0:
                with tools.arm_lock("langgraph cleanup"):
                    _park(RealArm(speed=0.18))
        except (Exception, SystemExit):
            pass
        raise
    return {"run_id": state["run_id"], "results": final.get("results", [])}


def mermaid() -> str:
    return build().get_graph().draw_mermaid()
