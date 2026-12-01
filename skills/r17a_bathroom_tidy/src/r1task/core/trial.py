"""单项练习、成绩、达标门槛、组合执行。成绩记在 state/trials/<包>/<子任务>.jsonl，一次尝试一行。"""
from __future__ import annotations

import json
import time
from pathlib import Path

from .subtask import FAILURES, Pack, Subtask

ROOT = Path(__file__).resolve().parents[3]
PASS_WINDOW, PASS_OK = 10, 8          # 达标：最近 10 次里成 8 次


def _file(pack: Pack, sid: str) -> Path:
    p = ROOT / "state" / "trials" / pack.name / f"{sid}.jsonl"
    p.parent.mkdir(parents=True, exist_ok=True)
    return p


def history(pack: Pack, sid: str) -> list[dict]:
    f = _file(pack, sid)
    rows = [json.loads(x) for x in f.read_text(encoding="utf-8").splitlines() if x.strip()] if f.is_file() else []
    return [r for r in rows if r.get("fail") != "setup"]


def stats(pack: Pack, sid: str) -> dict:
    h = history(pack, sid)
    last = h[-PASS_WINDOW:]
    fails: dict[str, int] = {}
    for r in h:
        if not r["ok"]:
            fails[r.get("fail", "other")] = fails.get(r.get("fail", "other"), 0) + 1
    errs = [r["place_err_cm"] for r in h if r.get("place_err_cm") is not None]
    return {"n": len(h), "ok": sum(r["ok"] for r in h), "last": f"{sum(r['ok'] for r in last)}/{len(last)}",
            "passed": len(last) >= PASS_WINDOW and sum(r["ok"] for r in last) >= PASS_OK,
            "fails": fails, "place_err_cm": round(sum(errs) / len(errs), 1) if errs else None}


def locked(pack: Pack, st: Subtask) -> list[str]:
    """先修里还没达标的。"""
    return [n for n in st.needs if not stats(pack, n)["passed"]]


def one(pack: Pack, st: Subtask, say=print, tag: str = "") -> dict:
    """做一次：看 → 查起始条件 → 做 → 查连锁反应 → 记一行。"""
    before = pack.observe(focus=list(st.focus))
    bad = st.check(before)
    if bad:
        r = {"ok": False, "fail": "setup", "why": "；".join(bad)}
    else:
        t0 = time.time()
        try:
            r = st.run(before)
        except Exception as e:                           # 一次出错不能让整个练习停在半空
            r = {"ok": False, "fail": "collide" if "没到位" in str(e) else "other", "why": f"异常：{e}"}
        r["secs"] = round(time.time() - t0, 1)
        if st.guard:
            broke = st.guard(pack.observe(focus=list(st.focus), reuse_s=45), before)     # 做完时刚扫过，直接用
            if broke:
                r.update(ok=False, fail="regress" if r.get("ok") else r.get("fail", "other"), broke=broke,
                         why=(r.get("why") or "") + " ｜ 弄坏了：" + "；".join(broke))
    r.setdefault("fail", None if r["ok"] else "other")
    row = {"t": time.strftime("%F %T"), "subtask": st.id, "tag": tag, **r}
    with open(_file(pack, st.id), "a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False, default=str) + "\n")
    say(f"[{st.id}] {'✓ 成' if r['ok'] else '✗ ' + FAILURES.get(r['fail'], r['fail'])}  {r.get('why') or ''}")
    return row


def trials(pack: Pack, sid: str, n: int = 5, wait=None, say=print, record=None) -> list[dict]:
    """单项练习 n 次。wait(提示) → bool：等人把场景摆好（返回 False = 不练了）。record(名字) → 上下文管理器：自动录制。"""
    import contextlib
    st = pack.subtasks[sid]
    miss = locked(pack, st)
    if miss:
        say(f"{sid} 的先修还没达标：{miss}（先练它们；确实要练就加 --force）")
        return []
    out = []
    try:
        for k in range(1, n + 1):
            if wait and not wait(f"【{st.title} 第 {k}/{n} 次】请摆好：{st.setup}"):
                break
            with (record(f"{sid} #{len(history(pack, sid)) + 1}") if record else contextlib.nullcontext({})) as rec:
                r = one(pack, st, say, tag=f"trial {k}/{n}")
                if isinstance(rec, dict):
                    rec.update(result="成功" if r["ok"] else "失败", note=f"{st.title}：{r.get('why') or '成'}（{r.get('fail') or ''}）")
            out.append(r)
    finally:
        if pack.park:
            with contextlib.suppress(Exception):
                pack.park()
    s = stats(pack, sid)
    say(f"{sid} 累计 {s['ok']}/{s['n']}，最近 {s['last']}，{'已达标' if s['passed'] else f'未达标（要最近 {PASS_WINDOW} 次成 {PASS_OK} 次）'}")
    return out


def sequence(pack: Pack, name: str, say=print, force: bool = False) -> list[dict]:
    """组合：按顺序做一串子任务。没达标的子任务不许进组合（--force 除外）；中途有一步没成就停，不带着烂摊子往下做。"""
    import contextlib
    ids = pack.sequences[name]
    weak = [i for i in ids if not stats(pack, i)["passed"]]
    if weak and not force:
        say(f"组合 {name} 里还有没达标的子任务：{weak}。先单项练到达标。")
        return []
    out = []
    try:
        for i in ids:
            r = one(pack, pack.subtasks[i], say, tag=f"seq {name}")
            out.append(r)
            if not r["ok"]:
                say(f"{i} 没成，组合到此为止（不在坏的局面上继续）")
                break
    finally:
        if pack.park:
            with contextlib.suppress(Exception):
                pack.park()
    return out
