from __future__ import annotations

import argparse

from . import trial
from .subtask import load_pack


def main() -> None:
    ap = argparse.ArgumentParser(prog="python -m r1task.core")
    ap.add_argument("--pack", default="bathroom")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    c = sub.add_parser("check"); c.add_argument("id")
    t = sub.add_parser("trial"); t.add_argument("id"); t.add_argument("-n", type=int, default=5)
    t.add_argument("--no-wait", action="store_true", help="不等人摆（只练一次或场景不用复位时）"); t.add_argument("--force", action="store_true")
    s = sub.add_parser("seq"); s.add_argument("name"); s.add_argument("--force", action="store_true")
    a = ap.parse_args()
    pack = load_pack(a.pack)
    if a.cmd == "list":
        print(f"{pack.title}\n")
        for st in sorted(pack.subtasks.values(), key=lambda x: (x.level, x.id)):
            s_ = trial.stats(pack, st.id)
            lock = trial.locked(pack, st)
            mark = "✓ 达标" if s_["passed"] else ("🔒 等 " + ",".join(lock) if lock else "练习中" if s_["n"] else "未开始")
            print(f"  L{st.level} {st.id:14s} {st.title:14s} {s_['ok']}/{s_['n']:<3} 最近 {s_['last']:6s} {mark}"
                  + (f"  失败：{s_['fails']}" if s_["fails"] else ""))
        print("\n组合：" + "；".join(f"{k} = {' → '.join(v)}" for k, v in pack.sequences.items()))
    elif a.cmd == "check":
        try:
            bad = pack.subtasks[a.id].check(pack.observe(focus=list(pack.subtasks[a.id].focus)))
        finally:
            if pack.park:                                   # 看完必须收回断力：停在扫描位肘关节一直出力（11-24 忘了收，烧到 67°C）
                pack.park()
        print("可以开始" if not bad else "起始条件不满足：\n  - " + "\n  - ".join(bad))
    elif a.cmd == "trial":
        from r1task.agent import record
        from r1task.real.judge import ask_human
        if a.force:
            pack.subtasks[a.id].needs = ()
        wait = None if a.no_wait else (lambda msg: ask_human(msg + "（摆好了点「成了」，不练了点「没成」）", {}, 600) == "ok")
        trial.trials(pack, a.id, a.n, wait=wait, record=record.session)
    elif a.cmd == "seq":
        trial.sequence(pack, a.name, force=a.force)


if __name__ == "__main__":
    main()
