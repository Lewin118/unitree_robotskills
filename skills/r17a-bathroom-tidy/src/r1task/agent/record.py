"""自动录制：每次开始整理就让看板开一条录制（episode N），结束时停掉并把结果写进备注。
默认开（工作流 settings.auto_record，看板顶栏「自动录制」可关）。看板没开 / 已经在录就什么都不做，不影响任务。

    with record.session("整理") as rec:
        ...
        rec["note"] = "3 / 5 件完成"
"""
from __future__ import annotations

import contextlib
import json
import os
import urllib.parse
import urllib.request

BASE = f"http://127.0.0.1:{os.environ.get('R1_PORT', '8099')}"


def _post(path: str, body: dict | None = None) -> dict:
    req = urllib.request.Request(BASE + path, data=json.dumps(body).encode() if body is not None else b"", method="POST")
    with urllib.request.urlopen(req, timeout=4) as r:
        return json.loads(r.read() or b"{}")


def enabled() -> bool:
    from r1task.real import workflow
    return bool(workflow.load()["settings"].get("auto_record", True))


@contextlib.contextmanager
def session(name: str = ""):
    rec = {"id": None, "note": "", "result": ""}
    try:
        if enabled():
            st = json.loads(urllib.request.urlopen(BASE + "/api/rec", timeout=4).read())
            if not (st.get("status") or st).get("active"):          # 人已经手动在录：不插手
                st = _post("/api/rec/start?name=" + urllib.parse.quote(name))
                rec["id"] = st.get("id")
                if st.get("missing"):                               # 三路要录全：少了哪路当场说，别录完才发现
                    from dashboard.agent_log import emit
                    zh = {"scene": "全景", "wrist": "腕部", "top": "俯视"}
                    lost = "、".join(zh.get(c, c) for c in st["missing"])
                    emit("error", f"录制开始了，但{lost}相机没有画面，这条录制会缺这一路", stage="explore")
    except Exception:
        pass                                                        # 看板没开：照常做任务
    try:
        yield rec
    finally:
        if rec["id"]:
            with contextlib.suppress(Exception):
                _post("/api/rec/stop")
                _post("/api/rec/edit", {"id": rec["id"], "note": rec["note"], "result": rec["result"]})
