"""一句话微调业务工作流：模型读当前 config/workflow.json + 累计成功率，给出最小改动（按层合并的 patch）和理由；
校验（workflow.validate）通过才算数。默认只出提案（state/tune_proposal.json），--apply / 看板上点「采用」才落盘，旧版本留档。

    python -m r1task.agent tune "洗面奶先不做，速度再快一点"
    python -m r1task.agent tune --apply
"""
from __future__ import annotations

import json
import time

from r1task.real import workflow

from . import tools
from .llm import structured

PROPOSAL = tools.ROOT / "state" / "tune_proposal.json"

RULES = """改动规则：
- 只输出要改的字段（按层合并）：settings 里的键、items.<物品名> 里的键、order（整个列表）。没提到的不要动。
- 物品名只能是：toothpaste 牙膏、brush_black 黑牙刷、brush_cream 米色牙刷、handwash 洗手液、cleanser 洗面奶。
- 安全范围（超出会被拒）：force 0.2~0.9；grasp_z 0.008~0.04；retries 0~3；rest_temp_c 40~65；judge_conf 0.5~0.99；speed 0.1~0.4。
- 「先不做某件」= items.<名字>.enabled=false；「先做某件」= 调 order。
- settings.agent.backend = claude / deepseek；settings.agent.reason = rule（按顺序）/ llm（模型挑下一件、失败时模型决定怎么办）。
- settings.verify = llm（模型看图复看）/ geometry；settings.cups_first = 先把杯子摆回原位。"""


def _diff(a, b, path="") -> list[str]:
    out = []
    if isinstance(a, dict) and isinstance(b, dict):
        for k in sorted(set(a) | set(b)):
            if k in ("version", "edited"):
                continue
            out += _diff(a.get(k), b.get(k), f"{path}.{k}" if path else k)
    elif a != b:
        out.append(f"{path}: {json.dumps(a, ensure_ascii=False)} → {json.dumps(b, ensure_ascii=False)}")
    return out


def propose(instruction: str, backend: str = "claude") -> dict:
    wf, stats = workflow.load(), workflow.stats()
    schema = {"title": "workflow_patch", "type": "object", "properties": {
        "patch": {"type": "object", "description": "按层合并进工作流的最小改动"},
        "explain": {"type": "string", "description": "一两句话说明改了什么、为什么（中文）"}},
        "required": ["patch", "explain"]}
    prompt = (f"你在帮工程师微调一台机械臂整理洗漱台的业务工作流。\n{RULES}\n\n当前工作流：\n{json.dumps(wf, ensure_ascii=False)}\n\n"
              f"每件的累计成功 / 尝试：{json.dumps(stats, ensure_ascii=False)}\n\n工程师说：「{instruction}」\n给出 patch。")
    t0 = time.time()
    out = structured(backend, schema).invoke(prompt)
    new = tools.merge(wf, out["patch"])
    bad = workflow.validate(new)
    prop = {"t": time.strftime("%F %T"), "instruction": instruction, "backend": backend, "secs": round(time.time() - t0, 1),
            "patch": out["patch"], "explain": out["explain"], "diff": _diff(wf, new), "errors": bad, "base_version": wf.get("version")}
    PROPOSAL.write_text(json.dumps(prop, ensure_ascii=False, indent=1))
    return prop


def apply(who: str = "tune") -> dict:
    prop = json.loads(PROPOSAL.read_text())
    if prop.get("errors"):
        return {"ok": False, "errors": prop["errors"]}
    if workflow.load().get("version") != prop.get("base_version"):
        return {"ok": False, "errors": ["工作流在提案之后被改过，请重新生成提案"]}
    r = tools.update_workflow(prop["patch"], who=f"{who}：{prop['instruction'][:40]}")
    if r.get("ok"):
        PROPOSAL.unlink(missing_ok=True)
    return r
