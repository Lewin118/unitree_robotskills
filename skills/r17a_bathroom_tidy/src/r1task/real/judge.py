"""复看（verify）交给多模态模型：把第三视角 + 腕部两张图和「这一步应该变成什么样」发过去，拿回 成 / 没成 / 拿不准。
拿不准（或把握低于阈值）就在看板上问人，人点了按钮再往下走。

    python -m r1task.real.judge brush_black into_cup          # 对着现在的画面判一次（不动机械臂）
    python -m r1task.real.judge table                         # 整张台面现在什么样

    from r1task.real.judge import verify
    v = verify("handwash", "stand_up", geo={"ok": False, "why": "没立住"})   # → {"ok", "why", "by", "llm", "geo"}

接口：Anthropic Messages API（anthropic SDK，地址 / 凭据取环境变量 ANTHROPIC_BASE_URL / ANTHROPIC_AUTH_TOKEN）。
每次判断都记在 state/tidy/judge.jsonl（连同几何判定），事后比对谁判得准。
"""
from __future__ import annotations

import base64
import json
import os
import sys
import time
from pathlib import Path

from dashboard.frame_io import read_frame

from .items import INFO
from .world import MEMORY, ROOT, say

OUT = ROOT / "state" / "tidy"
ASK = ROOT / "state" / "ask.json"
#: 看图判断用的模型。优先级：环境变量 R1_JUDGE_MODEL > 工作流 settings.judge_model（随包的工作流里不设）> 感知用的 R1_VLM_MODEL > 默认
MODEL = os.environ.get("R1_VLM_MODEL") or "claude-opus-5-5"

SCHEMA = {"type": "object", "additionalProperties": False, "required": ["verdict", "confidence", "seen", "reason", "side_effects"],
          "properties": {
              "verdict": {"type": "string", "enum": ["done", "failed", "unsure"]},
              "confidence": {"type": "number", "description": "0~1，对 verdict 的把握"},
              "seen": {"type": "string", "description": "目标物品现在在哪、什么姿态（一句话）"},
              "reason": {"type": "string", "description": "判断依据（一句话）"},
              "side_effects": {"type": "string", "description": "别的东西有没有被碰倒 / 挪动；没有就写 无"}}}

TABLE_SCHEMA = {"type": "object", "additionalProperties": False, "required": ["items", "summary"],
                "properties": {"summary": {"type": "string"},
                               "items": {"type": "array", "items": {
                                   "type": "object", "additionalProperties": False, "required": ["name", "state", "where"],
                                   "properties": {"name": {"type": "string", "enum": list(INFO)},
                                                  "state": {"type": "string", "enum": ["standing", "lying", "in_cup", "inverted", "not_visible"]},
                                                  "where": {"type": "string"}}}}}}

SYSTEM = """你是一台桌面机械臂的质检员。机械臂在整理洗漱台，每做完一步，你看图判断这一步成没成。

台面上的东西：
- 洗手液：白色按压泵瓶，高约 17 cm；立着 = 泵头朝上。
- 洗面奶：白色软管带蓝色图案（妮维雅），高约 13 cm；立着 = 盖子朝下站在台面上。
- 牙膏：白色软管带青绿色图案；该竖着插在粉色杯子里。
- 黑牙刷、米色牙刷：细长；该竖着插在杯子里（黑的在粉杯，米色的在绿杯）。
- 绿色杯子、粉色杯子：该口朝上立着。
原来摆成一排，从画面一侧到另一侧依次是：洗手液、绿杯（米色牙刷）、粉杯（牙膏 + 黑牙刷）、洗面奶。机械臂底座在这排东西的对面。

图片：
- 「第三视角」是固定在台面斜上方的相机，能看到整张台面，是主要依据。
- 「腕部」是装在夹爪上的相机，这时机械臂已经让到一边，它可能只拍到台面一角甚至拍不到，仅作参考。
- 「记忆」是整理前摆好时拍的参考图（如果给了）。
- 如果给的是「腕部相机视角 1 / 2 / 3」：那是机械臂抬高后转向左、中、右俯拍台面的几张图，以它们为准；画面下方两侧的黑色块是张开的夹爪手指，不是物品。同一件东西可能出现在不止一张里，也可能哪张都拍不全。
- 腕部相机是从斜上方、离得很近拍的广角画面：**立着的杯子在画面边缘会显得歪、像要倒**，里面斜靠着一支长牙膏时更像。不要凭「看起来歪」就判杯子倒了。
  判杯子倒了要有硬证据：能直接看到杯底的外侧，或者杯身整条侧面平贴在台面上。只是杯口朝向偏、杯身显得斜，按立着算。
  （11-24 两次都把「牙膏斜靠在立着的杯里」判成杯子倒了，现场确认其实成了。）
- 进了杯子的长物品斜靠在杯沿上是正常的，算成。
- 判「立没立住」：腕部相机是从上往下拍的，**立着的软管（洗面奶）在画面里和躺着的几乎一样**——都是一长条，能看到整面标签。
  单凭一张俯拍图分不出来。如果给了「几何证据」（两个视角的视差），以它为准；没有几何证据又只有俯拍图时，答 unsure，不要判 failed。
  （11-26：立得好好的洗面奶被判成「水平躺着」，机械臂白白重试了一次。）
- 判「进没进杯子」看的是**它有没有一头在杯口那一圈里面**（伸进杯口、被杯壁挡住下半截），不是看它竖不竖。
  腕部相机是从上往下拍的：斜靠在杯沿上的牙刷 / 牙膏，露在杯外的那一截投到画面里很长，看起来几乎是横着的、像「搭在杯沿上」——
  这仍然是进了杯子。牙刷长 18 cm、杯口只有 8 cm 宽，它不可能真的横着架在杯口上不掉下去。
  只有整支都在杯口圈外、躺在台面上，才算没进。（11-26 把斜靠在粉杯里的黑牙刷判成了「横搭在杯沿上」，现场确认其实进了。）
- 「这一步之前」是动手前拍的（如果给了）：和「现在」对比，side_effects 只写这一步造成的变化，原来就倒着的不算。

台面上可能还有和整理无关的东西（玻璃瓶里的绿植、金色泵头的白色方瓶、紫色包装袋等），旁边原来的纸箱也可能已经拿走：它们不算在内，不要因为它们判成失败。
现在这一排的顺序是：洗手液、洗面奶、粉杯（牙膏 + 黑牙刷）、绿杯（米色牙刷）。

要求：
- 只根据图里看得到的下结论。看不清、被挡住、两种可能都说得通，就答 unsure，不要猜。
- 「进了杯子」= 物品竖在杯子里、下端在杯内；搭在杯沿上、躺在杯子旁边都不算。
- 「立住了」= 物品竖直站在台面上，没有靠着别的东西，也不是倒立。
- 目标物品成了，但杯子被碰倒了，算 failed，并在 side_effects 里写明。
- confidence 要老实：0.9 以上只给一眼就能确定的情况。"""

EXPECT = {
    "into_cup": "{zh}应该已经竖着插在{cup}里，{cup}仍然口朝上立着。",
    "stand_up": "{zh}应该已经竖直立在台面上（之前是躺着的）。位置不要求在原位。",
    "move_standing": "{zh}应该立着，并且回到了它在那一排里原来的位置附近。",
}


def _client(timeout: float = 90.0):
    import anthropic
    return anthropic.Anthropic(timeout=timeout, max_retries=1 if timeout > 40 else 0)


def _img(data: bytes, label: str) -> list[dict]:
    return [{"type": "text", "text": f"【{label}】"},
            {"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": base64.standard_b64encode(data).decode()}}]


def frames() -> dict[str, bytes]:
    """现在的两路画面（原始 JPEG）。读不到的那路就不带。"""
    out = {}
    for name in ("scene", "wrist"):
        try:
            out[name] = read_frame(ROOT / "frames" / f"{name}.jpg")
        except Exception:
            pass
    return out


def _call(content: list[dict], schema: dict, model: str, effort: str, timeout: float = 90.0) -> dict:
    import anthropic
    t0 = time.time()
    try:
        r = _client(timeout).messages.create(model=model, max_tokens=4000, system=SYSTEM, messages=[{"role": "user", "content": content}],
                                      output_config={"effort": effort, "format": {"type": "json_schema", "schema": schema}})
    except anthropic.RateLimitError as e:
        return {"error": f"限流：{e.message}"}
    except anthropic.APIStatusError as e:
        return {"error": f"接口 {e.status_code}：{e.message}"}
    except anthropic.APIConnectionError as e:
        return {"error": f"连不上：{e}"}
    if r.stop_reason != "end_turn":
        return {"error": f"没有正常结束（{r.stop_reason}）"}
    try:
        d = json.loads(next(b.text for b in r.content if b.type == "text"))
    except (StopIteration, json.JSONDecodeError) as e:
        return {"error": f"回答解析不了：{e}"}
    d["secs"] = round(time.time() - t0, 1)
    d["tokens"] = [r.usage.input_tokens, r.usage.output_tokens]
    return d


def judge(name: str, skill: str, imgs: dict[str, bytes] | None = None, cup: str | None = None, hint: str = "",
          model: str = MODEL, effort: str = "medium", reference: bool = True, before: bytes | None = None) -> dict:
    """看图判一步成没成。返回 {verdict, confidence, seen, reason, side_effects} 或 {error}。"""
    imgs = imgs if imgs is not None else frames()
    content = []
    if imgs.get("views"):                               # 只靠腕部相机：机械臂抬高后从几个方向俯拍的台面
        for k, b in enumerate(before or []):
            content += _img(b, f"腕部相机视角 {k + 1}：这一步之前")
        for k, v in enumerate(imgs["views"]):
            content += _img(v, f"腕部相机视角 {k + 1}：现在")
    else:
        if "scene" not in imgs:
            return {"error": "没有第三视角画面"}
        ref = MEMORY.parent / "stage1_scene_ref.jpg"
        if reference and ref.is_file():
            content += _img(ref.read_bytes(), "记忆：整理前摆好时的第三视角")
        if before:
            content += _img(before, "第三视角：这一步之前")
        content += _img(imgs["scene"], "第三视角：现在")
        if "wrist" in imgs:
            content += _img(imgs["wrist"], "腕部：现在")
    zh = INFO[name]["zh"]
    expect = EXPECT[skill].format(zh=zh, cup=INFO[cup]["zh"] if cup else "杯子")
    content.append({"type": "text", "text": f"刚做完的一步：{zh} —— {skill}。\n期望：{expect}\n{hint}\n请判断这一步成没成。"})
    return _call(content, SCHEMA, model, effort)


def table(imgs: dict[str, bytes] | None = None, model: str = MODEL, effort: str = "medium") -> dict:
    """整张台面现在什么样（七件东西各自的状态）。"""
    imgs = imgs if imgs is not None else frames()
    content = _img(imgs["scene"], "第三视角：现在") + [{"type": "text", "text": "逐件说出七件东西现在的状态和位置（看不到就 not_visible）。"}]
    return _call(content, TABLE_SCHEMA, model, effort)


def choose(imgs: list[tuple[str, bytes]], question: str, options: list[str], model: str = MODEL, effort: str = "low") -> dict:
    """看图做一道选择题（感知里几何 / 颜色规则定不了的地方用，比如软管哪头是盖子）。返回 {choice, confidence, reason} 或 {error}。"""
    schema = {"type": "object", "additionalProperties": False, "required": ["choice", "confidence", "reason"],
              "properties": {"choice": {"type": "string", "enum": [*options, "unsure"]}, "confidence": {"type": "number"}, "reason": {"type": "string"}}}
    content = [b for label, data in imgs for b in _img(data, label)] + [{"type": "text", "text": question}]
    return _call(content, schema, model, effort)


def identify(img: bytes, n: int, model: str = MODEL, effort: str = "low") -> dict:
    """图上已经把 n 个候选区域描了边、标了号：三件白色的东西各是几号、什么姿态。
    颜色规则在这三件上反复认错（背面朝上的洗面奶没有蓝色 → 当成洗手液；立着的洗手液 → 当成洗面奶），所以让模型按外形认。
    返回 {"toothpaste": {"mark", "state"}, "cleanser": {...}, "handwash": {...}}（mark = -1 表示没在标号里）或 {error}。"""
    one = {"type": "object", "additionalProperties": False, "required": ["mark", "state"],
           "properties": {"mark": {"type": "integer", "description": "区域编号；这件东西不在任何标号区域里就填 -1"},
                          "state": {"type": "string", "enum": ["standing", "lying", "in_cup", "not_visible"]}}}
    schema = {"type": "object", "additionalProperties": False, "required": ["toothpaste", "cleanser", "handwash", "cleanser_cap"],
              "properties": {"toothpaste": one, "cleanser": one, "handwash": one,
                             "cleanser_cap": {"type": "string", "enum": ["left", "right", "up", "down", "unsure"],
                                              "description": "洗面奶躺着时，它的盖子（白色圆柱硬塑料头，另一头是压扁的封口）指向画面的哪个方向；不是躺着或看不清填 unsure"}}}
    q = (f"图上用彩色线描出了 {n} 个候选区域，每个区域旁边有一个数字编号（0 到 {n - 1}）。"
         "请指出 牙膏（白色软管，青绿色点阵图案）、洗面奶（白色扁软管，正面有蓝色图案，背面是白底加条形码和小字，一头是白色圆柱盖子）、"
         "洗手液（白色按压泵瓶，深蓝色泵头，瓶身有红蓝商标）各自对应哪个编号，以及它现在的姿态。同一个编号只能给一件东西。"
         "台面上可能还有和整理无关的东西（玻璃瓶里的绿植、金色泵头的白色方瓶、紫色包装袋等）：它们不是这三件，不要选它们的编号。")
    # 认物品平时 5~10 s；偶尔一次拖到 60~70 s（11-25 两次），整个扫描就卡在那里 —— 20 s 没回来就不等了，这一眼退回颜色规则
    return _call(_img(img, "台面照片（已标号）") + [{"type": "text", "text": q}], schema, model, effort, timeout=20.0)


# -- 问人 ---------------------------------------------------------------------
def ask_human(question: str, detail: dict, timeout_s: float = 120.0) -> str | None:
    """在看板上挂一个问题，等人点「成了 / 没成」。超时返回 None。文件原地写（不 rename）。"""
    q = {"id": f"{time.time():.3f}", "t": time.time(), "question": question, "detail": detail, "answer": None, "timeout_s": timeout_s}
    ASK.write_text(json.dumps(q, ensure_ascii=False, default=str), encoding="utf-8")
    say("info", f"⏸ 等人确认：{question}", stage="verify")
    t_end = time.time() + timeout_s
    while time.time() < t_end:
        time.sleep(0.5)
        try:
            d = json.loads(ASK.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        if d.get("id") == q["id"] and d.get("answer"):
            ASK.write_text("{}", encoding="utf-8")
            return d["answer"]
    ASK.write_text("{}", encoding="utf-8")
    return None


def answer(qid: str, ans: str) -> dict:
    """看板的按钮调这里。"""
    try:
        d = json.loads(ASK.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {"ok": False, "error": "现在没有待确认的问题"}
    if d.get("id") != qid or ans not in ("ok", "fail"):
        return {"ok": False, "error": "问题已经过期"}
    d["answer"] = ans
    ASK.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")
    return {"ok": True}


def pending() -> dict:
    try:
        d = json.loads(ASK.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return d if d.get("id") and not d.get("answer") and time.time() - d["t"] < d.get("timeout_s", 120) else {}


# -- 一步的最终判定 --------------------------------------------------------------
def verify(name: str, skill: str, geo: dict, cup: str | None = None, settings: dict | None = None, before=None, views=None) -> dict:
    """几何判定 geo={"ok","why"} + 模型看图 → 最终 {"ok","why","by","llm","geo"}。

    settings（config/workflow.json 的 settings）：verify = geometry | llm；judge_conf 低于它就问人；judge_ask 问人等多久（0 = 不问）。
    模型说得有把握 → 听模型的；拿不准 → 问人；人没答 / 接口出错 → 退回几何判定。
    """
    s = settings or {}
    out = {"ok": bool(geo["ok"]), "why": geo.get("why", ""), "by": "geometry", "geo": geo}
    if s.get("verify", "geometry") != "llm":
        return out
    zh = INFO[name]["zh"]
    imgs = {"views": views} if views else frames()
    hint = f"（几何检测的结论：{'成了' if geo['ok'] else '没成 —— ' + str(geo.get('why'))}。它经常出错，只作参考。）"
    if geo.get("strong"):                               # 有像素级的证据（一头在不在杯口圈里）：这条比较可靠，明说出来
        hint = f"（几何证据：在这张图上量的，{geo.get('note')}。这条证据比较可靠。）"
    v = judge(name, skill, imgs, cup=cup, hint=hint, model=os.environ.get("R1_JUDGE_MODEL") or s.get("judge_model") or MODEL, effort=s.get("judge_effort", "medium"), before=before)
    out["llm"] = v
    stamp = time.strftime("%m%d_%H%M%S")
    shot = imgs["views"][0] if imgs.get("views") else imgs.get("scene")
    if shot:
        (OUT / "judge").mkdir(parents=True, exist_ok=True)
        (OUT / "judge" / f"{stamp}_{name}_{skill}.jpg").write_bytes(shot)
    if "error" in v:
        say("error", f"看图判断没拿到结果（{v['error']}），用几何判定", stage="verify")
    else:
        mark = {"done": "✓ 成了", "failed": "✗ 没成", "unsure": "？拿不准"}[v["verdict"]]
        say("observe", f"看图判断 · {zh}：{mark}（把握 {v['confidence']:.0%}，{v['secs']} s）—— {v['seen']}；{v['reason']}"
            + ("" if v["side_effects"] in ("无", "") else f"；⚠ {v['side_effects']}"), stage="verify")
        sure = v["verdict"] != "unsure" and v["confidence"] >= s.get("judge_conf", 0.75)
        if geo.get("strong") and geo["ok"] != (v["verdict"] == "done") and v["confidence"] < 0.9:
            # 像素级的几何证据和看图的结论相反、看图又不是十拿九稳：按几何证据算，不去打扰人
            say("info", f"{zh}：看图的结论和几何证据（{geo.get('note')}）相反，按几何证据算", stage="verify")
            out.update(ok=bool(geo["ok"]), by="geometry", why="" if geo["ok"] else str(geo.get("why")))
        elif sure:
            out.update(ok=v["verdict"] == "done", by="llm", why="" if v["verdict"] == "done" else f"{v['reason']}（{v['side_effects']}）")
        elif s.get("judge_ask", 120):
            a = ask_human(f"{zh}这一步（{skill}）成了吗？", {"item": name, "skill": skill, "llm": v, "geo": geo}, s.get("judge_ask", 120))
            if a:
                out.update(ok=a == "ok", by="human", why="" if a == "ok" else f"人判没成（模型：{v['reason']}）")
                say("info", f"人工确认：{zh} {'成了' if a == 'ok' else '没成'}", stage="verify")
            else:
                say("info", "没人回答，用几何判定", stage="verify")
    with open(OUT / "judge.jsonl", "a", encoding="utf-8") as f:
        f.write(json.dumps({"t": time.strftime("%F %T"), "item": name, "skill": skill, "img": stamp, "final": out["ok"], "by": out["by"],
                            "geo": geo, "llm": v}, ensure_ascii=False, default=str) + "\n")
    return out


if __name__ == "__main__":
    if sys.argv[1] == "table":
        print(json.dumps(table(), ensure_ascii=False, indent=1))
    else:
        cup = {"toothpaste": "cup_pink", "brush_black": "cup_pink", "brush_cream": "cup_green"}.get(sys.argv[1])
        print(json.dumps(judge(sys.argv[1], sys.argv[2], cup=cup), ensure_ascii=False, indent=1))
