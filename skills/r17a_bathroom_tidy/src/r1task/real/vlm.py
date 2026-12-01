"""感知的大模型后端（11-26，settings.segment = "vlm"）：不经过分割模型，腕部画面直接发给多模态模型，
让它指出每件东西的两头（像素）、姿态、哪头是头。像素由调用方用相机标定投到台面。

    from r1task.real import vlm
    r = vlm.point_items(bgr)            # {"toothpaste": {"visible", "pose", "a", "b", "a_is"}, …, "secs"} 或 {"error"}

2026-11-25 晚离线试验（docs/lessons.zh.md）：认物品都对，朝外那头和分割流程比差的中位数 0.6 cm；立 / 躺单看一张图仍会错，
所以姿态只当初值，洗手液 / 洗面奶由 belief.decide_pose 复核。杯子要 1 cm 精度，不在这里问，用颜色特征 + 轮廓拟合（belief.fit_cup）。
"""
from __future__ import annotations

import base64
import json
import os
import time

import cv2
import numpy as np

from .scene import SCENE

MODEL = os.environ.get("R1_VLM_MODEL") or "claude-opus-5-5"       # 多模态模型（Anthropic Messages API）；换模型后先用 scripts/offline/replay_vlm.py 对一遍
ITEMS = {n: e["description"] for n, e in SCENE["items"].items()}         # 给模型的物品描述：config/scene.json
ENDS = ["cap", "tail", "pump", "bottom", "bristles", "handle", "unknown"]
_ONE = {"type": "object", "additionalProperties": False, "required": ["visible", "pose", "a", "b", "a_is"],
        "properties": {"visible": {"type": "boolean"},
                       "pose": {"type": "string", "enum": ["lying", "standing", "in_cup", "unknown"]},
                       "a": {"type": "array", "items": {"type": "integer"}, "description": "一头的像素 [u, v]"},
                       "b": {"type": "array", "items": {"type": "integer"}, "description": "另一头的像素 [u, v]"},
                       "a_is": {"type": "string", "enum": ENDS,
                                "description": "a 那头是什么：cap 盖子 / tail 压扁的封尾 / pump 泵头 / bottom 瓶底 / bristles 刷头 / handle 柄尾"}}}
CUPS = {n: e["description"] for n, e in SCENE["cups"].items()}
_PT = {"type": "array", "items": {"type": "integer"}}
_CUP = {"type": "object", "additionalProperties": False, "required": ["visible", "upright", "rim_c", "rim_l", "rim_r"],
        "properties": {"visible": {"type": "boolean"}, "upright": {"type": "boolean", "description": "口朝上立着"},
                       "rim_c": {**_PT, "description": "杯口那一圈（开口的椭圆）的中心像素 [u, v]"},
                       "rim_l": {**_PT, "description": "杯口椭圆最左边那一点的像素"},
                       "rim_r": {**_PT, "description": "杯口椭圆最右边那一点的像素"}}}
SCHEMA = {"type": "object", "additionalProperties": False, "required": [*ITEMS, *CUPS],
          "properties": {**{k: _ONE for k in ITEMS}, **{k: _CUP for k in CUPS}}}
_CUP_TEXT = ("杯子：给出杯口（开口那一圈椭圆，不是杯底、不是把手）的中心像素 rim_c，以及这圈椭圆最左、最右两个点 rim_l、rim_r。"
             "杯口被杯里的东西、手指或画面边缘挡住一部分时，按完整的椭圆估计；阳光把杯沿照得发白时也按实际的杯沿算。看不到的 visible=false，坐标填 [0, 0]。")
PROMPT = ("这是装在机械臂夹爪上的相机俯拍台面的画面，640×480 像素，左上角是 (0, 0)，u 向右，v 向下。画面下方两侧的黑色块是张开的夹爪手指。"
          "请逐件指出下面这些东西：看不看得到、姿态、两头各自的像素坐标（尽量精确到几个像素，指物体自身的端点，不是阴影），以及 a 那头是什么。"
          "躺着的：a、b 是它长轴的两个端点。立着的：一个点是顶端，另一个点是它和台面接触的底部中心。插在杯子里的：一个点是露在外面的顶端，另一个点是杯口处。"
          "被画面边缘或手指截断的，端点填看得到的那一截的尽头。看不到的 visible=false，坐标填 [0, 0]。"
          "台面上可能还有无关的东西（绿植、金色泵头的白色方瓶、紫色袋子、别的牙刷），不要把它们当成这些物品。\n"
          + "\n".join(f"- {k}：{v}" for k, v in ITEMS.items()) + "\n另外还有两只" + _CUP_TEXT + "\n"
          + "\n".join(f"- {k}：{v}" for k, v in CUPS.items()))


def point_items(bgr, effort: str = "medium", timeout: float = 45.0) -> dict:
    """一张腕部画面 → 每件东西的 {visible, pose, a, b, a_is}，两只杯子的 {visible, upright, rim_c, rim_l, rim_r}。
    出错返回 {"error": …}（调用方退回分割流程）。"""
    return _ask(bgr, PROMPT, SCHEMA, effort, timeout)


def point_cup(bgr, name: str, effort: str = "medium", timeout: float = 40.0) -> dict:
    """近看一只杯子（相机在杯口上方十几厘米）→ {visible, upright, rim_c, rim_l, rim_r, secs} 或 {"error"}。"""
    prompt = ("这是装在机械臂夹爪上的相机从斜上方近看一只杯子的画面，640×480 像素，左上角是 (0, 0)，u 向右，v 向下。画面下方两侧的黑色块是夹爪手指。"
              f"目标是{CUPS[name]}。" + _CUP_TEXT + "坐标尽量精确到几个像素。")
    return _ask(bgr, prompt, _CUP, effort, timeout)


def rim_centre(o: dict) -> np.ndarray:
    """杯口中心的像素：模型直接给的中心和「最左、最右两点的中点」取平均（两种说法互相压一压误差）。"""
    return (np.array(o["rim_c"], float) + (np.array(o["rim_l"], float) + np.array(o["rim_r"], float)) / 2) / 2


def _ask(bgr, prompt: str, schema: dict, effort: str, timeout: float) -> dict:
    import anthropic
    data = base64.standard_b64encode(cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes()).decode()
    t0 = time.time()
    try:
        r = anthropic.Anthropic(timeout=timeout, max_retries=0).messages.create(
            model=MODEL, max_tokens=6000, thinking={"type": "adaptive"},
            messages=[{"role": "user", "content": [{"type": "image", "source": {"type": "base64", "media_type": "image/jpeg", "data": data}},
                                                   {"type": "text", "text": prompt}]}],
            output_config={"effort": effort, "format": {"type": "json_schema", "schema": schema}})
    except anthropic.APIStatusError as e:
        return {"error": f"接口 {e.status_code}：{e.message}"}
    except anthropic.APIConnectionError as e:                   # 含超时
        return {"error": f"连不上 / 超时：{e}"}
    if r.stop_reason != "end_turn":
        return {"error": f"没有正常结束（{r.stop_reason}）"}
    try:
        out = json.loads(next(b.text for b in r.content if b.type == "text"))
    except (StopIteration, json.JSONDecodeError) as e:
        return {"error": f"回答解析不了：{e}"}
    out["secs"] = round(time.time() - t0, 1)
    return out


def stick_mask(shape, a, b, width_px: float) -> np.ndarray:
    """两个端点 + 宽度 → 一块长方形掩码（bool，两头正好到端点为止）。后面的几何（主轴、端点、朝向颜色）都按这块像素算，
    和分割掩码走同一套代码。"""
    a, b = np.asarray(a, float), np.asarray(b, float)
    ax = b - a
    n = np.array([-ax[1], ax[0]]) / (np.linalg.norm(ax) + 1e-9) * max(1.5, width_px / 2)
    m = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(m, [np.round([a + n, b + n, b - n, a - n]).astype(np.int32)], 1)
    return m.astype(bool)
