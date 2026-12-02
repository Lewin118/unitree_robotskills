"""真机洗漱台上的物品：SAM3 提示词、大致尺寸、谁插在谁里面。"""
from __future__ import annotations

from .scene import SCENE

#: name -> prompts（都跑，重叠的掩码取分高的）
PROMPTS = {
    "handwash": ("hand soap pump bottle", "white bottle with blue pump"),
    "cup_green": ("green cup", "teal cup"),
    "cup_pink": ("pink mug", "pink cup"),
    "brush_black": ("black toothbrush",),
    "brush_cream": ("beige toothbrush", "white toothbrush"),
    "toothpaste": ("toothpaste tube", "green and white tube"),
    "cleanser": ("facial cleanser tube", "white and blue tube"),
}
#: 2026-11-19 操作者摆的原始布局里，谁立在谁里面（只留作记录、没有代码用它：现在以 state/memory/stage1.json 里每件的 inside 为准，
#: 11-25 起是 牙膏 + 黑牙刷 → 粉杯，米色牙刷 → 绿杯）
INSIDE = {"brush_black": "cup_green", "brush_cream": "cup_pink", "toothpaste": "cup_pink"}
#: 直接立在台面上的
STANDING = ("handwash", "cup_green", "cup_pink", "cleanser")

#: 抓法和夹力（2026-11-20 真机逐级加力测的：夹住 → 抬 2 cm → 看腕部相机里物品有没有跟着走）。
#: force = RealArm.grasp 的封顶力矩；刻度：空载摩擦 0.06，起动 0.15~0.2，1.2 能把软管捏出折痕。
#: below_top = 夹点在顶面往下多少；body_top = 瓶身顶（再往上是细的泵头，掌根只需让开瓶身）；
#: retreat "back" = 松开后先水平后撤再抬（头比颈宽的东西沿工具轴退会被兜起来带走）。
GRIP = {
    "cleanser": {"force": 0.50, "below_top": 0.030, "retreat": "axis",
                 "note": "0.25 / 0.35 打滑，0.50 提起（夹口 27 mm）。两指开合方向要垂直于封尾的扁平面"},
    "handwash": {"force": 0.50, "below_top": 0.045, "body_top": 0.105, "retreat": "back",
                 "note": "夹瓶颈；0.25 / 0.35 两指顺着瓶肩滑到颈部，0.50 提起并带着走了一整段（夹口 26~38 mm）"},
}
#: 没测过的先用这个
GRIP_DEFAULT = {"force": 0.50, "below_top": 0.030, "retreat": "axis"}

#: 中文名、看板上的颜色、大致尺寸（m；立着的高 h、最宽处 w、躺着时的厚 t）。尺寸是从扫描估的，没用尺量过。
INFO = {
    "handwash":    {"zh": "洗手液", "color": "#3b6fd8", "h": 0.170, "w": 0.080, "t": 0.053, "top": "泵头"},
    "cup_green":   {"zh": "绿杯",   "color": "#35b99a", "h": 0.110, "w": 0.070, "t": 0.070, "top": "杯口"},
    "cup_pink":    {"zh": "粉杯",   "color": "#e58aa3", "h": 0.118, "w": 0.075, "t": 0.075, "top": "杯口"},
    "brush_black": {"zh": "黑牙刷", "color": "#3a3a3f", "h": 0.185, "w": 0.014, "t": 0.012, "top": "刷头"},
    "brush_cream": {"zh": "米色牙刷", "color": "#cdb37a", "h": 0.185, "w": 0.014, "t": 0.012, "top": "刷头"},
    "toothpaste":  {"zh": "牙膏",   "color": "#4fa862", "h": 0.200, "w": 0.050, "t": 0.030, "top": "封尾"},
    "cleanser":    {"zh": "洗面奶", "color": "#49b4e0", "h": 0.140, "w": 0.055, "t": 0.030, "top": "封尾"},
}

#: 立着时底面的半径（m）。杯子的两个值是 2026-11-20 用第三视角当参照反推的：只靠腕部视角拟合底面圆，弧只有朝相机的半边，
#: 半径会被高估约 1 cm、圆心跟着往后跑；把半径固定成这里的值，圆心才稳。洗手液 / 洗面奶的底不是圆，不做圆拟合。
BASE_R = {c: float(g["base_r"]) for c, g in SCENE["cups"].items()}
for _n, _e in {**SCENE["items"], **SCENE["cups"]}.items():         # 尺寸以 config/scene.json 为准
    INFO[_n].update({k: float(_e[k]) for k in ("h", "w", "t")})

#: 每件物品怎么拿（2026-11-22 整轮做下来定的）。grasp_z = 顶抓时 TCP 的高度；from_top = 夹点离「朝上那端」多远（按顺序试）；
#: touch = 先用指尖探台面再夹（很薄的东西）；payload = 重力补偿用的重量 kg。
HANDLING = {
    "toothpaste":  {"grasp_z": 0.019, "from_top": (0.03, 0.045, 0.06), "force": 0.5, "payload": 0.15, "touch": False},
    # 牙刷要夹刷柄（尾部朝外躺）：夹刷头下面的细颈会滑掉（11-22 黑牙刷），刷头朝上放进杯子重心高、会翻出来（米色牙刷）
    "brush_black": {"grasp_z": 0.014, "from_top": (0.065, 0.075, 0.055), "force": 0.5, "payload": 0.02, "touch": True},
    "brush_cream": {"grasp_z": 0.014, "from_top": (0.065, 0.075, 0.055), "force": 0.5, "payload": 0.02, "touch": True},
    # 竖立：夹得越靠朝上端，夹点越高，工具能放得越平（物品越接近竖直）。斜度要小于它自己会倒的角度：
    # 洗手液底宽 5 cm、重心高约 7 cm → 约 20°；洗面奶立在 4 cm 的盖上、重心高约 6 cm → 约 18°。
    # 以前夹在中段、斜 26~30° 再「扶正」，松手就倒（洗面奶 1/6）。
    "cleanser":    {"grasp_z": 0.019, "from_top": (0.018, 0.025, 0.035), "force": 0.5, "payload": 0.12, "touch": False,
                    "plows": (10, 12, 14, 16, 18, 20, 22, 26), "right": False,
                    "stand_len": 0.135, "move": {"z_top": 0.113, "width": 0.03, "below_top": 0.03, "retreat": "axis"}},
    "handwash":    {"grasp_z": 0.022, "from_top": (0.045, 0.055, 0.065), "force": 0.6, "payload": 0.30, "touch": False,
                    "plows": (8, 10, 12, 14, 16, 18, 22, 26), "right": False,
                    "stand_len": 0.175, "move": {"z_top": 0.156, "width": 0.05, "below_top": 0.05, "retreat": "back"}},
}
#: 整理顺序：先杯里的（牙膏最先，它靠外侧杯壁），最后是立在台面上的大件
ORDER = ("toothpaste", "brush_black", "brush_cream", "handwash", "cleanser")
#: 夹住以后夹口应该在这个范围（mm）；不在就是夹错了东西 / 夹歪了，放下重来
GAP_MM = {"toothpaste": (22, 40), "brush_black": (8, 26), "brush_cream": (8, 26), "cleanser": (15, 50), "handwash": (20, 50)}
