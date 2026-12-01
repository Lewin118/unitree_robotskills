"""把机器人能力（r1task.agent.tools）以 MCP 工具的形式暴露出去，给 DSH（DeepSeek Harness）等外部 agent 用。
DSH 里的模型看到的工具名是 mcp__r1robot__<tool>，和 LangGraph 图用的是同一组函数、同一把机械臂锁。

    python -m r1task.agent mcp                 # stdio（DSH 用 config/dsh/r1-robot.cordis.yml 拉起）
    python -m r1task.agent mcp --http 8765     # Streamable HTTP：http://127.0.0.1:8765/mcp
"""
from __future__ import annotations

import json

from mcp.server.mcpserver import MCPServer

from . import tools

INSTRUCTIONS = """这是一条真实的 Unitree R1-7a 单臂机械臂（Dex1-1 二指夹爪 + 腕部相机 + 一个第三视角相机），在整理一个洗漱台。
物品：toothpaste 牙膏、brush_black 黑牙刷、brush_cream 米色牙刷（这三件放进杯子）；handwash 洗手液、cleanser 洗面奶（竖立回原位）；
cup_green 绿杯、cup_pink 粉杯。原位来自记忆地图。
用法：先 observe 看台面；再逐件 tidy_item；一件没成可以再 observe 后重试；全部做完 park。也可以直接 run_workflow 跑整轮业务工作流（LangGraph）。
动机械臂的工具一次只能一个人用，返回「机械臂正被占用」时等一会儿。改业务参数用 get_workflow / update_workflow（会校验安全范围）。"""

mcp = MCPServer(name="r1robot", title="R1-7a 洗漱台整理", instructions=INSTRUCTIONS, version="1.0")


def _j(x) -> str:
    return json.dumps(x, ensure_ascii=False, default=str)


@mcp.tool(description="看一眼台面（腕部相机，机械臂会抬起来左右转着看）：每件东西的姿态 lying/standing、位置 (x,y) 米、离原位多少厘米、在哪个杯里。")
def observe() -> str:
    return _j(tools.observe())


@mcp.tool(description="世界模型：每件的原位、最近一次看到的位置和状态（ok / lying / moved / missing …）、当前计划。不动机械臂。")
def world() -> str:
    return _j(tools.world())


@mcp.tool(description="读当前业务工作流（顺序、每件的抓取参数、重试 / 复看 / 速度设置）和每件累计成功率。")
def get_workflow() -> str:
    return _j(tools.get_workflow())


@mcp.tool(description="改业务工作流：patch 是按层合并的 JSON（settings / items.<物品名> / order），校验安全范围通过才保存。")
def update_workflow(patch: dict) -> str:
    return _j(tools.update_workflow(patch, who="dsh"))


@mcp.tool(description="把两只空杯子摆回记忆里的原位（会动机械臂）。")
def cups_home() -> str:
    return _j(tools.cups_home(who="dsh"))


@mcp.tool(description="整理一件物品（会动机械臂，约 1~3 分钟）：看 → 规划 → 放进杯子 / 竖到原位 → 看图复看。name 取 toothpaste / brush_black / brush_cream / handwash / cleanser。")
def tidy_item(name: str) -> str:
    return _j(tools.tidy_item(name, who="dsh"))


@mcp.tool(description="收回折叠位并断力（收尾或长时间不用时调）。")
def park() -> str:
    return _j(tools.park(who="dsh"))


@mcp.tool(description="跑一整轮业务工作流（LangGraph：杯子归位 → 逐件整理 → 复盘重试 → 收尾）。items 为空 = 按工作流顺序全做。耗时几分钟到十几分钟。")
def run_workflow(items: list[str] | None = None, reason: str = "rule") -> str:
    from .graph import run
    return _j(run(items or None, reason=reason))


@mcp.tool(description="在看板上问现场的人一个是 / 否问题（比如「洗面奶立住了吗」），等最多 timeout_s 秒。")
def ask_human(question: str, timeout_s: float = 60) -> str:
    return _j(tools.ask_human(question, timeout_s))


def main(http_port: int | None = None) -> None:
    if http_port:
        mcp.run("streamable-http", host="127.0.0.1", port=http_port)
    else:
        mcp.run("stdio")
