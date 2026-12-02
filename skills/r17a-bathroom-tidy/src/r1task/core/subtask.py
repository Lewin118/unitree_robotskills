"""子任务和场景包的定义。通用层只认这两个数据结构，不认识任何具体物品。"""
from __future__ import annotations

import importlib
from dataclasses import dataclass, field
from typing import Callable

#: 失败归因（所有场景共用，统计 / 复盘按它聚合）
FAILURES = {"setup": "起始条件不满足（不计入成绩）", "perceive": "没看到 / 认错", "plan": "规划不出来", "grasp": "抓空 / 夹偏",
            "drop": "路上掉了", "collide": "碰到别的东西 / 撞停", "place": "放了但位置或姿态不对", "topple": "放下后倒了",
            "regress": "这一步成了，但把之前摆好的弄坏了", "unsure": "判不出来", "other": "其他"}


@dataclass
class Subtask:
    """一个可以单独练、单独判、单独统计的最小任务。

    check(ctx)  → list[str]   起始条件哪里不满足（空 = 可以开始）。只看不动。
    run(ctx)    → dict        执行，返回 {ok, why, fail(失败归因), place_err_cm?…}
    guard(ctx, before) → list[str]  做完后别的东西有没有被弄坏（连锁反应）；非空则记 regress
    """
    id: str
    title: str
    setup: str                                  # 给人看的：每次练习前怎么摆
    check: Callable[[dict], list[str]]
    run: Callable[[dict], dict]
    guard: Callable[[dict, dict], list[str]] | None = None
    level: int = 1                              # 1 单物品 / 2 两件有交互 / 3 整轮
    focus: tuple[str, ...] = ()                 # 这个子任务关心的物品：看的时候要把它们看全
    needs: tuple[str, ...] = ()                 # 先修：这些子任务达标了才允许练 / 组合
    note: str = ""


@dataclass
class Pack:
    """一个业务场景：子任务清单 + 组合 + 看世界的方法。"""
    name: str
    title: str
    observe: Callable[..., dict]                # observe(focus=[物品]) 看一眼并写回位置记忆，返回快照（check / guard 用）
    subtasks: dict[str, Subtask] = field(default_factory=dict)
    sequences: dict[str, list[str]] = field(default_factory=dict)
    park: Callable[[], None] | None = None

    def add(self, st: Subtask) -> Subtask:
        self.subtasks[st.id] = st
        return st


def load_pack(name: str = "bathroom") -> Pack:
    return importlib.import_module(f"r1task.packs.{name}").PACK
