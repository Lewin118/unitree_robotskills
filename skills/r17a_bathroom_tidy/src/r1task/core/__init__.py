"""通用范式层（和具体场景无关）：子任务 Subtask、场景包 Pack、单项练习 trial、组合 sequence。
场景相关的东西（物品、原位、怎么抓放、怎么判）全在 r1task/packs/<场景>.py，以「包」的形式插进来。见 docs/architecture.zh.md。

    python -m r1task.core list                     # 课程表 + 每个子任务的成绩
    python -m r1task.core check  <子任务>           # 只看不动：起始条件满足吗
    python -m r1task.core trial  <子任务> -n 5      # 单项练习 n 次（每次等人摆好 → 自动录制 → 做 → 判 → 记成绩）
    python -m r1task.core seq    <组合>             # 跑一个组合（只允许由已达标的子任务组成）
"""
