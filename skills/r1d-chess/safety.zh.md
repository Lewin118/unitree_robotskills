# r1d-chess 安全说明

[English](safety.md) | 中文

本文是本技能专属的安全边界。所有技能共同遵守的要求见仓库的仓库 README 的[安全](../../README.zh.md#safety)一节。

R1-D 中国象棋（`r1d-chess`）同样通过自带的象棋服务和内置的机器人运行时驱动真机。它的 `config/` 随包附带的是一台参考机器人的标定结果：走子之前先按其 [setup 说明](setup/README.zh.md) 完成上线，并按其 [SKILL.zh.md](SKILL.zh.md) 和 [操作手册](docs/operation_manual.zh.md) 核对能力边界。

## 场景要求

- **棋类**：复核棋盘状态、棋规、取放目标、抓取状态；视觉不确定时停止，不凭假设继续。
