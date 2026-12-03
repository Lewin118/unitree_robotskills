# g1d-gomoku 安全说明

[English](safety.md) | 中文

本文是本技能专属的安全边界。所有技能共同遵守的要求见仓库的仓库 README 的[安全](../../README.zh.md#safety)一节。

五子棋包含相机、SDK、FK/IK 与持续控制工具，必须先核对私有配置、标定、发布器健康和动作证据。松爪须记录明确用户确认，释放后连续回撤并验证归位；模型不得绕过这些条件。接口与已知边界见 [自主轮次说明](docs/autonomous_play.zh.md) 和 [硬件接入](docs/hardware_integration.zh.md)。

## 场景要求

- **棋类**：复核棋盘状态、棋规、取放目标、抓取状态；视觉不确定时停止，不凭假设继续。
