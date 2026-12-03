# r1d-sandwich 安全说明

[English](safety.md) | 中文

本文是本技能专属的安全边界。所有技能共同遵守的要求见仓库的仓库 README 的[安全](../../README.zh.md#safety)一节。

R1-D 三明治（`r1d-sandwich`）通过本机 EEF 服务驱动真机。服务以固定升降 `0.522` m 启动，每一次运动都需要用户明确授权。阶段之间只用关节空间 `home`，夹爪开度至少 `0.1` 才能搬运，烤面包机挪动后要重新核对障碍盒。服务会检查 IK、碰撞、桌面和已登记障碍约束，但不能识别人、食物、松散物体，也不能确认物体是否附着。见其 [SKILL.zh.md](SKILL.zh.md) 与 [README](README.zh.md)。
