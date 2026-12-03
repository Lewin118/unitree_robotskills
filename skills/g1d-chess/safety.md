# g1d-chess safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the Safety section of the repository README.

Chinese chess (Xiangqi) includes real robot SDK interfaces, inverse kinematics, services and execution scripts; its configuration and capability boundaries must be checked against its [SKILL.md](SKILL.md) and [runtime guide](docs/runtime.md). The limitations of the navigation preview entry point do not apply to the chess entry point.

## Scenario requirements

- **Board games**: re-check board state, game rules, pick and place targets and grasp state; stop when vision is uncertain and do not continue on assumptions.
