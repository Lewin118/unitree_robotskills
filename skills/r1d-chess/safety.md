# r1d-chess safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the repository's the [Safety](../../README.md#safety) section of the repository README.

Chinese chess on R1-D (`r1d-chess`) also drives a real robot through its own chess service and bundled robot runtime. Its `config/` ships the calibration results of a reference robot: complete the bring-up in its [setup guide](setup/README.md) before any move, and check the capability boundaries in its [SKILL.md](SKILL.md) and [operation manual](docs/operation_manual.md).

## Scenario requirements

- **Board games**: re-check board state, game rules, pick and place targets and grasp state; stop when vision is uncertain and do not continue on assumptions.
