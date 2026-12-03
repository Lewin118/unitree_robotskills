# g1d-gomoku safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the repository's the [Safety](../../README.md#safety) section of the repository README.

Gomoku includes camera, SDK, FK/IK and persistent control tools; the private configuration, calibration, publisher health and motion evidence must be checked first. Releasing the gripper requires a recorded explicit user confirmation; after release, the robot must retreat continuously and the return home must be verified; the model must not bypass these conditions. For interfaces and known boundaries, see the [autonomous round guide](docs/autonomous_play.md) and [hardware integration](docs/hardware_integration.md).

## Scenario requirements

- **Board games**: re-check board state, game rules, pick and place targets and grasp state; stop when vision is uncertain and do not continue on assumptions.
