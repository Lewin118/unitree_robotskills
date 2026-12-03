# g1d-r1d-navigation safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the repository's the [Safety](../../README.md#safety) section of the repository README.

The unified navigation preview CLI entry point provides only a local no-motion preview; it is not a physics simulation. This entry point has no implementation of connection checks, inverse kinematics, obstacle avoidance, contact force control or emergency stop. `--mode hardware` and any non-`preview` configuration are rejected. The robot model in the configuration only verifies that the declarations are consistent; it cannot confirm the actual device.

Exception: `src/navi_agent/` is a separate real-robot runtime that drives base motion. It has lidar reflex-layer speed limiting, a command watchdog and a software stop, but none of these can replace a hardware emergency stop; before use, read the safety layers and the on-site checklist in that skill's README.

All model outputs and plans should be treated as inputs that still need to be verified. Real-robot interface integration must be designed separately; execution must not be started merely by removing the mode check.

## Scenario requirements

- **Navigation**: handle localization failure, obstacles, dynamic scenes, map changes and task timeouts; a goal point is not the same as a safely traversable route.
