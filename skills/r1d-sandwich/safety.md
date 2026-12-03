# r1d-sandwich safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the repository's the [Safety](../../README.md#safety) section of the repository README.

R1-D sandwich (`r1d-sandwich`) drives a real robot through a local EEF service. Start it with a fixed lift of `0.522` m, and require explicit user authorisation for every motion. Use joint-space `home` between stages, carry only after the gripper opening is at least `0.1`, and verify the toaster obstacle box after moving it. The service checks IK, collision, table and registered obstacle constraints, but it does not detect people, food, loose objects or grasp attachment. See its [SKILL.md](SKILL.md) and [README](README.md).
