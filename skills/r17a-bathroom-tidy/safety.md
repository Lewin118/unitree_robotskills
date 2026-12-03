# r17a-bathroom-tidy safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the repository's the [Safety](../../README.md#safety) section of the repository README.

R1-7a bathroom counter tidy (`r17a-bathroom-tidy`) drives a real arm through its own controller (`slow_move`, the official r1-7a_sdk plus the bundled patch), the only process on the serial port. Every skill plans its whole path and checks the hand, the arm and the held item against the tabletop, the walls, the cups and standing items before it moves; a program exception stops the run. It does not detect people or objects the model was not asked about, and the dashboard stop only takes effect after the current item. Torque may be released only in the folded rest pose, which is what its park command does; releasing it anywhere else drops the arm. The calibration, memory map and scene constants shipped with it belong to a reference setup. See its [SKILL.md](SKILL.md) and [runbook](docs/runbook.md).
