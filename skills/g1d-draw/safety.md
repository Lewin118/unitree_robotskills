# g1d-draw safety

English | [中文](safety.zh.md)

This is the safety boundary specific to this skill. The requirements shared by every skill are in the repository's the [Safety](../../README.md#safety) section of the repository README.

Painting provides a G1-D / Dex1 hardware backend, connection and feedback checks, URDF / IK compilation, execution stop and control authority management. Compilation and runs still require models, tools and on-site measurements that match the actual device.

Painting currently retains checks for stale feedback, publish failures, control mode changes, sustained tracking errors, contact-point arrival, minimum lift-off height and offline joint limits; the position and orientation of in-air (off-paper) targets and the joint deviation of the final rest pose are recorded to the log and are not used as strict arrival thresholds. A program stop is not the same as an on-site hardware emergency stop, and there is currently no automatic collision detection, closed-loop contact force control or temperature / current threshold protection.

## Scenario requirements

- **Painting**: check pen-tip contact, table height, range of motion and force limits, and avoid collisions of the tool or the robot body.
