# Robot execution safety

English | [中文](safety.zh.md)

These are the safety requirements shared by every skill in the library. The protections a particular skill implements, its capability boundaries and its known limitations are in the `safety.md` in that skill's directory and in its other documents; the skill's own documentation takes precedence.

## Principles

1. **Skills drive real robots.** Know what motion a skill will produce before you run it.
2. **Every model output is an input that still has to be verified.** Targets, poses and plans from the model must pass the tools' checks, and the model must not bypass the tools' constraints.
3. **A software stop does not replace the hardware emergency stop.** Stops, watchdogs and speed limits in software can all fail; a working hardware emergency stop must be on site.
4. **The configuration and calibration shipped with a skill come from a reference setup.** Recalibrate and re-check for every new robot or site.
5. **Software checks have limits.** A skill usually checks only the objects and constraints it knows about. It does not detect people or unregistered objects.
6. **Offline validation does not replace on-site acceptance.** Passing preview and simulation does not make a real-robot run safe.

## Before running on a real robot

1. Verify the robot model, SDK and firmware versions, connection, control authority and device state.
2. Calibrate the cameras, the end effector and the task scene; define coordinate frames and units explicitly.
3. Set explicit bounds for position, joints, velocity, acceleration, contact force and workspace.
4. Verify the motion again after planning and before every execution.
5. Set task and per-step timeouts and an independent execution watchdog, and handle communication loss.
6. Provide a way to cancel the task, stop and enter a safe state, and confirm first that the on-site emergency stop works.
7. Start with no-motion checks and suitable simulation, then validate on the real robot step by step in an isolated area under supervision.

## While running

- Keep a person on site throughout, the hardware emergency stop within reach, and the workspace clear of unrelated people and objects.
- Stop when the visual result is uncertain; do not continue on an assumption.
- Limit the number of automatic retries, and do not repeat a motion when the state of the scene is uncertain.
- Releasing torque, disconnecting or restarting the control program can all drop the arm. Move the arm to a safe pose or support it by hand first.
- Confirm irreversible actions, such as releasing the gripper, before they run.
- When something goes wrong, follow the on-site emergency stop and isolation procedure first, then collect logs.

## Notes by type of motion

- **Arms and grippers**: check the range of motion, the clearance to the table and surrounding objects, the grasp state and the retreat path.
- **Contact tasks**: when a tool has to touch a surface or an object, verify the contact height and the force limits so that neither the tool nor the robot is loaded.
- **Mobile base**: handle localisation loss, obstacles, dynamic scenes and map changes. A reachable goal does not mean the route is safe to travel.

## What every skill should state

- Which ways of running it supports: local preview, simulation or real robot.
- The hardware model, software versions and configuration it applies to.
- The protections it implements, the ones it does not, and its known limitations.
- The on-site checklist before a run.

## Records and data

- Publish on-site images, maps and logs only with authorisation, and remove personal and site information first.
- Model keys and robot credentials come from the local environment or a secret manager and never enter Git.

## Reporting safety issues

Do not reproduce safety issues on an unsupervised real robot. Report security issues privately to the maintainers, without public exploit details or credentials.
