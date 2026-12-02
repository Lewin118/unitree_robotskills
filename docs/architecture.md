# Architecture and conventions

English | [中文](architecture.zh.md)

This document describes the architecture and conventions shared by every skill in the RobotSkills library. For the workflow, interfaces and parameters of a particular skill, see the README and documents in that skill's directory.

## Layers

```mermaid
flowchart TD
    U[User instruction] --> A[Agent: large model + agent harness]
    A --> S[Skill: instructions and tools]
    S --> R[Robot interface: SDK / DDS and others]
    R --> H[Unitree robot]
    H -. Camera images and execution feedback .-> A
```

- **User**: states the task in natural language.
- **Agent**: a general-purpose large model running in an agent harness. It must be able to read images and call tools. Users configure the model and the agent themselves; the library does not provide model access.
- **Skill**: tells the agent how to do the task and provides the tools the task needs.
- **Robot interface**: wraps the low-level communication, such as Unitree SDK2 / DDS, and turns tool calls into robot motion.
- **Robot**: carries out the motion and returns camera images and state to the agent.

## What a skill contains

Each skill is a self-contained directory under `skills/`, named `<robot>-<task>`.

| Part | Purpose |
| --- | --- |
| Instructions | `SKILL.md`: how to perform the task, what to check at each step and when to stop |
| Tools | Scripts, CLIs, a local service or MCP tools: capture images, move, open and close the gripper, return home and so on, all with bounds |
| Configuration and calibration | Parameters of the robot, the cameras and the scene |
| Documentation | A README for people: installation, calibration, usage and known limitations |
| Tests | Offline checks that need no hardware and no network |

Skills do not depend on each other: each manages its own dependencies, configuration and code. Adding or changing one skill does not affect the others.

## Skill requirements

Every skill must meet these three requirements:

1. The skill directory contains a `SKILL.md`.
2. `SKILL.md` starts with YAML frontmatter with these fields:
   - `name`: lowercase letters, digits and hyphens only, identical to the skill's directory name (for example `g1d-chess`).
   - `description`: what the skill does and when to use it, at most 1024 characters.
   - The only optional fields are `license`, `compatibility`, `metadata` and `allowed-tools`.
3. The shell scripts in the skill have valid syntax.

## The loop

The agent completes a task by repeating observe → reason → act → verify:

1. **Observe**: fetch raw camera images and the robot state through the tools.
2. **Reason**: the model reads the images, judges the state of the scene and decides the next step.
3. **Act**: the tool runs its preflight checks, then drives the robot.
4. **Verify**: read the images or the feedback again, confirm the result, then continue, retry or stop.

## What the model does and what code does

- **The model looks and judges**: it interprets the images, chooses targets and judges whether each step succeeded.
- **Code computes and moves**: coordinate conversion, inverse kinematics, collision and limit checks, trajectory generation, motor control, watchdogs and stopping.
- Every model output is treated as an input that still has to be verified. Tools check before they execute and refuse when a check fails; the model cannot bypass these constraints.
- For irreversible actions, such as releasing the gripper, a skill may require the user to confirm first.

## Two ways to execute

- **Online closed loop**: the model takes part throughout, looking, deciding and verifying at every step. This suits tasks where the scene keeps changing.
- **Compile offline, then execute**: the model plans first, the plan is compiled offline with on-site measurements into complete trajectories, and execution needs no step-by-step direction from the model. This suits tasks whose trajectories can be fixed in advance.

## How a skill connects to an agent

A skill uses one or more of the following, as the task requires:

- **Instructions plus command-line scripts**: the agent reads `SKILL.md` and calls the scripts step by step in a terminal.
- **Local service**: a long-running process owns preflight, execution and stopping; the agent submits actions through commands or an API.
- **MCP tool server**: exposes robot capabilities as MCP tools, so any agent harness that supports MCP can connect.

## Shared conventions

- **Units and frames**: positions in metres, angles in radians, and coordinate frames stated explicitly in the skill's documentation.
- **Configuration and calibration**: the calibration shipped with a skill comes from a reference setup and is only a starting point. Recalibrate as the skill's documentation describes for every new robot or site.
- **Secrets**: model keys and robot credentials come from the local environment and never enter Git.
- **Testable offline**: tests do not connect to hardware or the network by default.
- **Run records**: keep the images, decisions and results of each run for review.
- **Bilingual documents**: documents come in pairs, such as `README.md` and `README.zh.md`.
- **Safety**: every skill follows [Robot execution safety](safety.md).
