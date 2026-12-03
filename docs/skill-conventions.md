# Skill requirements and conventions

English | [中文](skill-conventions.zh.md)

This document describes the requirements and conventions shared by every skill in the RobotSkills library. For the workflow, interfaces and parameters of a particular skill, see the README and documents in that skill's directory.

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

## Shared conventions

- **Units and frames**: positions in metres, angles in radians, and coordinate frames stated explicitly in the skill's documentation.
- **Configuration and calibration**: the calibration shipped with a skill comes from a reference setup and is only a starting point. Recalibrate as the skill's documentation describes for every new robot or site.
- **Secrets**: model keys and robot credentials come from the local environment and never enter Git.
- **Run records**: keep the images, decisions and results of each run for review.
- **Bilingual documents**: documents come in pairs, such as `README.md` and `README.zh.md`.
- **Safety**: every skill follows the [Safety](../README.md#safety) section of the README.
