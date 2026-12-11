"""Task-space waypoints in base-frame metres, relative to the current garment."""

from dataclasses import dataclass

import numpy as np

from perception.table_plane import check_bounds, point

STAGES = (
    "right_sleeve",
    "left_sleeve",
    "collar_fold",
    "rotate_stack",
    "stack_fold",
    "relocate_stack",
    "verify_stack",
)
SIDES = ("left", "right")


@dataclass
class Step:
    targets: dict
    grips: dict


def plan(stage, cues, scene, policy):
    table = scene["table_z_m"]
    height = scene["tip_height_m"]
    steps = []

    def move(xys, h, grips=None):
        for xy in xys.values():
            check_bounds(scene, xy)
        steps.append(Step({s: [*xy, table + h] for s, xy in xys.items()}, grips or {}))

    def annotate(sides, key):
        return {s: point(scene, cues[s][key]) for s in sides}

    if stage == "verify_stack":
        if cues.get("folded") is not True:
            raise ValueError("inspect the released stack before confirming completion")
        return steps, True

    if stage == "rotate_stack":
        edge = point(scene, cues["edge_end"]) - point(scene, cues["edge_start"])
        initial = np.asarray(cues["initial_direction_xy"], dtype=float)
        if (
            initial.shape != (2,)
            or not np.isfinite(initial).all()
            or min(np.linalg.norm(edge), np.linalg.norm(initial)) < 1e-5
        ):
            raise ValueError("mark a directed material edge in both views")
        angle = np.degrees(np.arctan2(initial[0] * edge[1] - initial[1] * edge[0], initial @ edge))
        residual = -policy["rotation_target_deg"] - angle
        residual = (residual + 180) % 360 - 180
        if abs(residual) <= policy["rotation_tolerance_deg"]:
            return steps, True
        pivot, contact = point(scene, cues["pivot"]), point(scene, cues["contact"])
        if np.linalg.norm(contact - pivot) < 0.005:
            raise ValueError("contact requires a lever arm about the visible pivot")
        is_first = cues.get("_first_stroke", abs(angle) < 1e-6)
        limit = policy["rotation_first_deg"] if is_first else policy["rotation_max_deg"]
        sweep = float(np.clip(residual, -limit, limit))
        move({"right": contact}, height + 0.04, {"right": "open"})
        for a in np.linspace(0, np.radians(sweep), 9):
            c, s = np.cos(a), np.sin(a)
            xy = pivot + np.array([[c, -s], [s, c]]) @ (contact - pivot)
            move({"right": xy}, height)
        move({"right": xy}, height + 0.04)
        return steps, False

    if stage == "relocate_stack":
        start, end = point(scene, cues["center"]), point(scene, cues["destination"])
        delta = end - start
        end = start + delta * min(1.0, policy["relocation_max_m"] / max(np.linalg.norm(delta), 1e-9))
        move({"right": start}, height + 0.04, {"right": "open"})
        move({"right": start}, height)
        move({"right": end}, height)
        move({"right": end}, height + 0.04)
        return steps, True

    sides = (stage.split("_")[0],) if stage.endswith("_sleeve") else SIDES
    phase = cues["phase"]
    if phase == "approach":
        pick = annotate(sides, "grasp")
        move(pick, height + 0.04, dict.fromkeys(sides, "open"))
        return steps, False
    if phase == "grasp":
        pick = annotate(sides, "grasp")
        for side in reversed(sides):
            move({side: pick[side]}, height)
            steps.append(Step({}, {side: "closed"}))
        move(pick, height + policy["sleeve_lift_m"])
        return steps, False
    if phase != "land":
        raise ValueError("expected approach, grasp or land")
    # The service supplies measured TCP positions after closure.
    pick = {side: np.array(cues["_held_xy"][side]) for side in sides}
    land = annotate(sides, "land")
    if (
        stage == "right_sleeve"
        and np.linalg.norm(land["right"] - pick["right"]) > policy["right_inward_limit_m"]
    ):
        raise ValueError("choose a right-sleeve landing nearer the crease")
    crest = (
        policy["sleeve_crest_m"]
        if len(sides) == 1
        else policy["collar_crest_m"]
        if stage == "collar_fold"
        else policy["stack_crest_m"]
    )
    move({s: (pick[s] + land[s]) / 2 for s in sides}, height + crest)
    move(land, height)
    steps.append(Step({}, dict.fromkeys(sides, "open")))
    move(land, height + 0.04)
    return steps, True
