"""English text for the skill catalog (the Chinese source of truth is skill_catalog.CATALOG).

Keys and item counts must match skill_catalog.CATALOG / HELPERS and core.subtask.FAILURES;
`scripts/py -m r1task.real.skill_catalog --check` verifies this. `fails` holds an English gloss of each Chinese
`why` string (the `why` itself stays Chinese at runtime). docs/skills.md is generated from this file.
"""
from __future__ import annotations

EN: dict[str, dict] = {
    # ------------------------------------------------------------------ manipulation
    "into_cup": {
        "name": "Put into a cup",
        "summary": "Top-grasp a lying slender item near its far end (the end pointing away from the base) → lift → turn it vertical "
                   "(relax the grip force so it hangs plumb between the fingers) → carry it above the cup mouth → feed it straight down → "
                   "release → retreat. The lower end travels along the vertical line above the cup centre; when a straight carry is not "
                   "possible, first retract to 20 cm from the base and go around by turning J1 only.",
        "applies": "Toothpaste, black toothbrush, cream toothbrush (lying, with the far end within reach)",
        "pre": ("The target cup is standing and its position confidence is ≥ 0.6 (two close looks agree)",
                "The far end of the item is fully in frame; a toothbrush seen only in part gets one more look of its own before acting",
                "While reaching for the grasp, lifting and turning vertical, the hand (fingers + palm + wrist camera housing) "
                "never enters the cylinder of a cup or of a standing item"),
        "params": {"from_top": "Distance of the grasp point from the far end (tried in order); "
                               "when the item touches a cup, take the one further back",
                   "grasp_z": "Height of the grasp point above the tabletop",
                   "force": "Grip force",
                   "hang_force": "Grip force to relax to after turning vertical so the item hangs plumb (not given = no relaxing)",
                   "payload": "Weight of the item in the hand (for gravity compensation)",
                   "touch": "For thin items, probe the tabletop with the fingertips before closing",
                   "aim_out": "How far outside the cup centre the grasp point aims (negative = inside)",
                   "gap_mm": "Range the jaw opening should be in once the item is gripped"},
        "fails": ("Empty grasp",
                  "A jaw opening of N mm does not look like this item (wrong item gripped / gripped askew)",
                  "Dropped while lifting",
                  "Dropped while relaxing the grip force",
                  "Dropped on the way"),
        "verify": "One look at the cup: one end of the item falls inside the cup-mouth ring (pixel evidence, belief.in_cup_evidence) "
                  "+ the multimodal model judging from the image; when the two disagree and the image judgement's confidence is < 90%, "
                  "the pixel evidence decides",
        "evidence": "2026-11-26 full runs ep68–76: toothpaste 8/8, black toothbrush 7/9, cream toothbrush 8/9",
        "used_by": "tidy_run.do_item (items with skill = into_cup in the workflow)",
    },
    "stand_at": {
        "name": "Stand at the home position (hanging placement)",
        "summary": "Top-grasp near the top end (the end that should point up) → lift → turn vertical in the air → translate to above the "
                   "foot point (where the bottom of the item lands) → lower straight down to 3 mm above the tabletop → release. "
                   "One continuous motion: it does not stand the item up in place first and then move it. "
                   "Landing compensation lead / side (how far in front of / to the side of the grasp point the lower end of the item lands, "
                   "measured from replays); the lowering depth is verified at planning time.",
        "applies": "Items that hang down between the fingers (hang = 1 in the workflow): hand wash",
        "pre": ("It is lying, with the top end (the pump head) pointing away from the base",
                "The hand can come down all around the foot point (collision check)"),
        "params": {"from_top": "Distance of the grasp point from the top end",
                   "stand_len": "Length below the grasp point to assume once the item is vertical",
                   "hang": "1 = hanging placement",
                   "lead": "How far to pull the grasp point back (the lower end lands in front of the grasp point)",
                   "lower": "How much lower than the length-based height to release",
                   "force": "Grip force",
                   "plows": "Candidate tool pitch-down angles for setting down"},
        "fails": ("Empty grasp (jaw opening closed to 0)",
                  "Dropped while lifting",
                  "Dropped on the way (jaw opening closed to 0)",
                  "Did not reach the target pose (the hand was blocked)"),
        "verify": "One look at the foot point + the multimodal model judging from the image; "
                  'an item is accepted as standing only "within 7 cm of the home position"',
        "evidence": "2026-11-26 full runs: hand wash 8/8 (in 1 run the fingers came down on the bottle body on the first grasp attempt "
                    "and were blocked by it; it succeeded after looking again)",
        "used_by": "tidy_run.do_item (skill = stand_up+move_standing, hang ≥ 0.9)",
    },
    "upright": {
        "name": "Align vertical, then place (switch arm configuration)",
        "summary": "An item gripped rigidly can normally only touch the tabletop at a tilt. After switching to the arm configuration with "
                   "the elbow to the side (J3 ≈ 90°, J5 ≈ −80°) the tool can be level and the item is ≤ 3° from vertical: "
                   "raise → switch arm configuration in joint space to above the foot point → lower straight down → release → "
                   "retreat horizontally → lift → switch back to the normal arm configuration. Every segment passes sweep_ok.",
        "applies": "Items that do not rotate between the fingers once gripped (hang = 0, upright = true in the workflow): facial cleanser",
        "pre": ("Get the grasp and the lift from plan_stand_at first",
                "No standing item on either side of the foot point blocks the hand: the facial cleanser must be placed before the hand wash",
                "The whole switch-arm-configuration path touches neither the tabletop, the two side walls, "
                "the block behind the items (skills.BLOCKS) nor the cups"),
        "params": {"upright": "This path is taken only when true",
                   "stand_len": "Length below the grasp point (sets the release height)",
                   "lead": "How far to pull the grasp point back",
                   "side": "Sideways compensation of the grasp point"},
        "fails": ("(When no plan is found, it falls back to stand_tilt.)",
                  "Empty grasp (jaw opening closed to 0)",
                  "Dropped while lifting"),
        "verify": "belief.stand_check: one look from each of two positions; the positions where the top end projects onto the tabletop "
                  "differing by > 4.5 cm = standing, < 2.5 cm = lying",
        "evidence": "2026-11-26 full runs ep69–76: the facial cleanser stayed standing in all 6 runs (in 2 of them the old single-view "
                    "re-check look misjudged it; that has been replaced by two-view parallax)",
        "used_by": "tidy_run.do_item → skills.stand_up (when plan['upright'] exists)",
    },
    "stand_tilt": {
        "name": "Touch down tilted, then straighten",
        "summary": "An item gripped rigidly is still tilted 25–40° in the normal arm configuration: lower slowly until it touches the "
                   "tabletop → relax the grip force to right_force → move the grasp point back along an arc centred on the foot point "
                   "so the item straightens between the fingers → release slowly.",
        "applies": "Fallback for the facial cleanser when no plan is found for upright",
        "pre": ("At the foot point the bottom of the item can be braced against the tabletop",
                "plan['arc_ok']: the straightening arc is feasible"),
        "params": {"right": "Whether to straighten",
                   "right_force": "Grip force while straightening (facial cleanser 0.12–0.18)",
                   "plows": "Candidate tool pitch-down angles for setting down"},
        "fails": ("Did not stay standing",),
        "verify": "Same as upright",
        "evidence": "2026-11-25: facial cleanser about 2/12, success is a matter of luck; from 2026-11-26 it is only a fallback",
        "used_by": "skills.stand_up → place_upright",
    },
    "stand_up": {
        "name": "Stand up in place",
        "summary": "No foot point is given: stand the item up near where it lies (search shifts of 0–9 cm forward and back along its axis "
                   "for one that has a solution).",
        "applies": "When the path that stands it directly at the home position is not feasible and it has already been pulled closer once",
        "params": {"from_top": "Distance of the grasp point from the top end",
                   "plows": "Candidate tool pitch-down angles for setting down"},
        "fails": ("Empty grasp (jaw opening closed to 0)",
                  "Dropped while lifting"),
        "verify": "Same as stand_at; if it stands > 3 cm from the home position, move it with move_standing afterwards",
        "evidence": "2026-11-23: the hand wash stayed standing 2 times; since then mostly replaced by stand_at",
        "used_by": "tidy_run.do_item (plan_stand_at has no solution and pull_closer has already been done)",
    },
    "move_standing": {
        "name": "Move back to the home position while standing",
        "summary": "Grasp the upper part of a standing item at a tilt → lift → translate → touch the tabletop and set it down. "
                   "For an item whose head is wider than its neck (hand wash), retreat horizontally after releasing, then lift.",
        "applies": "Hand wash / facial cleanser that is already standing but > 3 cm from the home position",
        "pre": ("It really is standing (a bottle lying with its head pointing away from the base looks the same from above as a standing one; "
                "a misjudgement leads to an empty grasp)",),
        "params": {"move.z_top": "Height of the top face of the item",
                   "move.width": "Width at the place that is gripped",
                   "move.below_top": "How far below the top face the grasp point is",
                   "move.retreat": "back = retreat horizontally first"},
        "fails": ("No pitch-down angle lets grasp → lift → translate → set down work end to end",
                  "Empty grasp",
                  "Dropped on the way"),
        "verify": "After a scan, check whether it is still standing and how far it is from the home position",
        "evidence": "Used in the third-person-camera flow on 2026-11-20 to 23; rarely triggered in the wrist-camera flow",
        "used_by": "End of tidy_run.do_item",
    },
    "relocate": {
        "name": "Carry to a free spot and lay down again",
        "summary": "Grip the middle and lift, carry the item to the given position and set it down turned to point radially outward "
                   "(with a turn, not just a translation). It must be looked at again before the next grasp. "
                   "dry=True only checks whether it can be done.",
        "applies": "When the far end is stuck in between cups / standing items and the hand would collide however the item is gripped in place",
        "pre": ("tidy_run._stage_spot has found a free spot: from there the whole put-in path really can be planned",),
        "fails": ("Empty grasp (jaw opening closed to 0)",
                  "The middle cannot be gripped, or the path to the new spot is not feasible"),
        "verify": "One separate look at the new position (tidy_run._relook)",
        "evidence": "2026-11-25 ep67, 2026-11-26 ep68: used once each for the black toothbrush; "
                    "after the carry it was put into the cup successfully",
        "used_by": "tidy_run.do_item (when plan_into_cup has no solution, at most two times)",
    },
    "pull_closer": {
        "name": "Grip and translate",
        "summary": "Grip a reachable section, lift 4 cm, translate to the target (orientation unchanged), lay it flat and release. "
                   "Accuracy is not guaranteed; it must be looked at again afterwards.",
        "applies": "The item is too far away for a good grasp angle to reach it; or the end to be gripped is < 16 cm from the base",
        "fails": ("Empty grasp (jaw opening closed to 0)",
                  "None of the reachable places can be grasped"),
        "verify": "Scan again",
        "evidence": "Used many times on 2026-11-23 to 25; no separate statistics",
        "used_by": "tidy_run.do_item",
    },
    "turn_lying": {
        "name": "Turn around while lying",
        "summary": "Grip the middle and lift, rotate by an angle about the vertical axis (usually 180°), set down.",
        "applies": "Items whose top end points toward the arm and that do not hang down between the fingers",
        "fails": ("Empty grasp (jaw opening closed to 0)",),
        "verify": "Look again at which end points away from the base",
        "evidence": "Planning and execution both exist, but there is no successful record on the real robot; when the cap of the "
                    "facial cleanser points away from the base it is currently refused outright (see the known limitations in docs/workflow.md)",
        "used_by": "tidy_run.do_item (head_out is False and hang < 0.9)",
    },
    "push": {
        "name": "Push flat with the gripper closed",
        "summary": "The closed gripper acts as one finger; with the fingertips on the tabletop it pushes flat from a to b (slow, 0.12 rad/s).",
        "applies": "When the item cannot be gripped and there is no free spot to carry it to: nudge its far end aside",
        "pre": ("After the nudge, the far end is ≥ 4 cm from other items (tidy_run._push_aside)",),
        "verify": "Look again",
        "evidence": "Written on 2026-11-25; not adopted in either of the two situations computed offline, never run on the real robot",
        "used_by": "tidy_run.do_item (when relocate finds no free spot)",
    },
    "tilt_up": {
        "name": "Lever up against a wall",
        "summary": "Grip the end toward the base, push outward until the other end is braced against the wall / the cardboard box, "
                   "then raise the grasp point along an arc centred on that end.",
        "applies": "When the facial cleanser lies with its cap pointing away from the base, right up against the cardboard box "
                   "(there is no cardboard box on the tabletop now)",
        "pre": ("There is a vertical surface within 3 cm in front of it that it can be braced against",),
        "fails": ("Empty grasp (jaw opening closed to 0)",
                  "Slipped out from between the fingers while levering"),
        "verify": "Same as upright",
        "evidence": "2026-11-25: did not stay standing in either of two tries on the real robot",
        "used_by": "tidy_run.do_item (only when push ≤ 3 cm)",
    },
    "move_cup": {
        "name": "Move a cup",
        "summary": "The fingers pinch the cup wall (one finger inside the cup), lift 2 cm and translate. "
                   "drag_cup does not lift: the fingertips reach into the cup and drag it.",
        "applies": "When an empty cup is not at its home position (settings.cups_first). The cups are glued down now, so it is off by default",
        "fails": ("A fingertip pressed on the cup rim (the cup position estimate was off)",
                  "Did not pinch the cup wall",
                  "No plan found for the path that moves the cup",
                  "No plan found for the path that drags the cup"),
        "verify": "Close look at the cup position",
        "evidence": "Used on 2026-11-23 to 24; disabled after the cups were glued down",
        "used_by": "tidy_run._cups_home",
    },
    # ------------------------------------------------------------------ perception
    "scan": {
        "name": "Scan sweep",
        "summary": "Raise the arm, open the gripper and take one image at each of three look-down poses: left, centre, right "
                   "(the hand does not stop; the images are processed in parallel after shooting). In each image the multimodal model "
                   "points directly at the pixels of both ends of every item, its pose and which end is the head, and at the cup-mouth "
                   "centres; the pixels are projected onto the tabletop with the camera calibration, and the values that agree across "
                   "views are kept. When an item is not found, it then looks down at the area right in front of the base.",
        "applies": "Once at the start of every run; when an item is not in the position memory",
        "params": {"settings.segment": "vlm = the multimodal model points directly; sam3 = segmentation model + a model identifies the items",
                   "settings.perception": "wrist = wrist camera only"},
        "fails": ("Not seen",),
        "verify": "—",
        "evidence": "Used in every run from 2026-11-26; one sweep takes about 50–60 s",
        "used_by": "tidy_run.do_item, agent.tools.observe",
    },
    "look_at": {
        "name": "Look at one spot",
        "summary": "Find a pose that gets the given points (or both ends of an item) in frame and keeps them as far as possible from the "
                   "image edges and the fingers, take one image and process it. About 12 s.",
        "applies": "Re-check look after a step; before acting on an item seen only in part; after something has been moved",
        "evidence": "Used for every item from 2026-11-26",
        "used_by": "tidy_run.do_item / _relook",
    },
    "locate_cup": {
        "name": "Cup localisation (close-look fusion)",
        "summary": "Take two close looks from directly above the cup mouth (different pitch-down angles); the multimodal model pointing "
                   "at the cup-mouth centre and a colour-contour fit check each other, and the two looks are fused with the earlier "
                   "close looks of this run. When the sources differ a lot, the confidence is lowered.",
        "applies": "Every time before putting an item into a cup",
        "params": {"min_plan_score": "Do not act when the plan score is below it"},
        "fails": ("Localisation confidence too low",),
        "evidence": "Repeatability of an empty cup between two runs is about 0.3 cm; it drifts ±0.7 cm once items are in the cup",
        "used_by": "tidy_run.do_item",
    },
    # ------------------------------------------------------------------ checks and verdicts
    "decide_pose": {
        "name": "Standing / lying verdict (during the scan)",
        "summary": "A look-down image cannot tell whether a bottle is standing or lying. When both views have it fully in frame, "
                   "compare the far-end projections (parallax); otherwise use the rule: a standing item is only ever within 7 cm "
                   "of the home position.",
        "applies": "Hand wash, facial cleanser",
        "evidence": "Verified by replaying recordings on the evening of 2026-11-25; no wasted grasps since 2026-11-26",
        "used_by": "belief.look",
    },
    "stand_check": {
        "name": "Is it standing? (two-view parallax)",
        "summary": "After placing, take one look from each of two positions and compare where the top end projects onto the tabletop: "
                   "a difference > 4.5 cm is standing, < 2.5 cm is lying.",
        "applies": "After the facial cleanser has been placed",
        "evidence": "Offline on recordings: standing 10.7 cm, lying 0.6 cm; 2026-11-26 ep76 on the real robot: 5.6 cm, judged standing (1 sample)",
        "used_by": "tidy_run.do_item",
    },
    "in_cup_evidence": {
        "name": "Is it in the cup? (pixel evidence)",
        "summary": "In the re-check look, whether one end of the item falls inside the cup-mouth ellipse. Points on the tabletop do not "
                   "project into the cup-mouth ring, so falling inside = inserted in the cup.",
        "applies": "After into_cup",
        "evidence": "Used for every cup placement in 2026-11-26 ep72–76; it agreed with what happened on site",
        "used_by": "tidy_run.do_item",
    },
    "judge": {
        "name": "Judge success from the image",
        "summary": 'Send the re-check image and "what this step should have turned the scene into" to the multimodal model and get back '
                   "success / failure / unsure. When there is pixel / parallax evidence, the evidence decides; when unsure, ask a person "
                   "on the dashboard (wait judge_ask seconds), and if nobody answers use the geometric verdict.",
        "applies": "After every step",
        "params": {"settings.verify": "llm | geometry",
                   "settings.judge_conf": "Below it counts as unsure",
                   "settings.judge_ask": "How long to wait for a person (0 = do not ask)",
                   "settings.judge_effort": "Reasoning effort"},
        "evidence": "Every judgement is logged in state/tidy/judge.jsonl",
        "used_by": "tidy_run.do_item",
    },
}

HELPERS_EN: dict[str, dict[str, str]] = {
    "skills": {"low_pose": "The same pose raised a little (go here first, then down)",
               "hand_hits": "Whether the gripper (fingers + palm + camera housing) enters an obstacle cylinder at a given pose",
               "sweep_ok": "Whether a joint-space segment is safe all the way: tabletop, two side walls, the block behind the items, cups, "
                           "the item in the hand",
               "drag_cup": "See move_cup",
               "set_down_upright": "Old name of place_upright (kept for old scripts)"},
}

FAILURES_EN: dict[str, str] = {
    "setup": "Start conditions not met (not counted in the score)",
    "perceive": "Not seen / misidentified",
    "plan": "No plan found",
    "grasp": "Empty grasp / off-target grip",
    "drop": "Dropped on the way",
    "collide": "Hit something else / stopped by a collision",
    "place": "Placed, but the position or pose is wrong",
    "topple": "Fell over after being set down",
    "regress": "This step succeeded, but it broke something that was already tidied",
    "unsure": "Cannot be judged",
    "other": "Other",
}
