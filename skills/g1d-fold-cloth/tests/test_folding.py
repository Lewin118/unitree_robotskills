import os
import sys
import threading
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from perception.table_plane import point
from robot.folding import STAGES, plan
from robot.servo_runtime import CAMERA_KEYS, Robot as ServoRobot
from service.paths import CONFIG, load, load_scene
from service.session import Session

SCENE = {
    "table_z_m": 0.5,
    "tip_height_m": 0.03,
    "workspace_xy_m": [[0, 0], [1, 1]],
    "head_uv_to_table_xy": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
}
POLICY = load(CONFIG / "fold_parameters.json")


class Robot:
    def __init__(self):
        self.steps = []
        self.home = False
        self.held = False
        self.closed = False
        self.gate = None
        self.entered = threading.Event()
        self.fail_next = False

    def start(self):
        pass

    def execute(self, steps):
        self.entered.set()
        if self.gate is not None:
            self.gate.wait(2.0)
        if self.fail_next:
            self.fail_next = False
            raise RuntimeError("simulated motion failure")
        self.steps.extend(steps)

    def hold(self):
        self.held = True

    def close(self):
        self.closed = True

    def return_ready(self):
        self.home = True

    def state(self):
        return [0, 0]

    def measured_xy(self):
        return {"right": [0.3, 0.5], "left": [0.4, 0.6]}

    def observe(self):
        return {"head": "YWJj", "left": "YWJj", "right": "YWJj"}


class Folds(unittest.TestCase):
    def setUp(self):
        self.robot = Robot()
        self.session = Session(self.robot, SCENE, POLICY)
        self.session.start()

    def act(self, name, cues):
        req = {"request_id": str(len(self.session.receipts)), "action": name, "cues": cues}
        self.session.submit(req)
        self.session.worker.join(2)
        result = self.session.status(req["request_id"])
        self.assertEqual(result["status"], "completed", result)
        self.assertEqual(self.session.submit(req), result)
        return result

    def test_sequence(self):
        for stage in STAGES:
            if stage == "rotate_stack":
                cues = {
                    "edge_start": [0.3, 0.5],
                    "edge_end": [0.5, 0.5],
                    "pivot": [0.4, 0.5],
                    "contact": [0.5, 0.5],
                }
                self.act(stage, cues)
                self.assertEqual(self.session.stage, stage)
                self.act(stage, {**cues, "edge_end": [0.3, 0.3]})
            elif stage == "relocate_stack":
                self.act(stage, {"center": [0.4, 0.4], "destination": [0.6, 0.4]})
            elif stage == "verify_stack":
                self.act(stage, {"folded": True})
            else:
                for phase in ("approach", "grasp", "land"):
                    args = {"grasp": [0.3, 0.5], "land": [0.4, 0.5]}
                    self.act(stage, {"phase": phase, "right": args, "left": args})
        self.assertEqual(self.session.stage, "done")
        self.assertTrue(self.robot.home)

    def test_rotation_first_and_followup_limits(self):
        base = {
            "edge_start": [0.4, 0.5],
            "pivot": [0.4, 0.5],
            "contact": [0.5, 0.5],
            "initial_direction_xy": [0.2, 0.0],
        }
        first_steps, advance = plan(
            "rotate_stack",
            {**base, "edge_end": [0.6, 0.5], "_first_stroke": True},
            SCENE,
            POLICY,
        )
        self.assertFalse(advance)
        # First stroke sweeps -60 deg around [0.4, 0.5] starting from [0.5, 0.5].
        end_xy = np.array(first_steps[-1].targets["right"][:2]) - np.array([0.4, 0.5])
        first_deg = np.degrees(np.arctan2(end_xy[1], end_xy[0]))
        self.assertAlmostEqual(first_deg, -POLICY["rotation_first_deg"], places=4)

        # Follow-up stroke with residual -75 deg should clamp at -65 deg (rotation_max_deg).
        edge_15 = [0.4 + 0.2 * np.cos(np.radians(-15)), 0.5 + 0.2 * np.sin(np.radians(-15))]
        second_steps, advance = plan(
            "rotate_stack",
            {**base, "edge_end": edge_15, "_first_stroke": False},
            SCENE,
            POLICY,
        )
        self.assertFalse(advance)
        end_xy_2 = np.array(second_steps[-1].targets["right"][:2]) - np.array([0.4, 0.5])
        second_deg = np.degrees(np.arctan2(end_xy_2[1], end_xy_2[0]))
        self.assertAlmostEqual(second_deg, -POLICY["rotation_max_deg"], places=4)

        # Within 3 deg of -90 deg advances without emitting motion.
        edge_89 = [0.4 + 0.2 * np.cos(np.radians(-89)), 0.5 + 0.2 * np.sin(np.radians(-89))]
        done_steps, advance = plan(
            "rotate_stack",
            {**base, "edge_end": edge_89, "_first_stroke": False},
            SCENE,
            POLICY,
        )
        self.assertTrue(advance)
        self.assertEqual(done_steps, [])

    def test_approach_retry_after_missed_grasp(self):
        self.act("right_sleeve", {"phase": "approach", "right": {"grasp": [0.3, 0.5]}})
        self.assertEqual(self.session.state()["fold_phase"], "grasp")
        self.act("right_sleeve", {"phase": "grasp", "right": {"grasp": [0.3, 0.5]}})
        self.assertEqual(self.session.state()["fold_phase"], "land")
        # Wrist check sees missed cloth: re-sending approach reopens and returns to grasp phase.
        self.act("right_sleeve", {"phase": "approach", "right": {"grasp": [0.31, 0.5]}})
        self.assertEqual(self.session.state()["fold_phase"], "grasp")
        # Skipping directly to land before grasp is still rejected.
        with self.assertRaises(ValueError):
            self.session.submit(
                {
                    "request_id": "skip-land",
                    "action": "right_sleeve",
                    "cues": {"phase": "land", "right": {"land": [0.4, 0.5]}},
                }
            )

    def test_right_sleeve_inward_limit(self):
        with self.assertRaises(ValueError):
            plan(
                "right_sleeve",
                {
                    "phase": "land",
                    "right": {"land": [0.6, 0.5]},
                    "_held_xy": {"right": [0.3, 0.5]},
                },
                SCENE,
                POLICY,
            )

    def test_targets_follow_site_and_cloth(self):
        args = {"phase": "approach", "right": {"grasp": [0.3, 0.5]}}
        a = plan("right_sleeve", args, SCENE, POLICY)[0][0].targets["right"]
        scene = {**SCENE, "table_z_m": 0.6, "head_uv_to_table_xy": [[1, 0, 0.1], [0, 1, 0], [0, 0, 1]]}
        b = plan("right_sleeve", args, scene, POLICY)[0][0].targets["right"]
        np.testing.assert_allclose(np.subtract(b, a), [0.1, 0, 0.1])
        args["right"]["grasp"] = [0.4, 0.3]
        c = plan("right_sleeve", args, scene, POLICY)[0][0].targets["right"]
        np.testing.assert_allclose(np.subtract(c, b), [0.1, -0.2, 0])

    def test_invalid_grasp_and_stage(self):
        with self.assertRaises(ValueError):
            self.session.submit({"request_id": "x", "action": "stack_fold", "cues": {}})
        with self.assertRaises(ValueError):
            self.session.submit({"action": "right_sleeve"})
        with self.assertRaises(ValueError):
            point(SCENE, [float("nan"), 0])
        with self.assertRaises(ValueError):
            point(SCENE, [1.2, 0.5])

    def test_duplicate_request_and_mutual_exclusion(self):
        self.robot.gate = threading.Event()
        first = {
            "request_id": "req-1",
            "action": "right_sleeve",
            "cues": {"phase": "approach", "right": {"grasp": [0.3, 0.5]}},
        }
        running = self.session.submit(first)
        self.assertEqual(running["status"], "running")
        self.assertTrue(self.robot.entered.wait(1.0))

        # Concurrent distinct request is rejected while motion is active.
        with self.assertRaises(ValueError):
            self.session.submit(
                {
                    "request_id": "req-2",
                    "action": "right_sleeve",
                    "cues": {"phase": "approach", "right": {"grasp": [0.32, 0.5]}},
                }
            )
        # Re-submitting the same request ID with a different payload is rejected.
        with self.assertRaises(ValueError):
            self.session.submit(
                {
                    "request_id": "req-1",
                    "action": "right_sleeve",
                    "cues": {"phase": "approach", "right": {"grasp": [0.35, 0.5]}},
                }
            )
        # Re-submitting identical request returns the existing receipt without replay.
        self.assertEqual(self.session.submit(first)["status"], "running")

        self.robot.gate.set()
        self.session.worker.join(2)
        done = self.session.status("req-1")
        self.assertEqual(done["status"], "completed")
        self.assertEqual(self.session.submit(first), done)

    def test_motion_fault_latches_and_holds(self):
        self.robot.fail_next = True
        req = {
            "request_id": "fault-1",
            "action": "right_sleeve",
            "cues": {"phase": "approach", "right": {"grasp": [0.3, 0.5]}},
        }
        self.session.submit(req)
        self.session.worker.join(2)
        receipt = self.session.status("fault-1")
        self.assertEqual(receipt["status"], "stopped")
        self.assertIn("simulated motion failure", receipt["error"])
        self.assertTrue(self.robot.held)
        self.assertTrue(self.session.state()["fault"])
        with self.assertRaises(ValueError):
            self.session.submit({**req, "request_id": "fault-2"})

    def test_camera_failure_preserves_receipt_and_recovers(self):
        req = self.act("right_sleeve", {"phase": "approach", "right": {"grasp": [0.3, 0.5]}})
        n = len(self.robot.steps)

        def outage():
            raise RuntimeError("unavailable")

        self.robot.observe = outage
        with self.assertRaises(RuntimeError):
            self.robot.observe()
        self.assertEqual(self.session.status(req["request_id"]), req)
        self.assertEqual(len(self.robot.steps), n)

        # Verify ServoRobot recovers after transient missing frames + camera reconnect.
        stub = object.__new__(ServoRobot)

        class FlakyCamera:
            def __init__(self):
                self.reconnected = False
                self.disconnected = False

            def async_read(self, _names):
                if not self.reconnected:
                    return {}
                frame = np.zeros((4, 4, 3), dtype=np.uint8)
                return {key: frame for key in CAMERA_KEYS.values()}

            def disconnect(self):
                self.disconnected = True

            def connect(self):
                self.reconnected = True

        stub.camera = FlakyCamera()
        frames = stub._read_frames_with_recovery(timeout_s=0.1, poll_interval_s=0.01)
        self.assertTrue(stub.camera.disconnected)
        self.assertTrue(stub.camera.reconnected)
        self.assertEqual(set(frames), set(CAMERA_KEYS.values()))

    def test_blank_scene_template_fails_validation(self):
        with mock.patch.dict(os.environ, {"G1D_SCENE": str(CONFIG / "scene.example.json")}):
            with self.assertRaises(ValueError) as ctx:
                load_scene()
            self.assertIn("complete site calibration", str(ctx.exception))
            self.assertIn("device.interface", str(ctx.exception))
