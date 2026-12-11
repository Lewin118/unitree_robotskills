import base64
import time

import numpy as np

from ik.body_collision import CollisionCheck
from ik.kinematics import PinocchioKinematics
from robot.dds_io import G1DDSBackend
from service.paths import ROOT

CAMERA_KEYS = {
    "head": "cam_left_high",
    "left": "cam_left_wrist",
    "right": "cam_right_wrist",
}


class Robot:
    def __init__(self, scene, policy):
        from perception.image_client import ImageClientCamera

        self.scene, self.policy = scene, policy
        self.kin = PinocchioKinematics(scene)
        self.guard = CollisionCheck(self.kin, scene)
        self.dds = G1DDSBackend(scene)
        cache = ROOT / "local/camera"
        cache.mkdir(parents=True, exist_ok=True)
        self.camera = ImageClientCamera(scene["camera_host"], str(cache))

    def start(self):
        self.camera.connect()
        self.dds.connect()
        state = self.dds.read()
        for index, name in [(0, "Yaw_Joint"), (2, "torso_Joint")]:
            reference = self.scene["model"]["reference_positions"].get(name, 0.0)
            if abs(reference - state["waist_q3"][index]) > self.scene["motion"]["waist_tolerance_rad"]:
                raise ValueError("measured waist differs from the calibrated model")
        self.ready = state["q14"].copy()
        self.dds.acquire(state["grip_q2"], state["waist_q3"], self.kin.gravity(self.ready))

    def state(self):
        return self.dds.read()["grip_q2"].tolist()

    def measured_xy(self):
        q = self.dds.read()["q14"]
        return {s: self.kin.fk(q, s)[:2, 3] for s in ("left", "right")}

    def return_ready(self):
        q = self.dds.read()["q14"]
        duration = np.max(np.abs(self.ready - q)) / self.scene["motion"]["max_speed_rad_s"]
        ticks = max(1, int(np.ceil(duration * self.policy["action_hz"])))
        samples = np.linspace(q, self.ready, ticks + 1)[1:]
        for sample in samples:
            self.guard.check(sample)
        for sample in samples:
            self.dds.command(sample, self.kin.gravity(sample))
            time.sleep(1 / self.policy["action_hz"])
        self._wait(
            lambda: self.dds.read()["q14"],
            self.ready,
            self.scene["motion"]["tracking_tolerance_rad"],
        )

    def _read_frames_with_recovery(self, timeout_s=2.0, poll_interval_s=0.05):
        required = tuple(CAMERA_KEYS.values())
        started = time.monotonic()
        deadline = started + timeout_s
        reconnect_at = started + timeout_s / 2.0
        reconnected = False
        while True:
            try:
                frames = self.camera.async_read(required)
                if all(key in frames and frames[key] is not None for key in required):
                    return frames
            except Exception:
                if reconnected:
                    raise
            now = time.monotonic()
            if not reconnected and now >= reconnect_at:
                reconnected = True
                try:
                    self.camera.disconnect()
                except Exception:
                    pass
                self.camera.connect()
                continue
            if now >= deadline:
                raise RuntimeError("camera observation unavailable")
            time.sleep(min(poll_interval_s, max(0.0, deadline - now)))

    def observe(self, timeout_s=2.0, poll_interval_s=0.05):
        import cv2

        frames = self._read_frames_with_recovery(
            timeout_s=timeout_s,
            poll_interval_s=poll_interval_s,
        )
        encoded = {}
        for name, key in CAMERA_KEYS.items():
            ok, image = cv2.imencode(".jpg", frames[key])
            if not ok:
                raise RuntimeError("camera encoding failed")
            encoded[name] = base64.b64encode(image).decode("ascii")
        return encoded

    def _preview(self, steps):
        from scipy.spatial.transform import Rotation, Slerp

        q = self.dds.read()["q14"]
        trajectory = []
        for step in steps:
            start = {s: self.kin.fk(q, s) for s in step.targets}
            rotations = {
                s: Slerp(
                    [0, 1],
                    Rotation.from_matrix(
                        [
                            start[s][:3, :3],
                            Rotation.from_euler("xyz", self.scene["grasp_rpy_rad"][s]).as_matrix(),
                        ]
                    ),
                )
                for s in step.targets
            }
            distance = max(
                (np.linalg.norm(np.array(x) - start[s][:3, 3]) for s, x in step.targets.items()),
                default=0.0,
            )
            count = max(1, int(np.ceil(distance / 0.015)))
            segment = []
            for t in np.linspace(0, 1, count + 1)[1:]:
                before = q.copy()
                for s, target in step.targets.items():
                    xyz = (1 - t) * start[s][:3, 3] + t * np.asarray(target)
                    angles = rotations[s](t).as_euler("xyz")
                    pose = dict(zip(("x", "y", "z", "roll", "pitch", "yaw"), [*xyz, *angles]))
                    q = self.kin.solve(pose, q, s)
                ticks = max(
                    1,
                    int(
                        np.ceil(
                            max(
                                np.max(np.abs(q - before)) / self.scene["motion"]["max_speed_rad_s"],
                                distance / count / self.policy["tcp_speed_m_s"],
                            )
                            * self.policy["action_hz"]
                        )
                    ),
                )
                for sample in np.linspace(before, q, ticks + 1)[1:]:
                    self.guard.check(sample)
                    segment.append(sample)
            trajectory.append((step.grips, segment))
        return trajectory

    def _wait(self, read, target, tolerance):
        end = time.monotonic() + 5.0
        while np.max(np.abs(read() - target)) > tolerance:
            if time.monotonic() >= end:
                raise RuntimeError("measured motion did not settle")
            time.sleep(0.02)

    def execute(self, steps):
        path = self._preview(steps)
        for grips, segment in path:
            if grips:
                target = self.dds.read()["grip_q2"]
                for s, mode in grips.items():
                    i = ("left", "right").index(s)
                    target[i] = self.scene["grip_" + mode + "_q2"][i]
                self.dds.set_grippers(target)
                self._wait(
                    lambda: self.dds.read()["grip_q2"],
                    target,
                    self.scene["motion"]["grip_tolerance"],
                )
            for q in segment:
                self.dds.command(q, self.kin.gravity(q))
                time.sleep(1 / self.policy["action_hz"])
            if segment:
                self._wait(
                    lambda: self.dds.read()["q14"],
                    segment[-1],
                    self.scene["motion"]["tracking_tolerance_rad"],
                )

    def hold(self):
        self.dds.hold()

    def close(self):
        self.dds.close()
        self.camera.disconnect()
