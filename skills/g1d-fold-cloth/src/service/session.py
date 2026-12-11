"""Serialize motion and retain receipts even if the next observation fails."""

from threading import Lock, Thread

from robot.folding import STAGES, plan

FOLD_STAGES = (STAGES[0], STAGES[1], STAGES[2], STAGES[4])


class Session:
    def __init__(self, robot, scene, policy):
        self.robot, self.scene, self.policy = robot, scene, policy
        self.lock = Lock()
        self.index = 0
        self.phase = "approach"
        self.rotation_edge = None
        self.active = None
        self.started = self.fault = False
        self.receipts = {}
        self.worker = None

    @property
    def stage(self):
        return STAGES[self.index] if self.index < len(STAGES) else "done"

    def start(self):
        self.robot.start()
        with self.lock:
            self.started = True

    def state(self):
        with self.lock:
            return {
                "stage": self.stage,
                "started": self.started,
                "active": self.active,
                "fold_phase": self.phase if self.stage in FOLD_STAGES else None,
                "fault": self.fault,
                "grippers": self.robot.state() if self.started else None,
            }

    def submit(self, args):
        if not isinstance(args, dict):
            raise ValueError("request payload must be a JSON object")
        stage = args.get("action")
        cues = args.get("cues")
        key = args.get("request_id")
        if not isinstance(stage, str) or not isinstance(key, str) or not key or not isinstance(cues, dict):
            raise ValueError("action, request_id and cues object required")
        with self.lock:
            if key in self.receipts:
                if self.receipts[key][0] != args:
                    raise ValueError("request ID already belongs to another action")
                return self.receipts[key][1].copy()
            if not self.started or self.fault or self.active or stage != self.stage or stage == "done":
                raise ValueError("action unavailable in the current state")
            fold = stage in FOLD_STAGES
            requested_phase = cues.get("phase") if fold else None
            if fold and requested_phase != self.phase and requested_phase != "approach":
                raise ValueError("use the current fold_phase")
            cues = dict(cues)
            if fold and requested_phase == "land":
                cues["_held_xy"] = self.robot.measured_xy()
            if stage == "rotate_stack":
                from perception.table_plane import point

                edge = point(self.scene, cues["edge_end"]) - point(self.scene, cues["edge_start"])
                cues["_first_stroke"] = self.rotation_edge is None
                cues["initial_direction_xy"] = (
                    self.rotation_edge if self.rotation_edge is not None else edge
                )
            steps, advance = plan(stage, cues, self.scene, self.policy)
            if stage == "rotate_stack" and self.rotation_edge is None:
                self.rotation_edge = edge
            receipt = {"request_id": key, "action": stage, "status": "running"}
            self.receipts[key] = (args, receipt)
            self.active = key
            self.worker = Thread(
                target=self._execute,
                args=(steps, advance, receipt, requested_phase),
                daemon=False,
            )
            self.worker.start()
            return receipt.copy()

    def _execute(self, steps, advance, receipt, requested_phase):
        try:
            self.robot.execute(steps)
            if receipt["action"] == "relocate_stack":
                self.robot.return_ready()
        except Exception as exc:
            try:
                self.robot.hold()
            finally:
                with self.lock:
                    self.fault = True
                    receipt.update(status="stopped", error=str(exc))
                    self.active = None
            return
        with self.lock:
            if advance:
                if receipt["action"] == "rotate_stack":
                    self.rotation_edge = None
                self.index += 1
                self.phase = "approach"
            elif receipt["action"] != "rotate_stack":
                self.phase = {"approach": "grasp", "grasp": "land"}[requested_phase]
            receipt.update(status="completed", next_stage=self.stage)
            self.active = None

    def status(self, key):
        with self.lock:
            return self.receipts[key][1].copy()
