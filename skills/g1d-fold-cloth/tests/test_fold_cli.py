import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "src"))

from service.server import handler, run_server
from service.session import Session
from test_folding import POLICY, SCENE, Robot


def _free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class CLI(unittest.TestCase):
    def test_entrypoint_and_idempotency(self):
        session = Session(Robot(), SCENE, POLICY)
        with tempfile.TemporaryDirectory() as runs_dir:
            with ThreadingHTTPServer(("127.0.0.1", 0), handler(session)) as server:
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                env = dict(
                    os.environ,
                    G1D_PORT=str(server.server_port),
                    G1D_RUNS_DIR=runs_dir,
                    G1D_PYTHON=os.environ.get("G1D_PYTHON", sys.executable),
                )

                def cli(*args, check=True):
                    return subprocess.run(
                        ["bash", str(ROOT / "g1d"), "fold", *args],
                        env=env,
                        capture_output=True,
                        text=True,
                        check=check,
                    )

                try:
                    self.assertFalse(json.loads(cli("state").stdout)["started"])
                    self.assertNotEqual(cli("observe", check=False).returncode, 0)
                    cues = json.dumps({"phase": "approach", "right": {"grasp": [0.3, 0.5]}})
                    self.assertNotEqual(cli("act", "right_sleeve", cues, check=False).returncode, 0)

                    session.start()
                    images = json.loads(cli("observe").stdout)["images"]
                    self.assertEqual(set(images), {"head", "left", "right"})
                    for path in images.values():
                        self.assertTrue(os.path.isfile(path))

                    r = json.loads(cli("act", "right_sleeve", cues, "--request-id", "example").stdout)
                    session.worker.join(2)
                    status = json.loads(cli("status", r["request_id"]).stdout)
                    self.assertEqual(status["status"], "completed")

                    # Re-sending same request_id + payload returns cached receipt.
                    replay = json.loads(cli("act", "right_sleeve", cues, "--request-id", "example").stdout)
                    self.assertEqual(replay, status)

                    # Re-sending same request_id with altered payload fails.
                    other = json.dumps({"phase": "approach", "right": {"grasp": [0.35, 0.5]}})
                    self.assertNotEqual(
                        cli("act", "right_sleeve", other, "--request-id", "example", check=False).returncode,
                        0,
                    )
                finally:
                    server.shutdown()
                    thread.join()

    def test_server_exposes_pre_start_gate(self):
        robot = Robot()
        session = Session(robot, SCENE, POLICY)
        port = _free_port()
        prompt_reached = threading.Event()
        release_prompt = threading.Event()

        def prompt(_text):
            prompt_reached.set()
            release_prompt.wait(2.0)
            return "NO"

        server_thread = threading.Thread(
            target=run_server,
            args=(session, port),
            kwargs={"prompt_fn": prompt},
            daemon=True,
        )
        server_thread.start()
        self.assertTrue(prompt_reached.wait(2.0))

        # Before operator types START, HTTP /state is reachable and reports started=False.
        deadline = time.monotonic() + 2.0
        state = None
        while time.monotonic() < deadline:
            try:
                with urlopen(f"http://127.0.0.1:{port}/state", timeout=1) as resp:
                    state = json.load(resp)
                break
            except OSError:
                time.sleep(0.02)
        self.assertIsNotNone(state)
        self.assertFalse(state["started"])

        release_prompt.set()
        server_thread.join(2.0)
        self.assertFalse(server_thread.is_alive())
        self.assertFalse(robot.held)
        self.assertTrue(robot.closed)

    def test_check_env_reports_missing_calibration(self):
        env = dict(
            os.environ,
            G1D_SCENE=str(ROOT / "assets/config/scene.example.json"),
            G1D_PYTHON=os.environ.get("G1D_PYTHON", sys.executable),
        )
        proc = subprocess.run(
            ["bash", str(ROOT / "g1d"), "check-env"],
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertNotEqual(proc.returncode, 0)
        report = json.loads(proc.stdout)
        self.assertIn("complete site calibration", report["configuration"])
