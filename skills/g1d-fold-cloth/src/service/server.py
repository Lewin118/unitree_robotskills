import argparse
import json
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from threading import Thread

from service.paths import CONFIG, load, load_scene
from service.session import Session


def handler(session):
    class Handler(BaseHTTPRequestHandler):
        def respond(self, code, result):
            body = json.dumps(result).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def dispatch(self):
            if self.command == "GET":
                if self.path == "/state":
                    return session.state()
                if self.path == "/observe":
                    if not session.state()["started"]:
                        raise ValueError("waiting for operator START")
                    return {"images": session.robot.observe(), "state": session.state()}
                if self.path.startswith("/status/"):
                    request_id = self.path[len("/status/") :]
                    if not request_id:
                        raise KeyError("unknown resource")
                    return session.status(request_id)
            if self.command == "POST" and self.path == "/act":
                length = int(self.headers.get("Content-Length", "0"))
                payload = json.loads(self.rfile.read(length))
                return session.submit(payload)
            raise KeyError("unknown resource")

        def serve(self):
            try:
                result = self.dispatch()
            except (ValueError, TypeError, IndexError) as exc:
                self.respond(400, {"error": str(exc)})
            except KeyError as exc:
                self.respond(404, {"error": str(exc)})
            except Exception as exc:
                self.respond(503, {"error": str(exc)})
            else:
                self.respond(200, result)

        do_GET = do_POST = serve

    return Handler


def run_server(session, port, *, prompt_fn=input):
    with ThreadingHTTPServer(("127.0.0.1", port), handler(session)) as server:
        thread = Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            try:
                confirmation = prompt_fn("Clear the workspace and type START at the robot: ")
            except EOFError:
                return
            if confirmation.strip() != "START":
                return
            session.start()
            thread.join()
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            thread.join(timeout=2.0)
            if session.started:
                session.robot.hold()
            if session.worker:
                session.worker.join()
            session.robot.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--real", action="store_true", required=True)
    parser.parse_args()
    from robot.servo_runtime import Robot

    scene, policy = load_scene(), load(CONFIG / "fold_parameters.json")
    robot = Robot(scene, policy)
    session = Session(robot, scene, policy)
    run_server(session, int(os.getenv("G1D_PORT", "8766")))


if __name__ == "__main__":
    main()
