import argparse
import base64
import json
import os
import sys
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from uuid import uuid4

from service.paths import ROOT


def _runs_root():
    configured = os.getenv("G1D_RUNS_DIR")
    return Path(configured).expanduser() if configured else ROOT / "runs"


def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("observe", "state"):
        commands.add_parser(name)
    commands.add_parser("status").add_argument("request_id")
    act = commands.add_parser("act")
    act.add_argument("action")
    act.add_argument("cues", type=json.loads)
    act.add_argument("--request-id", default=None)
    args = parser.parse_args()
    route, body = args.command, None
    if route == "act":
        rid = args.request_id or str(uuid4())
        print("request_id=" + rid, file=sys.stderr, flush=True)
        body = json.dumps({"action": args.action, "cues": args.cues, "request_id": rid}).encode()
    elif route == "status":
        route += "/" + args.request_id
    url = "http://127.0.0.1:" + os.getenv("G1D_PORT", "8766") + "/" + route
    try:
        with urlopen(Request(url, data=body, headers={"Content-Type": "application/json"}), timeout=15) as response:
            result = json.load(response)
    except HTTPError as exc:
        raise SystemExit(exc.read().decode()) from exc
    if "images" in result:
        directory = _runs_root() / str(uuid4())
        directory.mkdir(parents=True, exist_ok=True)
        for name, data in result["images"].items():
            path = directory / (name + ".jpg")
            path.write_bytes(base64.b64decode(data, validate=True))
            try:
                result["images"][name] = str(path.relative_to(ROOT))
            except ValueError:
                result["images"][name] = str(path)
    print(json.dumps(result))


if __name__ == "__main__":
    main()
