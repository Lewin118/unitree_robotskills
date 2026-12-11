import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "assets/config"


def load(name):
    return json.loads(Path(name).read_text())


def scene_path():
    return Path(os.getenv("G1D_SCENE", str(ROOT / "local/scene.json"))).expanduser()


def load_scene():
    scene = load(scene_path())
    missing = [key for key, value in scene.items() if value is None]
    for key in ("urdf", "left_tool_transform", "right_tool_transform"):
        if not scene["model"].get(key):
            missing.append("model." + key)
    missing.extend(
        "model.reference_positions." + k
        for k, v in scene["model"]["reference_positions"].items()
        if v is None
    )
    if missing or not scene["device"]["interface"]:
        extra = [] if scene["device"]["interface"] else ["device.interface"]
        raise ValueError("complete site calibration: " + ", ".join(missing + extra))
    for mapping, key in [(scene["model"], "urdf")]:
        path = (scene_path().parent / mapping[key]).resolve()
        if not path.is_file():
            raise ValueError("missing model resource: " + key)
        mapping[key] = str(path)
    scene["model"]["package_dirs"] = [
        str((scene_path().parent / p).resolve()) for p in scene["model"].get("package_dirs", [])
    ]
    return scene
