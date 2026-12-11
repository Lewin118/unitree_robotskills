import importlib
import json
import sys

from service.paths import CONFIG, load, load_scene


def main():
    report = {"dependencies": {}, "configuration": None}
    for name in ("fold_parameters.json", "g1_dex1_frames.json", "scene.example.json"):
        load(CONFIG / name)
    for name in ("numpy", "scipy", "cv2", "zmq", "yaml", "pinocchio", "unitree_sdk2py"):
        try:
            importlib.import_module(name)
            report["dependencies"][name] = "ok"
        except (ImportError, OSError) as exc:
            report["dependencies"][name] = str(exc)
    try:
        scene = load_scene()
        from ik.body_collision import CollisionCheck
        from ik.kinematics import PinocchioKinematics

        CollisionCheck(PinocchioKinematics(scene), scene)
        report["configuration"] = "ok"
    except (OSError, ValueError, KeyError, ImportError, RuntimeError) as exc:
        report["configuration"] = str(exc)
    print(json.dumps(report, indent=2))
    return int(report["configuration"] != "ok" or any(v != "ok" for v in report["dependencies"].values()))


if __name__ == "__main__":
    sys.exit(main())
