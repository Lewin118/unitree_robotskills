"""One profile per counter: scene.json / workflow.json / memory map. Switching only changes environment variables.

    scripts/py scripts/site.py list                 # which profiles there are, which is current
    scripts/py scripts/site.py new  my_table        # copy the current config to sites/my_table/, then measure (docs/new-site.md)
    scripts/py scripts/site.py use  my_table        # print the export lines (eval into this shell, or put them in .env)
    scripts/py scripts/site.py save my_table        # store the current workflow back into sites/my_table/
    scripts/py scripts/site.py rm   my_table        # delete it (asks once)

A profile directory sites/<name>/ holds only shareable configuration: config/scene.json (site geometry) and
config/workflow.json (order and parameters). The memory map belongs to the machine, not the profile: after
`use` it goes to state/memory/sites/<name>.json (R1_MEMORY), built once with
`scripts/py -m r1task.real.pipeline remember`. A recalibrated config/wrist_camera.json can go in the profile too.
"""
from __future__ import annotations

import json
import os
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SITES = ROOT / "sites"
CURRENT = {"eye": "current: config/ (the default, reference setup)", "site": "current: sites/%s/"}


def memory_for(name: str) -> Path:
    """The memory map of this profile (belongs to the machine, not kept in sites/)."""
    return ROOT / "state" / "memory" / "sites" / f"{name}.json"


def active() -> tuple[str | None, dict]:
    """The profile in effect and its paths, from the environment variables the code reads."""
    scene = Path(os.environ.get("R1_SCENE") or ROOT / "config" / "scene.json")
    wf = Path(os.environ.get("R1_WORKFLOW") or ROOT / "config" / "workflow.json")
    mem = Path(os.environ.get("R1_MEMORY") or ROOT / "state" / "memory" / "stage1.json")
    name = None
    if scene.parent.parent.parent == SITES:                    # sites/<name>/config/scene.json
        name = scene.parent.parent.name
    return name, {"scene": scene, "workflow": wf, "memory": mem}


def _rel(p: Path) -> str:
    return str(p.relative_to(ROOT)) if p.is_relative_to(ROOT) else str(p)


def _rows() -> list[Path]:
    if not SITES.is_dir():
        return []
    return sorted(p for p in SITES.iterdir() if (p / "config" / "scene.json").is_file())


def cmd_list() -> int:
    name, cur = active()
    print(CURRENT["eye"] if name is None else CURRENT["site"] % name)
    print(f"  scene     {_rel(cur['scene'])}")
    print(f"  workflow  {_rel(cur['workflow'])}")
    print(f"  memory    {_rel(cur['memory'])}" + ("" if cur["memory"].is_file() else " (not built yet)"))
    rows = _rows()
    if not rows:
        print("\nNo profiles yet. Add one: scripts/py scripts/site.py new <name>")
        return 0
    print("\nProfiles:")
    for p in rows:
        mem = memory_for(p.name)
        here = "<- current" if p.name == name else ""
        print(f"  {p.name:<20} {here:<12} memory map {'built' if mem.is_file() else 'not built yet'}")
    return 0


def cmd_new(name: str, force: bool = False) -> int:
    dst = SITES / name
    if dst.exists() and not force:
        print(f"sites/{name}/ already exists; add --force to overwrite", file=sys.stderr)
        return 1
    _, cur = active()
    (dst / "config").mkdir(parents=True, exist_ok=True)
    scene = json.loads(cur["scene"].read_text())
    scene["doc"] = (f"Site geometry for '{name}', in base_link coordinates (m, rad). "
                    "Fill every value for this counter (docs/new-site.md has how to measure each one).")
    (dst / "config" / "scene.json").write_text(json.dumps(scene, indent=1, ensure_ascii=False) + "\n")
    shutil.copy(cur["workflow"], dst / "config" / "workflow.json")
    wc = ROOT / "config" / "wrist_camera.json"
    if wc.is_file():
        shutil.copy(wc, dst / "config" / "wrist_camera.json")   # keeps the camera calibration with the profile
    print(f"Created sites/{name}/:\n"
          f"  config/scene.json         measure this counter (docs/new-site.md), edit every value\n"
          f"  config/workflow.json      order and per-item parameters (start from the copy, tune later)\n"
          f"  config/wrist_camera.json  camera calibration (recalibrate after moving the camera or bracket)\n\n"
          f"Switch to it:\n  eval \"$(scripts/py scripts/site.py use {name})\"\n"
          f"Then build its memory map:\n  scripts/py -m r1task.real.pipeline remember")
    return 0


def cmd_use(name: str) -> int:
    dst = SITES / name
    if not (dst / "config" / "scene.json").is_file():
        print(f"no sites/{name}/: create it first with scripts/py scripts/site.py new {name}", file=sys.stderr)
        return 1
    print(f'export R1_SCENE="{dst / "config" / "scene.json"}"')
    print(f'export R1_WORKFLOW="{dst / "config" / "workflow.json"}"')
    print(f'export R1_MEMORY="{memory_for(name)}"')
    return 0


def cmd_save(name: str) -> int:
    dst = SITES / name
    if not dst.is_dir():
        print(f"no sites/{name}/: create it first with scripts/py scripts/site.py new {name}", file=sys.stderr)
        return 1
    _, cur = active()
    if cur["scene"].resolve() != (dst / "config" / "scene.json").resolve():
        print(f"the current site is not sites/{name}/ (it is {cur['scene']}); use it first, so another site is not saved over it",
              file=sys.stderr)
        return 1
    if cur["workflow"].resolve() == (dst / "config" / "workflow.json").resolve():
        print(f"sites/{name}/config/workflow.json is already the current one, nothing to save")
        return 0
    shutil.copy(cur["workflow"], dst / "config" / "workflow.json")
    print(f"saved config/workflow.json into sites/{name}/")
    return 0


def cmd_rm(name: str) -> int:
    dst = SITES / name
    if not dst.is_dir():
        print(f"no sites/{name}/", file=sys.stderr)
        return 1
    if not sys.stdin.isatty() or input(f"delete sites/{name}/ (config) and its memory map? [y/N] ").strip().lower() not in ("y", "yes"):
        print("not deleted")
        return 1
    shutil.rmtree(dst)
    memory_for(name).unlink(missing_ok=True)
    print(f"deleted sites/{name}/")
    return 0


def main(argv: list[str]) -> int:
    if not argv or argv[0] in ("-h", "--help", "help"):
        print(__doc__.strip())
        return 0
    cmd, rest = argv[0], argv[1:]
    if cmd == "list":
        return cmd_list()
    if cmd in ("new", "use", "save", "rm"):
        if not rest:
            print(f"usage: site.py {cmd} <name>", file=sys.stderr)
            return 2
        if cmd == "new":
            return cmd_new(rest[0], force="--force" in rest)
        return {"use": cmd_use, "save": cmd_save, "rm": cmd_rm}[cmd](rest[0])
    print(f"unknown command {cmd}; see site.py --help", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
