#!/usr/bin/env bash
set -euo pipefail

PYTHON_BIN="${PYTHON_BIN:-python3}"
SKILL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$SKILL_ROOT${PYTHONPATH:+:$PYTHONPATH}"
# The skill directory goes ahead of the current directory, so a `src` package there cannot shadow this one.
exec "$PYTHON_BIN" -c 'import runpy, sys; sys.path.insert(0, sys.argv.pop(1)); runpy.run_module("src.main", run_name="__main__", alter_sys=True)' "$SKILL_ROOT" "$@"
