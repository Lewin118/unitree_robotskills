#!/usr/bin/env bash
set -euo pipefail

SKILL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
PYTHON_BIN="${PYTHON_BIN:-python3}"
cd "$SKILL_ROOT"
"$PYTHON_BIN" -m src.main --instruction "${1:-home}" --mode preview
