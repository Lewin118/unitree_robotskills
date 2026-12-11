if [[ -f "$ROOT/.env" ]]; then
  set -a
  source "$ROOT/.env"
  set +a
fi
if [[ -z "${G1D_PYTHON:-}" ]]; then
  G1D_PYTHON=python3
  [[ ! -x "$ROOT/.venv/bin/python" ]] || G1D_PYTHON="$ROOT/.venv/bin/python"
fi
export PYTHONPATH="$ROOT/src"
cd "$ROOT"
