# Shared by every script in this directory: skill root, interpreter and import path. Source it; do not run it.
#
#   R1_PY         interpreter for everything (default: .venv/bin/python in the skill directory, else python3)
#   R1_SDK_DIR    patched r1-7a_sdk checkout that holds bin/slow_move (default: ./r1-7a_sdk)
#   R1_ARM_PORT   serial port of the arm (default: /dev/r1arm if that udev link exists, else /dev/ttyUSB0)
#   R1_PORT       dashboard port (default 8099)
#
# Values in <skill root>/.env are used for variables the shell has not already set (see .env.example).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [ -f "$ROOT/.env" ]; then
    # KEY=value per line. Tolerated: "export KEY=…", quotes around the value, CRLF, a missing final newline.
    # Lines that are not an assignment (comments, blanks, anything else) are skipped. No inline comments.
    while IFS= read -r _l || [ -n "$_l" ]; do
        _l="${_l%$'\r'}"; _l="${_l#export }"
        [[ "$_l" =~ ^[A-Za-z_][A-Za-z0-9_]*= ]] || continue
        _k="${_l%%=*}"; _v="${_l#*=}"
        case "$_v" in \"*\") _v="${_v#\"}"; _v="${_v%\"}" ;; \'*\') _v="${_v#\'}"; _v="${_v%\'}" ;; esac
        [ -n "${!_k+x}" ] || export "$_k=$_v"
    done < "$ROOT/.env"
    unset _l _k _v
fi
if [ -z "${R1_PY:-}" ]; then
    if [ -x "$ROOT/.venv/bin/python" ]; then R1_PY="$ROOT/.venv/bin/python"; else R1_PY="$(command -v python3)"; fi
fi
R1_SDK_DIR="${R1_SDK_DIR:-$ROOT/r1-7a_sdk}"
if [ -z "${R1_ARM_PORT:-}" ]; then
    if [ -e /dev/r1arm ]; then R1_ARM_PORT=/dev/r1arm; else R1_ARM_PORT=/dev/ttyUSB0; fi
fi
R1_PORT="${R1_PORT:-8099}"
export R1_PY R1_SDK_DIR R1_ARM_PORT R1_PORT
export PYTHONPATH="$ROOT/src${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONUNBUFFERED=1
cd "$ROOT" || exit 1
