#!/bin/bash
# Start DSH (DeepSeek-Harness) with the R1-7a robot tools attached over MCP.
#   scripts/dsh.sh web                                     web UI (default http://127.0.0.1:3080)
#   scripts/dsh.sh headless "put the toothpaste in the pink cup"   one instruction, then exit
# With DEEPSEEK_API_KEY it uses the DeepSeek models; otherwise it adds config/dsh/claude-model.cordis.yml and goes
# through the Anthropic endpoint in ANTHROPIC_BASE_URL / ANTHROPIC_AUTH_TOKEN.
#   R1_DSH   the dsh executable (default: next to the interpreter, else on PATH)
set -e
. "$(dirname "$0")/env.sh"
export DSH_HOME="${DSH_HOME:-$ROOT/state/dsh_home}"
export R1_TASK_ROOT="$ROOT"
export R1_AGENT_PY="$R1_PY"
DSH="${R1_DSH:-$(dirname "$R1_PY")/dsh}"
[ -x "$DSH" ] || DSH="$(command -v dsh || true)"
[ -n "$DSH" ] || { echo "dsh not found: install DeepSeek-Harness or set R1_DSH" >&2; exit 1; }
APP="${1:-web}"; shift || true
"$DSH" --profile "$APP" --dump-default-config >/dev/null 2>&1 || true
PATCHES=(--patch "$ROOT/config/dsh/r1-robot.cordis.yml")
[ -n "$DEEPSEEK_API_KEY" ] || PATCHES+=(--patch "$ROOT/config/dsh/claude-model.cordis.yml")
exec "$DSH" --profile "$APP" "${PATCHES[@]}" "$@"
