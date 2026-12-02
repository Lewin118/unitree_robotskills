#!/bin/bash
# Start the arm controller: slow_move in interactive mode reads commands from the FIFO state/arm.cmd and writes
# its state to state/arm.json. It is the only process that touches the serial port; the dashboard and the run only
# read the state file and write to the FIFO.
#
#   scripts/start_arm.sh            start (no-op if it is already running)
#   scripts/stop_arm.sh             stop, holding position; --release drops torque
set -e
. "$(dirname "$0")/env.sh"
SPEED="${R1_ARM_SPEED:-0.10}"
FIFO="$ROOT/state/arm.cmd"
LOG="$ROOT/state/arm.log"

if pgrep -x slow_move >/dev/null; then
    echo "slow_move is already running (pid $(pgrep -x slow_move))"
    exit 0
fi
if [ ! -x "$R1_SDK_DIR/bin/slow_move" ]; then
    echo "no $R1_SDK_DIR/bin/slow_move: clone r1-7a_sdk, apply patches/r1-7a_sdk.patch and build it (docs/development.md)" >&2
    exit 1
fi
mkdir -p "$ROOT/state"
[ -p "$FIFO" ] || { rm -f "$FIFO"; mkfifo "$FIFO"; }
cd "$R1_SDK_DIR/bin"
# <> opens the FIFO read-write, so the controller never sees EOF when no writer is attached.
# Line buffering keeps the last lines in the log if the process dies; the exit code is appended (>128 = killed by a signal).
# setsid detaches it from the calling shell's session, so signals sent to that shell on exit do not reach it.
# --state-file is absolute: the controller's default is relative to its own directory, which is only right for ./r1-7a_sdk.
nohup setsid bash -c 'stdbuf -oL -eL ./slow_move -r --port "$0" -i --speed "$1" --state-file "$3" <> "$2"; echo "[slow_move exit code $?] $(date +%T)"' \
    "$R1_ARM_PORT" "$SPEED" "$FIFO" "$ROOT/state/arm.json" > "$LOG" 2>&1 &
sleep 0.5
echo "slow_move started (pid $(pgrep -x slow_move)) on $R1_ARM_PORT, log $LOG"
