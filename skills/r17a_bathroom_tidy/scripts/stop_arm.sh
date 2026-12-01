#!/bin/bash
# Stop the arm controller. By default it exits holding position (q); --release sends mode 0 and drops torque (r).
# Before --release make sure the arm is supported: only the folded rest pose stays put without torque.
. "$(dirname "$0")/env.sh"
FIFO="$ROOT/state/arm.cmd"
CMD=q
[ "$1" = "--release" ] && CMD=r
if ! pgrep -x slow_move >/dev/null; then
    echo "slow_move is not running"
    exit 0
fi
echo "$CMD" > "$FIFO"
for _ in $(seq 20); do
    pgrep -x slow_move >/dev/null || { echo "stopped"; exit 0; }
    sleep 0.2
done
echo "it did not exit on command; sending SIGINT"
pkill -INT -x slow_move
