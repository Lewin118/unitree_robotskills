#!/bin/bash
# Practise one subtask and wait for it to finish: scripts/trial.sh <subtask> [times].
# The task runs as its own process, so a timeout in the caller does not kill it. List the subtasks with
# scripts/py -m r1task.core list
. "$(dirname "$0")/env.sh"
ID="${1:?subtask id}"; N="${2:-1}"
if pgrep -f "r1task[.]core trial" >/dev/null; then echo "a trial is already running"; else
    nohup setsid "$R1_PY" -m r1task.core trial "$ID" -n "$N" --no-wait > state/trial.log 2>&1 < /dev/null &
fi
sleep 3
for _ in $(seq "${WAIT:-88}"); do pgrep -f "r1task[.]core trial" >/dev/null || break; sleep 6; done
grep -v Warn state/trial.log | tail -3 | cut -c1-450
pgrep -x slow_move >/dev/null && echo "arm: powered" || echo "arm: torque off"
