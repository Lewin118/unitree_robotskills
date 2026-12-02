#!/bin/bash
# Record a hand-guided demonstration: scripts/teach.sh <name>      e.g. scripts/teach.sh cup_pink_stand
# Starts the controller if needed. When recording ends the arm holds its last pose;
# scripts/teach.sh --home folds it back and drops torque.
. "$(dirname "$0")/env.sh"
if ! pgrep -x slow_move >/dev/null; then
    scripts/start_arm.sh || exit 1
    echo "waiting for the controller handshake (about 12 s)..."
    sleep 13
fi
if [ "$1" = "--home" ]; then
    exec "$R1_PY" -c "
import numpy as np
from r1task.real.link import RealArm, REST_Q
from r1task.real.skills import low_pose
a = RealArm(speed=0.15); a.payload_kg = 0
a.move(low_pose(a.q)); a.move(low_pose(np.zeros(7))); a.grip(0.0); a.move(REST_Q, tol=0.08); a.gripper_off(); a.park()
print('folded and torque off')"
fi
exec "$R1_PY" -m r1task.real.teach "$@"
