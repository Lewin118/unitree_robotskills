#!/bin/bash
# Start everything around the arm (whatever is already running is left alone): wrist / scene / overhead camera
# publishers, the live tracker and the dashboard. The arm controller is not started here: scripts/start_arm.sh,
# or the run brings it up on demand.
#
#   R1_WRIST_CAM  wrist camera device (default: the JR0002 by-id link)
#   R1_SAM3       1 = start the SAM3 segmentation server, 0 = do not; default: start it if the sam3 package is installed.
#                 The default flow (settings.segment = vlm) does not use it, except as the fallback for a failed model call.
#
# The scene and overhead cameras are two identical UGREEN cameras with the same serial number, so by-id cannot tell
# them apart: cam_pub's auto:scene / auto:top finds them itself and assigns them by USB port order. If the two views
# are swapped, press the swap button on the film page (/film) or set "swap" in state/cams.json.
. "$(dirname "$0")/env.sh"
WRIST="${R1_WRIST_CAM:-/dev/v4l/by-id/usb-JR0002_JR0002_JR0002-video-index0}"
mkdir -p state frames logs

up() {  # up <pgrep pattern> <log> <command...>
    local pat="$1" log="$2"; shift 2
    if pgrep -f "$pat" >/dev/null; then echo "already running  $pat"; return; fi
    nohup setsid "$@" > "$log" 2>&1 < /dev/null &
    echo "started          $pat"
}

if [ -e "$WRIST" ]; then
    up "cam_pub --name wris[t]" state/cam_wrist.log "$R1_PY" -m dashboard.cam_pub --name wrist --source "mjpeg:$WRIST" --size 640x480 --fps 30
else
    echo "wrist camera not found: $WRIST (set R1_WRIST_CAM)"
fi
up "cam_pub --name scen[e]" state/cam_scene.log "$R1_PY" -m dashboard.cam_pub --name scene --source auto:scene --size 1280x720 --fps 15
up "cam_pub --name to[p]" state/cam_top.log "$R1_PY" -m dashboard.cam_pub --name top --source auto:top --size 1280x720 --fps 15
if [ "${R1_SAM3:-auto}" = 1 ] || { [ "${R1_SAM3:-auto}" = auto ] && "$R1_PY" -c "import importlib.util, sys; sys.exit(importlib.util.find_spec('sam3') is None)" 2>/dev/null; }; then
    up "r1task[.]real[.]seg_serve[r]" state/seg_server.log "$R1_PY" -m r1task.real.seg_server
fi
up "r1task[.]real[.]liv[e]" state/live.log "$R1_PY" -m r1task.real.live
# The port is part of the pattern: a test dashboard on another port must not count as "already running".
up "dashboard[.]server --mode real --port $R1_PORT" state/dashboard.log "$R1_PY" -m dashboard.server --mode real --port "$R1_PORT"
sleep 3
echo "dashboard http://127.0.0.1:$R1_PORT/   architecture page /arch"
