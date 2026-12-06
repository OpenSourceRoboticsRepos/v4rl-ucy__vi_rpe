#!/bin/bash
# Env: DEMO_DURATION (60), DEMO_RTF (1.0), PF_FALSE_DETECTIONS (0: pf_mpe injects N random false LED detections per frame)
# Headless VI-RPE demo: starts a private ROS master and runs docker/demo.launch on a synthetic sequence.
set -e
export PYTHONUNBUFFERED=1
source /ws/devel/setup.bash
DOMAIN=${ROS_DOMAIN_ID:-257}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT:-$((11300 + DOMAIN))}
export ROS_HOSTNAME=localhost
echo "[demo] ROS master at $ROS_MASTER_URI; duration ${DEMO_DURATION:-60} s (sim time, real-time factor ${DEMO_RTF:-1.0})"
roslaunch -p ${ROS_MASTER_URI##*:} /ws/src/vi_rpe/docker/demo.launch duration:=${DEMO_DURATION:-60} rtf:=${DEMO_RTF:-1.0} false_detections:=${PF_FALSE_DETECTIONS:-0} 2>&1 \
  | grep --line-buffered -v -E 'pre The transform|The transform: icarus|^\s*$'
if [ -d /out ]; then cp -r /tmp/virpe_out/. /out/ 2>/dev/null || true; cp /tmp/virpe_first_frame.png /out/ 2>/dev/null || true; fi
