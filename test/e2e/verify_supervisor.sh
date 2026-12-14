#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"

start_controller robot:=r1_pro backend:=mock mode:=split use_supervisor:=true
/usr/bin/python3 "$lib_dir/supervisor_check.py" split
stop_controller

start_controller robot:=piper backend:=mock use_supervisor:=true
/usr/bin/python3 "$lib_dir/supervisor_check.py" feedback
stop_controller

# Isolate synthetic inputs from real controller and broadcaster topics.
host_log=$(mktemp /tmp/unistackbot_supervisor_XXXXXX.log)
echo "Standalone supervisor ($host_log)"
setsid ros2 run unistackbot_bringup supervisor_node --ros-args \
  -p 'hosts:=[probe]' -p host_silent_timeout_s:=0.4 \
  -r /dynamic_joint_states:=/probe/dynamic -r /sim_control/paused:=/probe/paused \
  -r /supervisor/alerts:=/probe/alerts >"$host_log" 2>&1 &
host_pid=$!
trap stop_controller EXIT
/usr/bin/python3 "$lib_dir/supervisor_check.py" probe
stop_controller

bash "$e2e_dir/verify_real_estop_loopback.sh" --supervisor
