#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/lib/host_test_common.sh"
start_controller robot:=piper backend:=mock algorithm_mode:=external state_publish_rate_hz:=200
ros2 run unistackbot_demo demo_external_algorithm.py --target .15
/usr/bin/python3 "$lib_dir/unified_access.py"
stop_controller
