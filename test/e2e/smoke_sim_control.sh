#!/usr/bin/env bash
# Mock SimControl services and measured UnifiedController tracking.
set -eo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/lib/host_test_common.sh"
if ! command -v ros2 >/dev/null || ! ros2 pkg prefix unistackbot_bringup >/dev/null 2>&1; then
    source /opt/ros/humble/setup.bash
    if [[ -f "$workspace/install/setup.bash" ]]; then source "$workspace/install/setup.bash"; fi
fi
set -u
start_controller robot:=piper backend:=mock use_rviz:=false
/usr/bin/python3 "$lib_dir/smoke_sim_control.py"
stop_controller
