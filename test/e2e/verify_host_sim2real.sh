#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/lib/host_test_common.sh"
for backend in mock mujoco; do
  start_controller robot:=piper backend:="$backend"
  scenario=tracking
  [[ $backend == mock ]] && scenario=inject
  /usr/bin/python3 "$lib_dir/host_closed_loop.py" "$scenario"
  stop_controller
done
