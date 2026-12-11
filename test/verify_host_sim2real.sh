#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/host_test_common.sh"
for backend in mock mujoco; do
  start_host robot:=piper backend:="$backend"
  scenario=tracking
  [[ $backend == mock ]] && scenario=inject
  /usr/bin/python3 "$test_dir/host_closed_loop.py" "$scenario"
  stop_host
done
