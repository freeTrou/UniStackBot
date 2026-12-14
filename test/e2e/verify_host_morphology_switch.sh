#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/lib/host_test_common.sh"
start_controller robot:=stationlite backend:=mock mode:=split
/usr/bin/python3 "$lib_dir/host_closed_loop.py" switch
stop_controller
