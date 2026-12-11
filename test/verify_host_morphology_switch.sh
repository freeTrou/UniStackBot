#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/host_test_common.sh"
start_host robot:=stationlite backend:=mock mode:=split
/usr/bin/python3 "$test_dir/host_closed_loop.py" switch
stop_host
