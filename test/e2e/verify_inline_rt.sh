#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
work=$(mktemp -d /tmp/inline-rt-XXXXXX)
echo "Flight directory $work"
cp "$(ros2 pkg prefix --share unistackbot_bringup)"/config/robots/piper/*.yaml "$work/"
/usr/bin/python3 - "$work/robot.yaml" <<'PY'
from pathlib import Path
import sys
import yaml

path = Path(sys.argv[1])
cfg = yaml.safe_load(path.read_text())
cfg['runtime'].update(execution_mode='async_worker', inline_rt_budget_us=1000,
                      inline_rt_max_consecutive_overruns=3, inline_rt_overrun_policy='latch_hold',
                      flight_recorder=dict(enabled=True, capacity=2048, post_trigger_frames=100,
                                           output_dir=str(path.parent)))
path.write_text(yaml.safe_dump(cfg))
PY
start_controller config:="$work/robot.yaml" backend:=mock execution_mode:=inline_rt use_supervisor:=true
/usr/bin/python3 "$lib_dir/inline_rt_check.py" "$work"
stop_controller
