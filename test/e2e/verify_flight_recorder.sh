#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
work=$(mktemp -d /tmp/flight-e2e-XXXXXX)
echo "Flight directory: $work"
cp "$(ros2 pkg prefix --share unistackbot_bringup)"/config/robots/piper/*.yaml "$work/"
/usr/bin/python3 - "$work" <<'PY'
from pathlib import Path
import sys
import yaml

path = Path(sys.argv[1]) / 'robot.yaml'
cfg = yaml.safe_load(path.read_text())
cfg['runtime']['flight_recorder'] = dict(enabled=True, capacity=2048, post_trigger_frames=150,
                                         output_dir=str(path.parent))
path.write_text(yaml.safe_dump(cfg))
PY
start_controller config:="$work/robot.yaml" backend:=mock
/usr/bin/python3 "$lib_dir/flight_recorder_check.py" "$work"
stop_controller
