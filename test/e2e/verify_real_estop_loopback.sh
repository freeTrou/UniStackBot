#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
fixture="$test_dir/fixtures/real_udp_loopback"
protocol="$repo_root/unistackbot_hardware/protocol"
work=$(mktemp -d /tmp/real-udp-XXXXXX)
echo "Wire capture: $work/frames"
cp "$fixture"/*.yaml "$work/"
g++ -std=c++17 -O2 -I"$protocol/include" "$fixture/board.cpp" "$protocol/src/board_protocol.cpp" -o "$work/board"
"$work/board" >"$work/frames" &
board_pid=$!
cleanup_board() {
  kill "$board_pid" 2>/dev/null || true
  wait "$board_pid" 2>/dev/null || true
}
trap cleanup_board EXIT
for _ in {1..100}; do
  [[ -s "$work/frames" ]] && break
  sleep .02
done
read -r port <"$work/frames"
local_port=$(python3 -c 'import socket
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.bind(("", 0))
    print(sock.getsockname()[1])')
sed "s/127.0.0.1:39001:39002/127.0.0.1:$port:$local_port/" "$fixture/arm.urdf" >"$work/arm.urdf"
if [[ ${1:-} == --supervisor ]]; then
  sed -i '/<param name="bus">/a\      <param name="export_bus_state">true</param>' "$work/arm.urdf"
  echo '  supervisor: true' >>"$work/robot.yaml"
fi
start_controller config:="$work/robot.yaml" backend:=real
trap 'stop_controller || true; cleanup_board' EXIT
/usr/bin/python3 "$lib_dir/real_estop.py" "$work/frames"
if [[ ${1:-} == --supervisor ]]; then
  /usr/bin/python3 "$lib_dir/supervisor_check.py" loopback
fi
result=0
stop_controller || result=$?
cleanup_board
grep -q "admission=2 reason=13 type=0 detail=emergency stop latched" "$host_log" || { echo "No streaming rejection recorded" >&2; exit 1; }
exit "$result"
