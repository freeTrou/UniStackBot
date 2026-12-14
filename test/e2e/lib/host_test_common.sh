# Sourced by the host acceptance tests. Each launch owns a process group.
lib_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
e2e_dir=$(dirname "$lib_dir")
test_dir=$(dirname "$e2e_dir")
repo_root=$(dirname "$test_dir")
workspace=$(dirname "$(dirname "$repo_root")")
export PYTHONPATH="$lib_dir:$repo_root/unistackbot_demo/scripts${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
start_controller() {
  host_log=$(mktemp /tmp/unistackbot_host_XXXXXX.log)
  echo "launch $* ($host_log)"
  setsid ros2 launch unistackbot_bringup robot.launch.py "$@" >"$host_log" 2>&1 &
  host_pid=$!
  trap stop_controller EXIT
}
stop_controller() {
  kill -INT -- "-$host_pid" 2>/dev/null || true
  for _ in {1..50}; do kill -0 "$host_pid" 2>/dev/null || break; sleep .1; done
  kill -TERM -- "-$host_pid" 2>/dev/null || true
  wait "$host_pid" 2>/dev/null || true
  trap - EXIT
  if grep -E 'process has died|Segmentation fault|terminate called' "$host_log"; then
    echo "Host process failed; see $host_log" >&2
    return 1
  fi
}
