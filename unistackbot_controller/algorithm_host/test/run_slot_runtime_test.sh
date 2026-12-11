#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
for mode in plain tsan; do
  flags=()
  runner=()
  if [[ $mode == tsan ]]; then
    flags=(-fsanitize=thread -fno-omit-frame-pointer -fno-pie -no-pie)
    # Jammy's GCC 11 libtsan lacks the pthread_cond_clockwait interceptor.
    if [[ $(g++ -dumpversion) == 11 ]] && command -v gcc-12 >/dev/null; then
      flags+=("-L$(dirname "$(gcc-12 -print-file-name=libtsan.so)")")
    fi
    if setarch "$(uname -m)" -R true 2>/dev/null; then runner=(setarch "$(uname -m)" -R); fi
  fi
  g++ -std=c++17 -O1 -g -pthread "${flags[@]}" -I"$root" -I"$root/unistackbot_controller" \
    "$here/test_slot_runtime.cpp" "$root/unistackbot_controller/runtime/runtime_context.cpp" -o "$build/$mode"
  TSAN_OPTIONS=halt_on_error=1 "${runner[@]}" "$build/$mode"
done
