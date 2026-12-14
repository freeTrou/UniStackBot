#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
common="$root/unistackbot_common"
controller="$root/unistackbot_controller"
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
cd "$build"
for mode in plain tsan asan; do
  echo "=== $mode ==="
  flags=(-std=c++17 -O1 -g1 -pthread -fno-omit-frame-pointer -fno-pie -no-pie
         -I"$root" -I"$controller" -I"$common" -I"$common/ruckig/include"
         -I"$root/unistackbot_algorithm_solvers/control_plugins")
  runner=()
  if [[ $mode == tsan ]]; then
    flags+=(-fsanitize=thread)
    if [[ $(g++ -dumpversion) == 11 ]] && command -v gcc-12 >/dev/null; then
      flags+=("-L$(dirname "$(gcc-12 -print-file-name=libtsan.so)")")
    fi
    if setarch "$(uname -m)" -R true 2>/dev/null; then runner=(setarch "$(uname -m)" -R); fi
  elif [[ $mode == asan ]]; then
    flags+=(-fsanitize=address,undefined -fno-sanitize-recover=all)
  fi
  export TSAN_OPTIONS=halt_on_error=1 ASAN_OPTIONS=halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
  g++ "${flags[@]}" "$common/sp_ring/test_slot_exchange.cpp" -o slots
  "${runner[@]}" ./slots
  g++ "${flags[@]}" -c "$controller/runtime/runtime_context.cpp" -o runtime.o
  g++ "${flags[@]}" "$here/test_slot_runtime.cpp" runtime.o -o stress
  "${runner[@]}" ./stress
  printf '%s\0' "$common"/ruckig/src/ruckig/*.cpp | xargs -0 -n1 -P4 g++ "${flags[@]}" -c
  g++ "${flags[@]}" "$here/test_standalone.cpp" ./*.o -lyaml-cpp \
    -Wl,--wrap=_Znwm,--wrap=_Znam,--wrap=malloc -o standalone
  "${runner[@]}" ./standalone "$build/limits.yaml"
done
