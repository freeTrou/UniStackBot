#!/usr/bin/env bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
g++ -std=c++17 -O2 -Wall -Wextra -I"$root" "$here/test_external_algorithm_adapter.cpp" \
  -Wl,--wrap=_Znwm,--wrap=_Znam,--wrap=malloc -lyaml-cpp -o "$work/test"
"$work/test" "$work/limits.yaml"
