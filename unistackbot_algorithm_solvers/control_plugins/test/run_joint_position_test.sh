#!/usr/bin/env bash
# D3-B 腰插件离线五方法测试 (无宿主/无 ROS/无总线; 本批唯一 joint_position_adapter 测试入口)
# 用法: bash control_plugins/test/run_joint_position_test.sh
#   依赖: 契约头 (unistackbot_algorithm; include 基 = 源根或安装 include) +
#   OtgStreamDyn (vendored ruckig, 源随库) + yaml-cpp
#   缺省消费本仓源树; RC_CONTRACT_INCLUDE 可指安装前缀 include (A 前缀等)
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
PKG=$(cd "$HERE/../.." && pwd)                      # unistackbot_algorithm_solvers
SRC=$(cd "$PKG/.." && pwd)                          # UniStackBot 源根
CONTRACT=${RC_CONTRACT_INCLUDE:-$SRC}
WORK=${RC_BUILD_DIR:-/tmp/unistackbot_d3/B/rc_adapter_test}
mkdir -p "$WORK"

g++ -Wl,--wrap=_Znwm,--wrap=_Znam,--wrap=malloc -std=c++17 -O2 -Wall -Wextra -Wpedantic \
	-I"$PKG/control_plugins" \
	-I"$CONTRACT" \
	-I"$SRC/unistackbot_common" \
	-I"$SRC/unistackbot_common/ruckig/include" \
	"$HERE/test_joint_position_adapter.cpp" \
	"$SRC/unistackbot_common/ruckig/src/ruckig/"*.cpp \
	-o "$WORK/test_joint_position_adapter" \
	$(pkg-config --cflags --libs yaml-cpp 2>/dev/null || echo -lyaml-cpp) \
	> "$WORK/build.log" 2>&1 || { tail -30 "$WORK/build.log"; exit 1; }

"$WORK/test_joint_position_adapter"
