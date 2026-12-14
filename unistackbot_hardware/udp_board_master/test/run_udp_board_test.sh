#!/usr/bin/env bash
# udp_board 主站测试 (2026-11-02 总线/协议拆分后; 2026-11-04 V2 批扩为四段):
#   ① V1 golden 帧测试 → 住 protocol 包 (56 cases, 存量回归)
#   ①b V2 槽位换算族 + 布局校验 + 空槽/事务性 → 住 protocol 包 (57 cases)
#   ② RTT 自测 (FakeBoard 本地往返)
#   ③ 主站 V2 门控/锁存/新鲜度活体测试 (评审 §12.3 必须覆盖项)
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$DIR/.."
PROTO="$PKG/../protocol"
SM="$PKG/../statemachine"
BUS="$PKG/../bus"
COMMON="$PKG/../../unistackbot_common"

SM_SRC=("$SM/src/board_safety.cpp" "$SM/src/board_chassis_safety.cpp" "$SM/src/node_safety_factory.cpp" \
	"$SM/src/unitree_im_safety.cpp" "$SM/src/cia402_safety.cpp" "$SM/src/dm_safety.cpp" \
	"$PROTO/src/unitree_im_core.cpp" "$PROTO/src/dm_motor_core.cpp")
FLAGS=(-std=c++17 -O2 -Wall -Wextra -Wpedantic -pthread -I"$PROTO/include")

echo "== [1] 帧契约 golden V1 (住 protocol 包, 存量) =="
g++ "${FLAGS[@]}" "$PROTO/test/test_board_protocol.cpp" "$PROTO/src/board_protocol.cpp" "$PROTO/src/fake_board.cpp" \
	-o /tmp/test_board_protocol
/tmp/test_board_protocol

echo "== [1b] 帧契约 V2 (槽位换算族/布局校验/空槽/事务性) =="
g++ "${FLAGS[@]}" "$PROTO/test/test_board_protocol_v2.cpp" "$PROTO/src/board_protocol.cpp" \
	-o /tmp/test_board_protocol_v2
/tmp/test_board_protocol_v2

echo "== [1c] HAL 独立对拍 (冻结 SHA 67a0a0c 参考, §11.6/§12.2) =="
g++ "${FLAGS[@]}" -I"$PROTO/test" "$PROTO/test/test_hal_crosscheck.cpp" "$PROTO/src/board_protocol.cpp" \
	-o /tmp/test_hal_crosscheck
/tmp/test_hal_crosscheck

echo "== [1d] BoardSafety (意图自清/粘性/灾难位) =="
g++ "${FLAGS[@]}" -I"$SM/include" "$SM/test/test_board_safety.cpp" "${SM_SRC[@]}" -o /tmp/test_board_safety
/tmp/test_board_safety

echo "== [2] RTT (FakeBoard 本地往返) =="
g++ "${FLAGS[@]}" -I"$PKG/include" -I"$COMMON" \
	"$PKG/test/test_rtt.cpp" "$PROTO/src/board_protocol.cpp" "$PROTO/src/fake_board.cpp" -o /tmp/test_udp_board_rtt
/tmp/test_udp_board_rtt

echo "== [3] 主站 V2 门控/锁存/新鲜度 (§12.3) =="
g++ "${FLAGS[@]}" -I"$PKG/include" -I"$SM/include" -I"$BUS/include" -I"$COMMON" \
	"$PKG/test/test_udp_master_v2.cpp" "$PKG/src/udp_master.cpp" "$PROTO/src/board_protocol.cpp" \
	"${SM_SRC[@]}" "$BUS/src/master_factory.cpp" "$PKG/src/board_assembly.cpp" -lyaml-cpp -o /tmp/test_udp_master_v2
/tmp/test_udp_master_v2

echo "== [3b] TSan 复跑 (R6 单写者验收; seqlock 白名单 = 组件建档抑制) =="
g++ -std=c++17 -O1 -g -fsanitize=thread -Wall -Wextra -pthread -I"$PROTO/include" -I"$PKG/include" \
	-I"$SM/include" -I"$BUS/include" -I"$COMMON" \
	"$PKG/test/test_udp_master_v2.cpp" "$PKG/src/udp_master.cpp" "$PROTO/src/board_protocol.cpp" "${SM_SRC[@]}" \
	"$BUS/src/master_factory.cpp" "$PKG/src/board_assembly.cpp" -lyaml-cpp -o /tmp/test_udp_master_v2_tsan
setarch "$(uname -m)" -R env TSAN_OPTIONS="suppressions=$COMMON/sp_latest/tsan_suppressions.txt" \
	/tmp/test_udp_master_v2_tsan | grep -vE "^rt_tune" | tail -3
