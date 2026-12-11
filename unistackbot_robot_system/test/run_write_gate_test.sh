#!/usr/bin/env bash
# D2-P1 write() 边界离线测试 (stub master 捕获 publish_cmd; 双配方断言, bus4 不参与)
set -e
WS=/home/work/project/git_project/UniStackBot_ws
if [[ ! -f "${MOS_P20_XACRO:-}" ]]; then
    echo "请设置 MOS_P20_XACRO 指向外部 MOS P20 xacro 文件" >&2
    exit 2
fi
source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
HERE=$(cd "$(dirname "$0")" && pwd)
WORK=/tmp/p1_write_gate
mkdir -p "$WORK"

# 1) 双配方 URDF 展开 (xacro $(find) 须 workspace 已 source; motion_profile_file 解析为绝对路径)
xacro "$MOS_P20_XACRO" \
	backend:=udp_board motion_profile:=arms > "$WORK/mos_p20_arms.urdf"
xacro "$MOS_P20_XACRO" \
	backend:=udp_board motion_profile:=arm_lift > "$WORK/mos_p20_arm_lift.urdf"

# 2) 独立 cmake 构建 (正式导出 target; 非 colcon)
cmake -S "$HERE" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Release > "$WORK/configure.log" 2>&1 || { tail -20 "$WORK/configure.log"; exit 1; }
cmake --build "$WORK/build" > "$WORK/build.log" 2>&1 || { tail -30 "$WORK/build.log"; exit 1; }

# 3) 运行 (arms 在前, arm_lift 在后; 断言失败非零退出)
"$WORK/build/write_gate_test" "$WORK/mos_p20_arms.urdf" "$WORK/mos_p20_arm_lift.urdf"
