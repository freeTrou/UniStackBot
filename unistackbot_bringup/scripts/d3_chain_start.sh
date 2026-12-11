#!/usr/bin/env bash
# D3-PAR M1 调试链控制 (终端A): start|stop|status
# 启动: d3_chain_start.sh start [robot]   (默认 mos_p20; domain 42; 板 12087/本地 12091)
# 停止: 按本次记录的 PID 精确清理 (不宽泛 pkill); 端口被占则报出持有进程。
set +u
DOMAIN=42
BOARD_PORT=12087
BIND_PORT=12091
PIDFILE=/tmp/unistackbot_d3/A/chain.pid
LOG=/tmp/unistackbot_d3/A/chain_m1.log
stop() {
  if [ -f "$PIDFILE" ]; then
    PGID=$(cat "$PIDFILE")
    kill -TERM -"$PGID" 2>/dev/null
    sleep 3
    kill -9 -"$PGID" 2>/dev/null
    rm -f "$PIDFILE"
  fi
  # 兜底: 仅清本链特征进程 (精确名)
  pkill -9 -f "fake_board_daemon $BOARD_PORT" 2>/dev/null
  sleep 1
  if ss -ulnp 2>/dev/null | grep -qE "$BOARD_PORT|$BIND_PORT"; then
    ss -ulnp 2>/dev/null | grep -E "$BOARD_PORT|$BIND_PORT"
    echo "[stop] 端口仍被占 (见上行持有者)"
    exit 1
  fi
  echo "[stop] 已清理"
}
status() {
  if ss -ulnp 2>/dev/null | grep -q "$BOARD_PORT"; then echo "fake_board: 运行中"; else echo "fake_board: 未运行"; fi
  if pgrep -f ros2_control_node > /dev/null; then echo "CM: 运行中"; else echo "CM: 未运行"; fi
}
case "${1:-start}" in
  start)
    stop
    source ~/.mos-compat-deps/env.sh
    cd /home/work/project/git_project/UniStackBot_ws
    source /opt/ros/humble/setup.bash
    source /tmp/unistackbot_d3/A/install/setup.bash
    export ROS_DOMAIN_ID=$DOMAIN
    export MOS_ARM_PREFIX=/home/work/project/git_project/UniStackBot_ws/src/mos_sources/.install/arm_controller
    export LD_LIBRARY_PATH="$MOS_ARM_PREFIX/lib:$MOS_DEPS/pino_install/lib:$MOS_DEPS/qp_install/lib:$MOS_DEPS/ml_install/lib:$MOS_DEPS/ruckig_lib/lib:${LD_LIBRARY_PATH:-}"
    setsid ros2 launch unistackbot_bringup d3_b_debug.launch.py \
      robot:="${2:-mos_p20}" \
      board_port:="$BOARD_PORT" bind_port:="$BIND_PORT" \
      > "$LOG" 2>&1 < /dev/null &
    echo $! > "$PIDFILE"
    sleep 8
    echo "[start] 已启动 (PID 组 $(cat $PIDFILE)); 日志 $LOG; rviz2 应已弹出"
    ;;
  stop) stop ;;
  status) status ;;
  *) echo "用法: $0 start|stop|status [robot]"; exit 2 ;;
esac
