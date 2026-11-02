# mos_compat —— /sdk 接口网关（产品线 API 层）

> **定位**：纯词汇翻译层（零控制逻辑，安全全在控制器）；存在理由 = 框架不学产品词汇。
> **/sdk 面 = mos_sdk SDK_V2 逐项对齐**：13 订阅 + 9 服务 + `/sdk/status` 状态板
> （QoS 精确对齐：命令 best_effort / 规划 reliable）。机型差异住参数
> （bringup `config/<robot>_controllers.yaml` 的 `mos_sdk_interface:` 段）——新机型 = 新 yaml 段，代码零改动。
> 一键整机：`ros2 launch mos_compat sdk_machine.launch.py robot:=mos_p20 [backend:=udp_board fake_board:=true]`。

## 已对齐面（2026-11-02 实测）

- 订阅 13：arm joint_servo / joint_plan(+speed_rate 解析) / cartesian_plan / cartesian_plan_offset
  (mos 14 值 xyz+rpy 布局+TCP 帧选择) / left+right_cartesian_servo / chassis / body(Float64MultiArray) /
  head / gripper×2 ([0,1] 比例) / hand×2 (诚实丢弃)
- 服务 9：set_control_mode / emergency_stop / set_tcp_offset / lookup+transform×4 (tf_buffer_ 真源) /
  set+get_motor_inhibit_policy (存储往返)
- 状态板：/sdk/status @10Hz——estop/control_mode/fk_valid 真源

## 挂账

- **MosController C++/Python 库面兼容**（用户裁决 2026-11-02：需要做，排在后面）——
  mos 仓内 `include/mos_sdk/mos_sdk.h`（46 方法 C++ API）+ Python 包（`from mos_sdk import
  MosController, Mode, SE3`，包本体随部署发 /opt/lumos，仓内 16+ py 示例 + 14 cpp 示例为消费形态）。
  兼容路径预判：MosController = /sdk ROS 面之上的薄封装库（connect/状态机 + set* 方法转发到
  本网关话题/服务），C++ 与 py 双发，住本包（products 域）；ROS 面（本网关）已就绪即其地基。
  触发时点：SDK 维护人/外部调用方迁移。
- action 三件服务器（进度/取消；topic 路径已覆盖执行，定义已吸收进 unistackbot_interface）
- speed_rate 执行缩放（全部解析+日志；JS/WB 按命令速度缩放能力归 M2a）
- hand 执行域（M5+ 灵巧手接入）
- /sdk/chassis/wheel_twist（M3 随 odom）
- /sdk/status 的 plan/collision/motor 段真源（M2b/M5）
- viz 观测面（desired_robot/* 等非 /sdk 前缀话题；RViz 调试需求时）
- mos 配置旋钮映射表（ARM_CONTROL_MODE 等 → 新家对照，半页；交付 SDK 维护人时）
