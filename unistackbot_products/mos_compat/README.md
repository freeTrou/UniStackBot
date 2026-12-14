# mos_compat —— /sdk 接口网关（产品线 API 层）

> **SDK 网关职责**：词汇翻译（零控制逻辑，安全全在控制器）；存在理由 = 框架不学产品词汇。
> **/sdk 面 = mos_sdk SDK_V2 逐项对齐**：13 订阅 + 9 服务 + `/sdk/status` 状态板
> （QoS 精确对齐：命令 best_effort / 规划 reliable）。机型差异住参数
> （本包 `config/<robot>_controllers.yaml` 的 `mos_sdk_interface:` 段）——新机型 = 新 yaml 段，代码零改动。
> 历史 SDK 配方入口为 `ros2 launch mos_compat sdk_machine.launch.py robot:=mos_p20 [backend:=udp_board fake_board:=true]`。

`sdk_machine.launch.py` 从本包加载 `launch/control.launch.py` 和产品配置。旧 SDK 配方仍依赖仓外模型及旧运动插件，当前框架不再提供这些控制器。标准关节广播器发布 `/joint_states` 与 `/dynamic_joint_states`，按关节名读取。通用机器人使用 `unistackbot_bringup robot.launch.py`。

MOS 专属算法由 `plugins/` 导出，配置与调试入口分别位于 `config/`、`launch/` 和 `scripts/`。部署时将配方的模型路径指向外部资产。未配置厂商库前缀时可构建产品包；启用相应插件需提供配套前缀。

## 已对齐面（2026-11-02 实测）

- 订阅 13：arm joint_servo / joint_plan(+speed_rate 解析) / cartesian_plan / cartesian_plan_offset
  (mos 14 值 xyz+rpy 布局+TCP 帧选择) / left+right_cartesian_servo / chassis / body(Float64MultiArray) /
  head / gripper×2 ([0,1] 比例) / hand×2 (诚实丢弃)
- 服务 9：set_control_mode / emergency_stop / set_tcp_offset / lookup+transform×4 (tf_buffer_ 真源) /
  set+get_motor_inhibit_policy (存储往返)
- 状态板：/sdk/status @10Hz——estop/control_mode/fk_valid 真源

## 挂账

- **MosSdk 库层归位**（2026-11-03 计划定稿：`docs/architecture/history/discussions/mos_compat_layering_plan.md`）——
  网关与控制器之间的语义层缺位（模式守卫/TCP 放错层/speed_rate 丢弃，mos 实码对照全部实锤）。
  新建 MosSdk 库层（mos 的 MosController 同款：守卫链+TCP 变换+waypoint+急停语义状态机，
  零 ROS 进程内库），网关降为薄 ROS 适配；speed_rate 归控制器 OTG 缩放；C++/py 库面兼容
  （mos 46 方法+30 示例）随批次 4 落地。计划含四批次与验收标准。
- action 三件服务器（进度/取消；topic 路径已覆盖执行，定义已吸收进 unistackbot_interface）
- speed_rate 执行缩放（全部解析+日志；JS/WB 按命令速度缩放能力归 M2a）
- hand 执行域（M5+ 灵巧手接入）
- /sdk/chassis/wheel_twist（M3 随 odom）
- /sdk/status 的 plan/collision/motor 段真源（M2b/M5）
- viz 观测面（desired_robot/* 等非 /sdk 前缀话题；RViz 调试需求时）
- mos 配置旋钮映射表（ARM_CONTROL_MODE 等 → 新家对照，半页；交付 SDK 维护人时）

外部 `arm_controller` 与 `robot_control_adapter` 必须按 ControlAlgorithm ABI v5 适配并重编。配置、命令和观测视图借用调用方内存，step 写入宿主提供的缓冲区。旧版 ABI 插件需要重新构建后才能装载。
