# D2-O1 配置库存对照与反馈字段映射

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-05。性质：纯盘点，无代码改动，无测试重跑。

范围：当前源码配置与反馈数据路径，不代表实机已安装库存或物理定标通过。motion列按arm_lift profile解释。

## 1. 关节清单三层对照

### 1.1 ros2_control 声明（26 关节）

| # | 关节名 | 组归属 | slot_kind | motion | 反馈 |
|---|---|---|---|---|---|
| 1 | left_shoulder_pitch_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 2 | left_shoulder_roll_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 3 | left_shoulder_yaw_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 4 | left_elbow_pitch_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 5 | left_wrist_yaw_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 6 | left_wrist_roll_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 7 | left_wrist_pitch_joint | left_arm | arm_head | ✓ | pos/vel/eff |
| 8 | left_gripper_joint | grippers | arm_head | ✗ | pos/vel/eff |
| 9 | right_shoulder_pitch_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 10 | right_shoulder_roll_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 11 | right_shoulder_yaw_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 12 | right_elbow_pitch_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 13 | right_wrist_yaw_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 14 | right_wrist_roll_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 15 | right_wrist_pitch_joint | right_arm | arm_head | ✓ | pos/vel/eff |
| 16 | right_gripper_joint | grippers | arm_head | ✗ | pos/vel/eff |
| 17 | head_yaw_joint | head | arm_head | ✗ | pos/vel/eff |
| 18 | head_pitch_joint | head | arm_head | ✗ | pos/vel/eff |
| 19 | body_joint | body_lift | lift | ✓ | pos/vel/eff |
| 20 | left_front_steering_joint | (未编组) | steer | ✗ | pos/vel/eff |
| 21 | left_front_wheel_joint | (未编组) | wheel_drive | ✗ | pos/vel/eff |
| 22 | left_rear_steering_joint | (未编组) | steer | ✗ | pos/vel/eff |
| 23 | left_rear_wheel_joint | (未编组) | wheel_drive | ✗ | pos/vel/eff |
| 24 | right_front_steering_joint | (未编组) | steer | ✗ | pos/vel/eff |
| 25 | right_front_wheel_joint | (未编组) | wheel_drive | ✗ | pos/vel/eff |
| 26 | right_rear_steering_joint | (未编组) | steer | ✗ | pos/vel/eff |

**19 = topology 组目录范围**；**26 = ros2_control 声明总数**。差 7 = 轮端关节未编入 topology 组。

### 1.2 profile 允许集（15 轴）

arms(14) + body_lift(1) = 15；head(2) + grippers(2) + wheels(7) = 11 运动关闭反馈保留。

### 1.3 轮端（8 关节，含缺项）

右后驱动轮 `right_rear_wheel_joint` 未在当前ros2_control中声明；模型中存在，绑定待核，不能算进当前26项或作为空槽事实。其余7项slot_bus=3，arm_lift profile未开放运动：

| 关节 | slot_motor |
|---|---|
| right_front_wheel_joint | 0 |
| left_front_wheel_joint | 1 |
| left_rear_wheel_joint | 2 |
| right_front_steering_joint | 4 |
| left_front_steering_joint | 5 |
| left_rear_steering_joint | 6 |
| right_rear_steering_joint | 7 |

槽3当前无该驱动轮绑定，不能据此断言实机未安装。以上槽位仅为当前候选配置。

## 2. 反馈字段映射

| 接口 | 来源 | 单位 | 有效标志 | 时间 |
|---|---|---|---|---|
| position | RobotSystem read ← NodeSnapshot.fb.position（valid 快照） | 按关节类型：旋转rad、升降m；夹爪/轮端实机物理映射待核 | feedback_valid | feedback_stamp |
| velocity | 同上 fb.speed | 按关节类型：rad/s或m/s；对应实际设备换算待核 | 同上 | 同上 |
| effort | RobotSystem read ← NodeSnapshot.fb.tau；当前UDP V2按slotDecodeFeedback解码，非恒零 | 协议换算值；旋转Nm、升降N等物理单位及定标尚不能仅凭字段名保证 | 帧级feedback_valid不等于该字段物理定标已验证 | 同上 |
| feedback_valid | NodeSnapshot.valid | 1/0 | 自身 | 同上 |
| feedback_stamp | NodeSnapshot.stamp_ns → double 秒；UDP主站收到合格帧时的本机单调接收时间 | s，非ROS时间/设备采样时间 | 与valid配合判断，失鲜保留旧值 | 自身 |

JSB `/joint_states`透传pos/vel/eff。EEB `/ee_state`为FK计算结果，必要输入失效时静默，恢复后续发；该最小接缝已验收。健康伴生发布名为`~/joint_states_health`，当前默认部署展开为`/joint_state_broadcaster/joint_states_health`（DynamicJointState）。源单调接收时间不直接填入ROS header.stamp。

当前valid是快照级有效性，不是逐字段supported掩码；double秒也不是保真uint64样本身份。字段支持掩码、clock_domain、sample_id等扩展随D3实际消费者补齐，本批未声称已经实现。

## 3. 已知尾项

right_rear_wheel声明/绑定及实机完整库存待核；effort物理单位与定标待证；逐字段支持及保真身份随实际消费者补齐；dependencies撤权D3；release对拍记账。不重验EEB，不因本盘点重跑已有矩阵。

## 4. 源码复核入口

- `unistackbot_description/mobile_manipulators/mos_p20/urdf/mos_p20.urdf.xacro`：ros2_control的26项声明及槽位；`mos_p20.urdf`含右后驱动轮模型关节。
- `unistackbot_bringup/config/mos_p20_topology.yaml`及`mos_p20_arm_lift_profile.yaml`：19项组目录和15轴允许集。
- `unistackbot_robot_system/src/robot_system.cpp`的read：position/speed/tau与valid/stamp消费。
- `unistackbot_hardware/protocol/src/board_protocol.cpp`的slotDecodeFeedback与decodeBoardResponseV2：当前V2 effort来源；旧V1恒零注释不代表V2路径。
- UDP主站的合格帧分支及JSB伴生发布器：接收时间与话题名。
