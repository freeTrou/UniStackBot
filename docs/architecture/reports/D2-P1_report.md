# D2-P1 报告：启动装配联动与双配方权限一致性

日期：2026-11-05。批次：D2-P1（权限一致性收口）。执行：GLM；裁决：用户+方案负责人（A/B/C 三点 2026-11-05）。

## 0. 结论

| 项 | 代码完成 | 本地通过 | 已部署 | 实机通过 |
|---|---|---|---|---|
| 启动装配联动（launch 推导 JS 列表） | ✓ | ✓（arms 24/24 + arm_lift 24/24 断言） | — | — |
| URDF 有效 command 声明与导出同步 | ✓ | ✓（三方逐名集合相等 n=14 / n=15） | — | — |
| write() 边界逐类门控证据 | ✓ | ✓（离线 stub 测试全断言过） | — | — |
| sdk_machine 只透传 | ✓ | ✓ | — | — |
| mock 旧路径回归 | ✓ | ✓（29/4 同基线） | — | — |

mock 链通过**仅证明旧 19 轴能力路径未退化**（裁决 A），不作为配方行为等价的证据。配方权限验证由 UDP/FakeBoard 双配方承担。

## 1. 本批改动

| 文件 | 内容 |
|---|---|
| `unistackbot_bringup/unistackbot_bringup/recipe_assembly.py`（新） | C1 解析单一权威：topology/profile 展开 + JS 实例发现 + 权限推导（deploy_assemble 与 launch 同源消费） |
| `unistackbot_bringup/launch/control.launch.py` | `js_controllers:=auto` 推导：udp_board=配方允许集（逐实例认领⊆允许集，含跳过原因日志）；kinematic=yaml type 发现（verify/mujoco-gz 同款）。显式列表在 udp_board 下过权限校验（fail-fast 列越界关节） |
| `unistackbot_products/mos_compat/launch/sdk_machine.launch.py` | js_controllers 默认改 `auto`，只透传 motion_profile；删除硬编码四实例表 |
| `unistackbot_description/.../mos_p20.urdf.xacro` | **有效 command 声明=配方导出面**（Humble RM 硬约束：导出⊇声明，多声明拒启 `Wrong state or command interface configuration`，本批实测）。双臂14恒开放；升降=arm_lift（udp 链）；头/夹爪=反馈专用（udp 链）；kinematic 链保留 19 轴全能力（mock 四件式基线，裁决 A） |
| `unistackbot_bringup/scripts/deploy_assemble.py` | 解析收敛到 recipe_assembly（行为不变，D2-C1 输出格式保留） |
| `unistackbot_bringup/CMakeLists.txt` | `ament_python_install_package` 安装配方解析模块 |
| `unistackbot_robot_system/CMakeLists.txt` | 正式导出面（`ament_export_targets/libraries`；离线测试同源链接） |
| `unistackbot_robot_system/test/{write_gate_test.cpp,run_write_gate_test.sh,CMakeLists.txt}`（新） | 离线 write() 边界测试：stub master 捕获 publish_cmd，双配方断言 |

`cmd_arm` 属性当前恒 true 未被条件引用，作为配方↔声明同步表的结构位保留。

## 2. 双配方结果对照

### 2.1 接口（CM list_hardware_interfaces）

| 项 | arms | arm_lift |
|---|---|---|
| 命令接口 | 14（双臂），全部 [claimed] | 15（双臂+body_joint），全部 [claimed] |
| body_joint/position | 无此行 | `[available] [claimed]` |
| head/gripper 命令行 | 无 | 无 |
| 轮端命令行 | 无 | 无 |
| 状态接口 | 130 = 26 关节×5（pos/vel/eff/feedback_valid/feedback_stamp） | 同左 |

三方逐名集合比对（裁决 B 新防线，`/tmp/p1_setsync.py`）：**profile 允许集 = 展开后 URDF command 声明 = CM 实际导出**，arms n=14、arm_lift n=15，逐名相等。

### 2.2 活跃控制器

| 控制器 | arms | arm_lift |
|---|---|---|
| joint_state_broadcaster | active | active |
| js_arms | active | active |
| js_torso | 不存在（未 load） | active |
| js_head / js_gripper | 不存在 | 不存在 |
| ee_state_broadcaster | active | active |
| CM / JTC | inactive 常驻 | 同左 |
| whole_body_controller | unconfigured（装载待激活） | 同左 |

launch 推导日志（证据行）：`配方推导 (profile=arms, 允许 14 轴): 启动 ['js_arms']; 跳过 {js_head/js_torso/js_gripper: 认领超出允许集: [逐名]}`；arm_lift 对应 `启动 ['js_arms', 'js_torso']`。

### 2.3 认领边界（负例，arms 配方）

`js_torso` 手动 load→激活（STRICT）：**LOAD_OK=True → SWITCH_OK=False**（预期拒绝；超时/无响应不计为通过）。卸载前查询（裁决第 3 条，防清理掩盖残留）：`JS_TORSO_STATE=unconfigured`（配置阶段即拒）、`CLAIMED_N=14`（无越界认领）、`BODY_CLAIMED=False`；随后 UNLOAD_OK=True 无残留。

### 2.4 反馈保留（26 关节）

两配方 `/joint_states` 均含 26 关节（双臂+头+夹爪+轮端+升降），`COUNT=26`；健康伴生按名断言 left_shoulder_pitch/body_joint/head_yaw 均 `feedback_valid=1`；`/ee_state` 在流。运动关闭部位反馈不随权限关闭，达成。

### 2.5 发送边界

**离线 write() 边界测试**（stub master 捕获 publish_cmd，无网络无 bus4 参与）：

| 断言 | arms | arm_lift |
|---|---|---|
| URDF 有效声明 = 导出面 | 14=14 | 15=15 |
| 左肩命令 0.3 → publish_cmd | kRun / 0.3 / cruise 3.0 | 同左 |
| body_joint（腰） | **kStop / 0**（无命令面，锚定存在也不变） | kRun（播种实测位→命令 0.3 **透传** / cruise 0.1） |
| 头/夹爪（禁用 arm 类） | 无反馈前 kStop；锚定后 kRun@实测位 | 同左 |
| 轮端 | kStop 恒定 | 同左 |
| 反馈伴生量 | feedback_valid=1 / stamp=12345×1e-9 传播 | 同左 |

**分层事实（裁决 C）**：arm_lift 下腰命令经 RobotSystem write() 透传到主站（离线证据），但 bus4 模式字 0x00 未确认 → 主站门控不放行（E2E 中 body 保持 0.499115 为观测）。**kStop/查询模式 ≠ 腰机械保持**——不能据 bus4 门控推断腰保持行为；profile idle_policy 仍标 sim_only。实机双臂运动前必须现场确认当前模式下腰的保持/制动/断流行为，必要时只补本机最小保持路径。

## 3. 执行命令与结果

| 命令 | 结果 |
|---|---|
| `bash .../robot_system/test/run_write_gate_test.sh` | 全部断言通过（exit 0） |
| `bash /tmp/p1_e2e.sh arms` | 24/24 PASS（exit 0） |
| `bash /tmp/p1_e2e.sh arm_lift` | 24/24 PASS（exit 0） |
| `bash test/verify_robot.sh mos_p20` | PASS=29 FAIL=4（4=存量挂账：链指纹 3+MJCF 1，同基线） |
| `xacro mos_p20.urdf.xacro backend×profile` | kinematic=19/19；udp arms=14；udp arm_lift=15 |

E2E 断言脚本与 helper 位于 /tmp（p1_e2e.sh / p1_setsync.py / p1_torso_neg.py / p1_jscheck.py），本轮会话产物；solidified 入库仅本节所列仓库文件。

## 4. 裁决落点（2026-11-05）

- **A（接受）**：mock 保留旧 19 轴四件式基线；报告明确区分两链证明对象（§0 表下注）。
- **B（限定过渡）**：当前两套固定配方为过渡形态；本批资产冻结（arms/arm_lift）。三重失败防线 = RM 拒启（导出<声明）/ URDF 能力约束（导出无法超过声明）/ launch 权限校验+反向校验，是兜底，**未消除权限双源**（profile yaml ↔ xacro 按配方名条件）。后续支持更多或任意修改 profile 前：由 recipe_assembly 允许集生成 URDF 声明，移除按配方名推断权限的逻辑（状态表已登记 owner_batch=D2-P1 尾项）。
- **C（不提前做完整框架）**：通用 idle_policy 留 D3；本批只记录真实 kStop 行为（离线测试 §2.5）；实机前确认项入账（§2.5 分层事实）。

## 5. 已知边界

- `right_rear_wheel_joint` 未在 ros2_control 声明（模型存在，绑定待核）——保持 O1 记账。
- effort 物理单位与定标待证；字段支持掩码/clock_domain/sample_id 随 D3 实际消费者补齐。
- 显式 js_controllers 覆盖在 udp_board 下过权限校验、kinematic 直通——显式未知实例名仍交 spawner 报错（行为不变）。
- EEB 断流静默/恢复续发已验收，本批未重验。
