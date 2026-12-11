# robot_control 配置 schema v1.1（D0-4，D0-R1 修订版）

> 文档整理说明（2026-11-05）：本文定义目标语义，不是全量开工清单。实际状态查[状态表](../plans/robot_control_execution_status.yaml)，本批步骤查[双终端执行单](../plans/d3_two_terminal_parallel_plan.md)。

2026-11-05用户配置简化及多机型补充：部署只选择robot及parts的motion，通用躯干部位为torso；MOS内部body_lift组由机型资产映射，第二机型3自由度按实际模型展开。有效关节、接口及控制器由同一装配生成，不要求使用者另填dof/关节序或重复维护profile。详见[多自由度躯干设计](../design/torso_multidof_design.md)；下文为内部资产归属和旧schema样例，不作为额外用户必填配置，也不表示简化入口已实现。

日期：2026-11-04。修订级别：**D0-R2 收口勘误版**（含 [d0_r2 验收单](../history/plans/d0_r2_acceptance_and_d1_scope_2026-11-04.md) §2 勘误）。修订：D0-R1（R09 关闭；对照见 [d0_r1_revision_notes](../history/reviews/d0_r1_revision_notes.md)）。状态：**当前配置实施规范；样例不代表全部schema功能已实现**（解析通过≠引用/语义已验）。样例为**片段**（完整设备表见 §7 附录），非完整 MOS 配置。

## 1. 文件族与归属（R09-5 修订：PCL 归硬件资产）

| 文件族 | 家 | 维护者 | 内容 | 不含 |
|---|---|---|---|---|
| `topology.yaml` | 机型资产包 | 机型维护者 | 总线/设备/关节/传动+物理值 | profile、部署值 |
| `hardware_params.yaml`（HAL 资产承接） | 机型资产包（来源=原 mos_hal 配置） | 硬件/机型维护者 | 槽位绑定真值、direction、**PCL 参数（k_p/k_d/limit_tor/k_i/limit_vel）**、模式字、ADRC 等**设备/模式参数** | 算法规划约束（归算法仓） |
| `algorithm_*.yaml` | 原维护仓（原样） | 算法维护者 | 规划/碰撞/WBC 任务权重（PCL **不在**此——旧稿误归，已改） | 设备参数 |
| `profile_*.yaml` | 控制仓 | robot_control | 允许集/依赖/idle 策略引用 | 物理参数 |
| `deploy.yaml` | bringup | 部署 | 引用图+白名单覆盖 | 物理参数 |
| `policy_lut` | 原语义承接 | 产品/维护者 | 27 维故障 LUT | 与 profile 互覆 |

**权威来源纪律**（每物理参数一处）：direction/PCL/模式字=hardware_params；轮径=机型模型资产；算法速度约束=算法仓；teleop 比例=SDK 仓。他处出现同值只作校验对照。

## 2. 资产引用语法（R09-1/R09-2 定义）

```yaml
# 引用语法示例 (真实可解析; 语法定义见块后文字):
devices:
  left_shoulder_drive:
    params:
      direction: {ref: "file:hw#socket.bus1.direction[0]"}
      pcl_k_p:   {ref: "file:hw#socket.bus1.PCL.k_p[0]"}
  body_lift_drive:
    params:
      direction: {ref: "file:hw#socket.bus4.direction[8]", evidence: pending_f0}
```

语法：ref 值 = `file:<file_id>#<yaml.path>[key 或 index]`（字符串，无 `${}` 包裹——花括号是 YAML flow map）；`file_id` ∈ deploy.assets（hw/model/deploy/arm_alg/sdk/teleop/collision…，**deploy 自身也登记为 file_id `deploy`**——v1.1 的 `${deploy:deploy#…}` 前缀不一致已并入本语法）。解析：装配器加载 file_id → 按 YAML 路径取值 → 类型/范围校验 → 实际值进 digest；不可解析（文件缺/键缺/类型不符）= **装配拒绝**（production 与 mock 同拒——引用闭合不分模式）。deploy 注入键（endpoint 等白名单）在 topology 侧写 `from_deploy: <白名单键名>`，装配器从 deploy.overrides 直取（不经 `${}` 反向引用）。`deploy.mode` **必填**（production|mock），缺失 = 拒启（fail-closed，不落入宽松模式）。

原 HAL 键（实测，@1ed512a `config/mos_p20.yaml`）：`socket.bus1..bus4.{joint_name,direction,enable,PCL.{k_p,k_d,limit_vel,limit_tor,k_i},ADRC.*}`——绑定一律指向这些真实键，不发明中间变量。

## 3. topology.yaml 片段（MOS；YAML 已验证）

```yaml
schema: topology/1
machine: mos_p20

buses:
  motor_board:
    backend: udp_board
    endpoint: {from_deploy: motor_board_endpoint}
    rate_hz: 500
    rate_hz_evidence: deployment_choice   # 原 HAL=1000 (分列, 不冒充基线)
    frame_protocol: mos_board

devices:
  left_shoulder_drive:
    bus: motor_board
    address: {channel: 0, slot: 0}
    protocol_profile: mos_arm_pcl
    state_machine: mos_arm
    params:
      direction: {ref: "file:hw#socket.bus1.direction[0]"}
      pcl_k_p:   {ref: "file:hw#socket.bus1.PCL.k_p[0]"}
      pcl_k_d:   {ref: "file:hw#socket.bus1.PCL.k_d[0]"}
      pcl_limit_vel: {ref: "file:hw#socket.bus1.PCL.limit_vel[0]"}
  body_lift_drive:
    bus: motor_board
    address: {channel: 3, slot: 8}
    protocol_profile: mos_chassis
    state_machine: mos_chassis
    params:
      direction: {ref: "file:hw#socket.bus4.direction[8]", evidence: pending_f0}
      # evidence: pending = 生产装配拒绝 (§6); mock 装配允许

joints:
  left_shoulder_pitch_joint:
    type: revolute
    device: left_shoulder_drive
    transmission:
      domain: device_to_joint
      # R09-3: direction 单点归属 —— raw↔device (协议层) 不乘 direction (迁移后
      # SlotConv.direction 退役≡1); 方向只在此乘一次。逐族表达式见 §5 表。
      gear_ratio: 1.0
      offset_rad: 0.0
    state_interfaces: [position, velocity, effort]
    command_interfaces: [position]
  body_joint:
    type: prismatic
    device: body_lift_drive
    transmission:
      domain: device_to_joint
      tx_position_map: device_direction_applied   # S6: lift TX 在协议层乘 direction (见 §5 表)
      rx_position_map: fixed_frame_formula         # lift RX 固定帧公式, 不含 direction (原式非对称)
      offset_m: {value: 0.0, evidence: pending_f0}
    state_interfaces: [position, velocity, effort]
    command_interfaces: [position]
    units: {position: m, velocity: m/s, effort: N_or_unsupported}
    # effort: 若仅电机力矩可得 → 装配声明 effort unsupported (禁 Nm 伪装 N)

groups:                          # R09-2 补: 组定义 (profile 引用)
  left_arm:  {joints: [left_shoulder_pitch_joint, left_shoulder_roll_joint,
                       left_shoulder_yaw_joint, left_elbow_pitch_joint,
                       left_wrist_yaw_joint, left_wrist_roll_joint, left_wrist_pitch_joint]}
  right_arm: {joints: [right_shoulder_pitch_joint, right_shoulder_roll_joint,
                       right_shoulder_yaw_joint, right_elbow_pitch_joint,
                       right_wrist_yaw_joint, right_wrist_roll_joint, right_wrist_pitch_joint]}
  body_lift: {joints: [body_joint]}

installed_inventory:             # R09-2 补: 已安装库存 (缺项拒启的对照源)
  right_rear_wheel_joint: {expected: installed, binding: pending_d2}  # 已记录缺项, D2 补
  slot9_chassis: {expected: reserved}   # kUnused 唯一合法来源: 显式 reserved
```

## 4. profile / deploy 片段（YAML 已验证）

```yaml
# profile_arm_lift.yaml
schema: profile/1
profile: arm_lift
motion_allow: {groups: [left_arm, right_arm, body_lift]}
idle_policy:
  head:     {policy: measured_anchor_hold, evidence: sim_only}   # 生产需设备确认
  grippers: {policy: measured_anchor_hold, evidence: sim_only}
  wheels:   {policy: unconfirmed}       # R09-4: 无板侧证据——生产装配拒绝, 仅 mock 允许
observation_allow: all_installed
dependencies:
  arms: [body_joint, head_yaw_joint, head_pitch_joint]
```

```yaml
# deploy.yaml
schema: deploy/1
mode: production               # 必填 production|mock; 缺失=拒启 (fail-closed)
robot: mos_p20
profile: arm_lift
control_ns: ""
cm_node: /controller_manager
assets:                          # 引用图 (绝对路径, 工作目录无关)
  model:   /opt/lumos/config/arm_controller/mos_p20_calibrated.urdf
  hw:      /opt/lumos/config/mos_hal/mos_p20.yaml
  deploy:  /opt/lumos/config/robot_control/deploy.yaml
  arm_alg: /opt/lumos/config/arm_controller/mos_p20.yaml
  collision: /opt/lumos/config/arm_controller/mos_p20_collision.yaml
  sdk:     /opt/lumos/config/mos_sdk/mos_p20.yaml
  teleop:  /opt/lumos/config/mos_sdk/teleop/mos_p20.yaml
overrides:
  motor_board_endpoint: "192.168.1.100:10086:9090"
```

白名单（overrides 仅许）：endpoint/rate_hz/cpu/CM 地址/实例组合/profile 名。白名单外字段 → 拒启并列出。

## 5. 逐族转换表达式表（R09-3：换算单点归属）

| 族 | 协议层（raw↔device） | 传动层（device↔joint） | 迁移动作 |
|---|---|---|---|
| 臂 TX | `int16(pos/0.0004×2×**T**)>>1`（**T**=transmission direction，**迁移后协议层取 1**） | `joint→device: q_dev = q_joint × dir`（dir 此层唯一来源） | SlotConv.direction 退≡1；HAL 对拍改按 joint 空间复合（device 公式 × dir 与 HAL 原式逐值等价——对拍用例逐族重生成） |
| 臂 RX | `pos = cur_pos×0.0004` | `q_joint = q_dev × dir` | 同上 |
| 轮/舵 TX/RX | raw↔device 公式（含 rx_extra_sign——**硬件接线反号，属协议层**，非方向语义） | `× dir`（gear/减速在轮侧由协议常数承载的保持原位并注明） | rx_extra_sign 留协议层（接线事实）；语义方向移传动层 |
| lift **TX** | `int16(p/0.00004×2×dir)>>1`——**dir 在协议层 TX 乘一次**（S6 修正：lift 方向不迁传动层；RX 非对称是原式事实，不强迫两向对称） | **identity 且显式可解析字段** `tx_position_map: device_direction_applied`（非注释抵消） | 对拍：dir=±1 各生成 TX 字节，与原式逐字节一致 |
| lift **RX** | `pos = cur_pos×10/1000/65536×(−1)+0.5`（固定帧公式，**无 dir**；tor=cur_tor×dir） | identity（`rx_position_map: fixed_frame_formula`） | RX 非互逆为文档化事实——不以 FakeBoard 回环接近目标作等价判据 |
| PCL 增益/limit_vel | 定标 /0.5、/0.05（协议层；**limit_vel 符号随 dir**——release@1ed512a :462 原式含 direction） | 不涉及 | 值来自 hardware_params 引用；对拍含符号 |
| 轮/舵速度·力矩 | 轮速公式含 1875/60 换算与 rx_extra_sign（RX 侧）；torque=cur_tor×dir×(rx_extra_sign 槽0/3) | ×dir（语义方向） | 位置/速度/力矩逐字段对拍（TX 字节 + RX 独立结果） |

复合验收：对拍 = joint 空间闭环（q_joint→TX→(HAL 参考或 FakeBoard)→RX→q_joint'）与 HAL 原链（含其 direction）逐值一致；仅声明"各一次"不算数。

## 6. 证据标注与生产缺值拒启（R09-4）

- 安全相关值必须携带证据标注：`evidence: measured | asset | sim_only | pending_f0 | unconfirmed`。
- **生产装配**（deploy.mode=production）：任何 `sim_only/pending_f0/unconfirmed` 出现在 idle_policy/feedback_timeout/direction/offset/PCL 参数 → **拒启**（列出全部缺证据项）；`mock` 装配放行但 digest 标记 `mode:mock`，不得上机。
- `feedback_timeout_s`：样例不写数值默认（旧稿 0.5 已删）；按设备类在 hardware_params 给 `evidence: measured` 值，无证据即缺项。

## 7. 附录：MOS 完整设备表（片段的补全引用）

26 关节全表 = `mobile_manipulators/mos_p20/urdf/mos_p20.urdf.xacro` 现役 slot 表（A 批落地）+ 本 §3 devices 模式逐条展开；右后轮 `binding: pending_d2`（D2 补状态节点，motion 关闭）。两样例均为**片段**，完整装配以 installed_inventory 对照逐节点闭合。

**第二总线离线 fixture（canfd；S6 补回真实数据块——非引用 v1.0）**：

```yaml
schema: topology/1
machine: stationlite_fixture   # 离线 fixture: 仿真资产现状, 不证明真实 CANFD/DM 链路
buses:
  can0:
    backend: canfd
    endpoint: {from_deploy: can0_interface}
    rate_hz: 500
    frame_protocol: dm_can
devices:
  left_joint1_drive:
    bus: can0
    address: {can_send_id: 1, can_recv_id: 257}
    protocol_profile: dm4340
    state_machine: dm4340
    params:
      ratio: {value: 32.0, evidence: asset}
joints:
  left_joint1:
    type: revolute
    device: left_joint1_drive
    transmission:
      domain: device_to_joint
      gear_ratio: 1.0
      direction: {value: 1.0, evidence: asset}   # fixture 自含值 (无外部 hw 资产)
    state_interfaces: [position, velocity, effort]
    command_interfaces: [position]
```
（CAN ID 唯一性/跨方向撞车校验住 canfd 后端——现役 NodeSpec 词汇；本块为 schema 表达样例。）

## 8. config_digest 规范（R09-6 修订）

```
digest = sha256( canonical(
  topology 解析结果 + **逐设备 params 解析后的实际值** (含 direction/PCL 数值)
  + profile 生效集/依赖/idle 证据标注
  + deploy 引用的**全部资产文件摘要**: model/collision/hw/arm_alg/sdk/teleop
  + 生效 overrides 实际值
  + 校准资产 (calibrated.urdf) 摘要
  + schema 版 + 各后端版本 + evidence 表 ))
```

规范化：键排序、路径**解析后绝对路径**（工作目录无关——同部署换 cwd 得同 digest）、数值标准进制。运行期 LUT 更新不入 digest（policy_revision 另轴）。

## 9. 迁移期共存（修订）

URDF 逐关节 slot param → D2 迁 topology+hardware_params（URDF 只留接口声明）；MasterConfig board_* → D2 随 R7 迁后端配置段；`/opt/lumost` 笔误已修（§4 deploy 例）。

## 10. 待定项

PCL 资产实际键值（F0）；lift direction/offset（F0/D6）；feedback_timeout 设备类值（F0）；policy_lut 资产化格式（D4）。
