# MOS S0 只读探测报告

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-03。执行：GLM（只读探测，未切分支/未联网/未重建/未启停服务/未连接实机）。
任务依据：[mos_s0_glm_probe_instructions.md](mos_s0_glm_probe_instructions.md)；方案背景见 [mos_fusion_review_2026-11-03.md](../discussions/mos_fusion_review_2026-11-03.md)。

**2026-11-04路线勘误**：本报告“teleop_app生产活跃”表述缺少运行态证据，应改为“保留的旧实现”。用户新补充与后续依赖/历史复核确认本批按SDK_V2内部teleop模块复用，两个旧teleop仓不迁移，不再列二选一为实现阻塞；下文保留原探测快照，最新结论见[遥操作路线专项复核](mos_teleop_route_probe_2026-11-04.md)。

## 1. 环境与访问范围

| 范围 | 状态 |
|---|---|
| **开发机**（本机，x86_64，Ubuntu 22.04.5，ROS 2 Humble，无 `/opt/lumos`） | ✓ 已探测 |
| **机器人安装产物**（dpkg/pkg-config/.so/Build ID） | ✗ **未探测**——开发机无任何 lumos/mos 安装包（`dpkg-query` 仅命中 ros-humble-*demo 包，与 MOS 无关）；实机不可达 |
| **机器人运行实例**（/proc maps/服务定义） | ✗ **未探测**——实机不可达 |

结论：本报告的"版本配套判断"全部来自**源码与本地构建产物**；一切实机安装/运行态事实标"待实机验证"。开发机 `~/.mos-compat-deps/` 下的自建产物是**开发组合环境**，不代表实机库。

## 2. 版本矩阵（源码层全部核实；安装/运行层未探测）

复验命令：`git -C <仓> branch --show-current && git -C <仓> rev-parse --short HEAD && git -C <仓> status --short | wc -l`

### 2.1 开发工作区（融合侧）

| 仓 | branch / SHA | dirty | 说明 |
|---|---|---|---|
| UniStackBot | StationPro / 620fc82 | 37 文件（untracked 6） | 全部融合改动未提交（WBC/chassis 接缝、mos_log 统一日志、契约头等） |
| arm_controller | unistackbot / **20eba4e** | 3 文件 | 本地适配补丁：CMake 前缀(±4 行)、wbc_solver 模型缩减一般化(+54/-13)、getCartesianControlFrames getter——**算法零改动** |
| chassis_controller | unistackbot / f4c29ed | 1 文件 | CMake 前缀 patch（-10/+6） |
| mos_log | main / a08f1a9 | 1 文件 | CMake 前缀 patch（1 行） |
| remote_hal | main / 83584f8 | 0 | 干净 clone |

### 2.2 参考 MOS 工作区（/home/work/project/git_project/mos）

| 仓 | branch / SHA | 最后提交时间 | 备注 |
|---|---|---|---|
| arm_controller | **zcl/mos-p21-release / 20eba4e** | 2026-09-14 | 与我们 fork 基点同 SHA |
| ↑ 候选分支 origin/zcl/**plan-status-feedback** / a246228 | 2026-10-21 | 与 p21-release **非祖先关系**（分叉演进） |
| ↑ 候选分支 origin/zcl/**soft-stop** / 1a98a94 | 2026-09-03 | 软急停+头限位+FK 解耦（早于 p21-release） |
| mos_sdk | **SDK_V2 / c54fc11** | 2026-10-16 | **= main 的严格超集**（main+110 commits，非分叉；main 停在 2026-06-03）；另有 origin/zcl/plan-status-feedback（09-20）与 origin/liujie/wrench（10-21 雅可比透传）未并入 |
| mos_hal2.0 | feature/single-motor-control / 67a0a0c | 2026-06-26 | **落后 main（757293b, 2026-09-03）75 提交**——main 含 0x51/手协议/queryCurrentState/真名 p20 yaml；checkout 已过时（§4） |
| chassis_controller | zcl/mos-p21-release / f4c29ed | — | 与我们 fork 基点同 SHA |
| teleop_app | **feature/dexterous-hand-teleop / 82b0e7e** | 2026-08-19 | = main 严格后代（main+29，main 停在 2026-04-22）；生产活跃分支 |
| teleop_controller | main / 741a02e | — | 一代线（teleop_app 消费它的 legacy WBC） |
| mos_log / remote_hal / gripper_controller / mos_urdf / mos_sensor2.0 / mos_slam / mos_vlm / mos_auto_stream_service | 全部 main，dirty=0 | — | remote_hal main 停 2026-06-02，但 origin/qiuyi/develop（09-28）/feat/webtransport-quic（09-23）未并——**出货分支待外问** |

**版本号体系**：全 workspace 无 CHANGELOG；deb 版本=时间戳+git hash（脏树 "dirty"）；`mos_sdk`/`teleop_app`/`arm_controller`/`chassis_controller`/`mos_hal2.0` 无 git tag。**无版本查询 API**（`mos_sdk.h:129` getVersion 注释待实现）。

### 2.3 版本配套核心发现：**SDK_V2 ↔ arm_controller 两代分叉，实机配套未定**

证据链（复验命令见指令 §2）：

1. `mos_sdk@SDK_V2` 的 `include/mos_sdk/types.h:13` `#include "arm_controller/plan_status.h"`，`:21` `using core::PlanReceipt`，`:133` `PlanStatus plan_status`——SDK_V2 **编译期依赖** plan_status 线的 arm_controller。
2. 我们重宿主所基的 `zcl/mos-p21-release / 20eba4e`（2026-09-14）**没有 plan_status.h**（`git ls-tree -r HEAD -- include/ | grep plan_status` = 空）——指令预判核实为真。
3. `origin/zcl/plan-status-feedback / a246228`（2026-10-21，**比 p21-release 新 5 周**）有全套接口：
   - 规划回执：`setPlanningJoint/setPlanningCartesian(..., PlanReceipt*)`、`getPlanStatus()`
   - **带序列号的软停**：`commandSoftStop(SoftStopCommand, uint64_t expected_sequence)` + `getSoftStopState()` + `SoftStopState/SoftStopCommand` 枚举
   - **碰撞引擎**：`collision_constraints.{h,cpp}`（+743 行，`lastJointCollisionRejected/collisionActive`）
   - **腰位进 WBC**：`setWaistState(position_m, velocity_mps)`——升降体参与 WBC 约束（我们当前重宿主把 body_joint 锁在 neutral，行为面分叉点）
   - 头状态同步 `setHeadState(...)`、手雅可比导出 `getHandJacobians(...)`
4. 接口差异总量：`git diff --stat HEAD origin/zcl/plan-status-feedback -- include src` = **10 文件 +1482/-194**（arm_controller.cpp ±417、wbc_solver.cpp +355、collision +743/54、planning_controller 19）。

**配套判断**：SDK_V2（10-16）与 plan-status-feedback（10-21）同属 10 月开发窗口，p21-release（09-14）是上一代。**若实机确用 SDK_V2，则实机 arm_controller 必是 plan-status 线**（否则编译不过）——但实机具体装哪个 SHA、是否再带本地补丁，**待实机 dpkg/.so Build ID 验证**。这不是"补一个头文件"能弥合的差距（指令预判正确）：两代 WBC 数学本身不同（碰撞/腰位/头同步）。

**对融合方案的直接影响**：当前重宿主（p21-release 线）与 SDK_V2 语义参考之间存在**两代差**。S1 前必须裁决：重宿主基线换成 plan-status-feedback 线（含碰撞引擎+腰位），还是 p21-release 线+缺口显式登记。此裁决影响 WBC 适配层（setWaistState 对接 body_joint、碰撞开关）与 S2 规划回执语义。

### 2.4 SDK_V2 其他依赖面

`src/mos_sdk.cpp` include：`arm_controller/{types.h, arm_controller.h}` + SoftStop 族符号在 `mos_sdk.cpp` 消费（`grep -l SoftStop` 命中）——即 SDK_V2 对 arm_controller 的耦合不止 plan_status.h 一个头。

## 3. 缺口矩阵

| 缺口 | 状态 | 依据 | 处置建议（供讨论，不实施） |
|---|---|---|---|
| arm_controller **plan-status 线源码** | ✓ 仓内有分支（a246228），未接入 | §2.3 | **必须项**：S1 前裁决换基/登记两代差（SDK_V2 编译期依赖它） |
| mos_hal2.0 **main 线**（checkout 落后 75 提交） | ✓ 仓内有（757293b），未取用 | §4 | **必须项**：对拍基线换 main（含 0x51/手协议/真名 p20 yaml） |
| 实机安装版本（dpkg/Build ID/加载路径） | ✗ 未探测 | §1 | S0 收口项：实机一轮只读探测 |
| 实机 HAL yaml（槽位绑定真源） | ✗ 不在仓（仅 example 占位名） | §5.2 | **必须项**：产品映射配置的前置 |
| `*_calibrated.urdf` 实例 | ✗ 通道存在、文件不在仓 | §5.2 | 待实机取证 |
| 原 `mos_sdk_msgs` 包身份 | 已吸收进 unistackbot_interface，**包名/类型名已变** | §6.1 | 按"对上接口一致"裁决保留原名——组织方式待讨论 |
| SDK 公共 C++/Python 门面 | 未建（批次 4）；**SDK 线是否实机在用本身待验**（§6.2 teleop_app 线绕开 SDK） | §6.2 | S2 前先实机定线 |
| teleop_controller legacy WBC | 生产可能消费方（teleop_app 线）；既有裁决不迁 | §6.2 | 对照保留，不接入 |
| SDK teleop 三文件 | 仓内有（src/teleop 5 文件 1073 行） | §6.1 | S2 后抽取 |
| 固件版本标识 | ✗ **协议层完全没有**（无字段无查询命令） | §4.4 | 待电控组 |
| VR 头显端 App | ✗ 不在生态仓内（仅浏览器网页） | §6.3 | 待外问；S3 是否纳入待定 |

## 4. 协议与固件事实（源码层全量核实）

**先说改判性发现：mos_hal2.0 当前 checkout（feature/single-motor-control，2026-06-26）落后 main（757293b，2026-09-03）75 个提交**——main 含 ADRC 状态值改 0x51、灵巧手协议（HandControl 80B id=0x12 / HandResponse 260B 含 5 路触觉）、queryCurrentState、**真关节名的 p20 机型 yaml**（bus4 9 槽真名含 body_joint，ADRC k_p/k_d=4000/1500）。若对拍目标是最新 p20 板固件，**基线应取 main**——与 arm_controller 的两代差同性质，需产品侧确认目标板固件代次。

### 4.1 帧清单（protocol.h，`#pragma pack(1)`）

| 帧 | 大小 | 要点 |
|---|---|---|
| Control | **278** | ts + id=0x02 + bus[3]×65 + bus_chassis(81)；底盘电机 m 字节偏移 198+m×8 |
| Response | **474** | ts + id + bus[3]×96 + bus_chassis(184，偏移 290) |
| AdrcConfg / PCLConfg | 278 | **与 Control 同长同 id，只能靠 bus ctrl_word 区分**（0x70/0x72） |
| _MotorCmd | 8 | 位偏 enable@0(1)/kd_ki@1(10)/kp@11(11)/tar_tor@22(12s)/tar_vel@34(15s)/tar_pos@49(15s) |
| _MotorState | 9 | 位域小端（res@8..11/heart_beat@12/enable@13/error@8/temp@8/tor@12/vel@15/pos@15）——**fake_arm_single.py 的位偏是权威**（protocol.h 注释少写 1 位前导） |
| _MotorState_chassis | 16 | 满位宽非位域（vel/pos int32, tor int16, status uint16, **error uint32 位语义无文档**） |
| Query | 2 | **定义了但从未发送**（零化 Control 帧当 Query 是实际技巧；feature 用 id=0x02、main 用 0x00——板端是否校验 id 待真机） |
| main 追加 | — | HandControl 80B(id=0x12, 6 指 4 参)/HandResponse 260B(5 路触觉) |

### 4.2 状态/错误位

- 臂/头 `status`：0x00 查询 / 0x01 复位 / 0x03 PD·MIT / 0x04 PCL / 0x05 ADRC（**main 改 0x51**）/ 0x06 速度PI / 0x08 PP / 0x70·0x72 参数回显 / 0x7A 群控（仅 feature）/ **0x7E 灾难性故障**。
- 臂/头 `error`（值非掩码）：0 保留 / 1 模式无效 / 2 过压 / 4 欠压 / 8 过速 / 16 过温 / 32 过流 / **255 掉线**（capture.txt 实证掉线电机整字段 0xFF）。HAL 侧另一套连续编号 1..7（含 7=未标定）**口径不一致**——对拍以协议侧为准，板端确认待外问。
- **急停位：协议/代码中不存在**。最接近 0x7E；HAL 的"请关闭紧急停止"只是模式校验失败后的 exit。**⚠️ ODE:174「板上 ctl_status 急停位（已实证存在）」在本仓无任何佐证——高优先级勘误候选**（急停真源要么在驱动器层 bsp_mot_cia402.c 的报警位表，要么需电控组确认）。
- 驱动器层位表（debug/bsp_mot_cia402.c，电控组固件参考）：ERR1 bit4 高温/bit5 过压/bit6 欠压/bit7 过流/bit13 电机高温；ERR2 bit0 电流传感器/bit1 看门狗/**bit2 CAN 断联**；心跳 100ms（0x23 写入）。与 UDP 层 error 是两层。

### 4.3 编解码系数（字节对拍核心；编码≠解码不对称）

- 编码（socket_node.cpp:395-462）：底盘丝杆(槽8) `pos/0.00004`、`vel/0.0001`；底盘轮(槽0-7) `pos/0.0002`、`vel/0.003`；ADRC `pos/0.0004`、`vel/0.001`；MIT 加 `tor/0.2×16>>4` + kp/kd 原值；PCL `kp=PCL.k_p/0.5`、`kd_ki=PCL.k_d/0.05`；PP `pos×65536>>1`。**所有 `×2…>>1` 是 15/12 位定点摆放，非冗余，必须复现**。
- 解码（:468-549）：臂/头 `×0.0004/0.001/0.2`，temp=raw−55（capture 实证）；底盘牵引 `/65536/10` 减速比 **10 硬编码** + 额定转速换算 + **槽 0/3 整体取反**；转向 `/65536/9`；丝杆 `×10/1000/65536×(−1)+0.5m` 零位偏置。
- 方向：yaml `direction[]` ±1 乘进所有编解码；**减速比/零位/限位全部硬编码 C++，yaml 无键**。
- Jointstate 输出序 = unordered_map 遍历序**不稳定**（上游必须按名索引——与我们 JSB name 序契约的动机一致）。

### 4.4 时序与端口

控制周期 = 1e9/frequency_hz（正式 1000Hz/回环 200Hz）· UDP 端口 10086（bind_port 缺省=dest_port）· **收包超时 500ms 偏大（debug/rtt_test.md 自述须真机实测后缩）** · `recv_timeout` µs→ms 截断丢亚毫秒 · 单电机验证重试 ≤10 · 配置前整体查询 ×3 · **底盘无 HAL 层分频（分频在 SDK 层——§5.1 的 50Hz 槽）** · `UDP_DLY_TIME` 数值不在仓（固件头文件）待外问 · **协议无任何版本字段/查询命令**（HAL deb 版本=时间戳+hash 只标识库不标识板端固件）。

### 4.5 golden 资产（对拍基准清单）

1. `example_run_frames.md`（成文 golden）：帧偏移表 + 下发原始计数 + 单电机两步配置实录 + 群控帧实录。**未覆盖：SpeedPI/PP 实发帧、0x7E、Query、手帧**。
2. `capture.txt`：**唯一真板抓包**（Wireshark 实录，474B Response，真板回显 id=0x02，掉线电机全 0xFF，temp 编码实证）。
3. 假板三件：fake_motor.py（底盘回环）/fake_arm_single.py（**位偏权威参考**）/frame_monitor.py——**假板回包 id 硬编码 0x01 与真板 0x02 不一致；frame_monitor 期望 262B 旧布局**——对拍以 protocol.h+capture.txt 为准，假板仅链路验证。
4. test_loopback yaml 有一个双逗号语法坏值（复用前须修）。

### 4.6 HAL 配置键面（config yaml）

顶层 `frequency_hz/bind_cpu/socket.{enable,dest_ip,dest_port,bind_port}`；每 bus `joint_name[]`（**长度即槽位数**）/`enable[]`（门控+下发位，enable=0 仍占槽发送全 0——10 槽定长布局须保留）/`direction[]`/增益节 `ADRC{b0,w_eso,limit_cur,tar_acc,k_p,k_d}` `MIT{k_p,k_d}` `PCL{k_p,k_d,k_i,limit_tor,limit_vel}`；**SpeedPI/PP 节代码会读但 example.yaml 没写**（键名待外问）；bus4 无增益节。**正式机型 HAL yaml 不在仓**（main 有真名 p20 yaml；实机 /opt/lumos/config/mos_hal/ 真源待取）。

## 5. 有效映射与时钟表（已验证值；实机值待验）

### 5.1 时钟表（SDK_V2 `config/mos_p20.yaml`，源码证据——实机是否同配置待验）

| 量 | 值 | 证据 |
|---|---|---|
| 主控环 | **500 Hz**（CONTROL_FREQUENCY_HZ; DT_NS_=1e9/Hz, sleep_until 节拍） | mos_sdk/src/mos_sdk.cpp:1074-1075, 507 |
| 底盘分频槽 | **50 Hz**（CHASSIS_CONTROL_FREQUENCY_HZ; `counter % DT == 0` 分频） | 同上 :621, :1078 |
| 夹爪分频槽 | 50 Hz（GRIPPER_CONTROL_FREQUENCY_HZ） | config/mos_p20.yaml:4 |
| 底盘命令超时 | **500 ms**（CHASSIS_CONTROL_TIMEOUT_MS）——与我们 BVC cmd_timeout 默认 0.5s 一致 | 同上 :7 |
| WBC 内部步长 | 500 Hz（arm_controller/config/mos_p20.yaml frequency_hz: 500）——**与我们 WB worker 200Hz (dt_s 0.005) 不一致**（方案 D 项核实为真） | 既有对账 |
| 臂控制模式 | **PCL**（ARM_CONTROL_MODE: PCL；ADRC/PCL/MIT 三选） | config/mos_p20.yaml:8 |
| 绑核 | bind_cpu: 6 | 同上 :1 |

### 5.2 关节→板槽映射（源码层全部核实；实机 HAL yaml 未取得）

**绑定机制**：唯一的「关节名→(bus,槽)」绑定点在 HAL——`mos_hal2.0/src/socket_node.cpp:31-56` 解析 `socket.bus1..bus4.joint_name` 数组建 `joint_index_[name]={bus,motor_index}` 映射，**指令/反馈全按名路由**（名字不在 yaml 的指令被静默丢弃）。上层（mos_sdk/teleop_app）只按名整包下发，槽位由 HAL 决定。

**槽位布局**（example.yaml + socket_node.cpp 硬编码语义）：

| bus | 槽数 | 内容 | 语义硬编码 (socket_node.cpp) |
|---|---|---|---|
| bus1 | 8 | 左臂 7 + left_gripper(槽7) | 0.0004 rad/LSB, 0.001 rad/s, 0.2 Nm/LSB |
| bus2 | 8 | 右臂 7 + right_gripper(槽7) | 同上 |
| bus3 | 8 | head×2 + res 占位 | 「头部 bus 仅前 2 电机参与」:218-226 |
| bus4 | 10 | 槽1-4 牵引(rad/s) / 5-8 转向(rad, ±3π/4) / **槽9 丝杆升降直线电机(位置 m, ±0.5m, 量纲 ×0.00004/×0.0001)** / 10 预留 | 驱动 /65536×10、转向 /65536×9.0、升降读数 ×10/1000/65536×(−1)+0.5m 零点偏置；**驱动槽 0/3 读数硬编码反号**(:496-500) |

**软件侧两套 canonical 关节序并存（互不相同——融合必须裁决继承哪套）**：

| 表 | 维度 | 序 | 位置 |
|---|---|---|---|
| mos_sdk `g_joint_name` (MOS2) | **27** | [0-13] 左右臂 → **[14] body_joint** → [15-22] 底盘(L_F steer/wheel, L_R, R_F, R_R) → **[23,24] head_yaw/pitch** → [25,26] 夹爪 | mos_sdk.cpp:71-87 |
| mos_sdk `g_joint_name` (MOS1) | 19 | [14] body → [15,16] 双轮 → [17,18] 夹爪（**[17]/[18] 在两代是不同关节**） | mos_sdk.cpp:55-69 |
| arm_controller `kArmJointNames` | 14 | 与 27 维表 [0..13] 完全同序 | arm_controller.cpp:39-44 |
| teleop_app `wbcJointNames()` | **19** | 左轮,右轮,**body[2]**,左臂7,左夹爪[10],右臂7,右夹爪[18]（**不含 head**） | mos_p20_wbc.cpp:206-218 |
| 电机抑制策略表 | 27 | 与 g_joint_name MOS2 同序，**唯一把分段语义写成可读代码处**（<14 臂/==14 腰/<23 底盘/<25 头/其余夹爪） | motor_inhibit_policy.cpp:9-90 |

**魔法下标全集**（mos_sdk.cpp，27 维表上的消费点）：腰 `[14]`（waist 读 :527/:1409、写 :587、急停保持 :948、init :1194 带 `// hard coding` 自注释）；底盘舵角读写 `[19]/[15]/[17]/[21]`=FR/FL/RL/RR、轮速 `[20]/[16]/[18]/[22]`（:630-651）；头 `[23]/[24]`（:562-567, :1197）；夹爪 MOS2 `[25]/[26]`（:665-680, :960-971）。teleop_app 侧：`kNoGravityIdx={0,1,2,10,18}`（轮+腰+夹爪不加重力前馈 :411）、腰 init `[2]=0.49`（:395）、夹爪比例槽 `[10]/[18]`（:599）。

**底盘槽序契约**：teleop_app 断言 HAL bus4 前 4=驱动后 4=转向且必须为 **FR,FL,RL,RR** 序（`loadChassisJointNames` 否则 throw）——与我们 ChassisSolver 契约的轮位序条款一致 ✓。

**标定资产清单（源码层）**：

| 类别 | 内容 | 位置 / 缺口 |
|---|---|---|
| 方向标定 | HAL `direction[]` 每电机 ±1——**仓内唯一关节方向标定**；叠加 bus4 槽 0/3 硬编码反号 = 真实符号表 yaml 单独读不出 | example.yaml:18 等；**实机 yaml 未取得** |
| 减速比/量化 | **全部硬编码在 socket_node.cpp**（无 yaml 键） | :396-526 |
| 零位 | **无任何零位偏置资产**（全仓 calib 只命中 IMU/雷达）；关节零位=编码器零点隐含假设；`*_calibrated.urdf` 加载通道存在（/opt/lumos/config/arm_controller/，mos_sdk.cpp:1157-1159）但**仓内无实例文件** | — |
| TCP offset | **纯运行时 API**（setTcpOffset，默认 Identity），无 yaml；消费 `setCartesianServo: target×offset⁻¹` | mos_sdk.h:55, mos_sdk.cpp:1380 |
| 姿态库/零位表 | teleop_app `init_joint/zero_joint` 19 维（腰 [2]=0.49m）；SDK teleop `init/zero_arm_joint` 14 维 + `zero_safe_height 0.45` | teleop_app/config/mos_p20.yaml:19-24 等 |
| 夹爪 | `gripper_ratio 1.76`（p13/14 为 −1.5 反向）；零位=机械打开位（close_table [0.0,1.76]） | teleop_app config / gripper_controller config |
| 头部限位 | **三处不一致**：arm yaml（yaw ±0.618/pitch −0.624~0.030）vs teleop_app yaml（−0.7~0.6/−0.95~0.0）vs 代码默认（−0.776~0.618/−1.028~0.0）——哪份是标定真值未知 | 待外问 |
| 方向符号 | SDK teleop：`body_axis_sign −1.0`、`chassis vx/vy/wz_sign −1.0`；teleop_app：`head_yaw_sign −1.0` | config/teleop/mos_p20.yaml:24-33 |
| 重力补偿 | `gravity_comp_scale`：p20=0.0、**p15=1.0（实弹）** | teleop_app config |

**机型差异表**：p13/p14=19 关节两轮（配置逐字节相同）；p15/16=19 关节两轮+头 fixed（肘限位左右镜像）；**p20=27 关节**（4舵+4驱+腰+双头+14臂+双夹爪，肘限位不再镜像）；p21≈p20 复刻（arm yaml 仅差 safe_wrist_reach_radius 0.84→0.81 一行，chassis/sdk yaml 逐字节相同；mos_urdf 仓无 p21）。

**关键缺口**：正式机型 HAL yaml **不在仓内**（example.yaml bus3/bus4 是占位名）；运行时真源在实机 `/opt/lumos/config/mos_hal/<ID>.yaml`——「bus3 槽 0/1 绑 head 名、bus4 槽 8 绑 body_joint」目前只能从消费端断言反推。**做产品映射配置前必须拿到实机 HAL yaml。**

## 6. 兼容接口清单（源码层；实机安装/客户端使用情况待验）

### 6.1 SDK_V2 公共面（4 头文件 489 行）

- **C++**：唯一主类 `sdk::MosController`（pimpl）**37 公有方法**——连接 2 / 模式 3 / 臂 12（含 3 个 `PlanReceipt` 重载）/ 腰头 2 / 夹爪+灵巧手 4 / 底盘 2 / 状态+TF 5 / ROS+遥操 5 / 急停 4。**无版本查询**（getVersion 注释待实现）。`Mode{kIdle,kJointServo,kCartesianServo,kJointPlan,kCartesianPlan}`。
- **Python**：pybind 模块 `mos_sdk`（camelCase→snake_case），18KB 绑定源。
- **ROS**：`mos_sdk_ros_interface` 节点 **9 service**（SetControlMode/SetTcpOffset/EmergencyStop/LookupTransform/TransformPose/LookupCurrentTransform/TransformCurrentPose/SetMotorInhibitPolicy/GetMotorInhibitPolicy）；话题面 `mos_sdk_msgs`（7msg/9srv/3action，已吸收进 unistackbot_interface 但**包名/类型名已变**）。
- **机型选择**：环境变量 `MOS_TYPE`（未设则报错）；TCP offset 不进 config。
- **示例生态**（兼容面清单的实体）：cpp/mos2 18 个（编号 1-15 含 plan_feedback + teleop + teleop_trro）、python/mos2 20 个（+16_collision + teleop_collection 数采客户端，带测试）；CMake 只编译 3 个，其余**以源码形态** install 到 /opt/lumos/examples/mos_sdk/。
- **plan_status.h 语义**（S2 词汇）：`PlanError{kNone,kPlanner,kController,kStopped,kSuperseded,kShutdown}`、`PlanStatus{sequence, finished(参考结果), reference_finished, error}`、`PlanReceipt{sequence, shared_future<PlanStatus>}`——**finished=参考结果非实测到位**，"被替代"(kSuperseded) 是一等结果。

### 6.2 客户端双线（不能互相代替）

| 线 | 栈 | 状态 |
|---|---|---|
| **A. SDK 线**：SDK_V2 → arm_controller(plan-status 线) + mos_hal2 + mos_log + chassis_controller + gripper_controller | deb `mos_sdk2`；g_joint_name 27 维 | 用户判断实机用此线——**仓内无安装证据，待实机验证**；仓内消费方只有 examples/bindings/ROS 节点 |
| **B. teleop_app 线**：feature/dexterous-hand-teleop → `mos_p20_wbc.cpp`(690 行, 唯一编译安装) → **teleop_controller 的 legacy WBC**（非 arm_controller！）+ mos_hal + remote_hal + chassis_controller | deb `teleop_app2`，Depends `mos_hal2, teleop_controller2`；19 维关节表 | 生产活跃分支（2026-08-19 vs main 停 2026-04-22）；**完全绕开 mos_sdk 和 arm_controller** |

**两线并存意味着**：实机的 WBC 可能是 teleop_controller 的 legacy 版（~11% 与 arm_controller 版重合），而非我们重宿主的 arm_controller 版——S3 复测前必须实机取证确认跑的是哪条线。

### 6.3 VR 客户端形态

remote_hal 的 VR 端 = **头显浏览器网页**（`config/index.html` 1434 行：wss 38765 姿态上报 + 48889 视频拉流 + WebRTC 信令 + 本地 aframe/hls.js；`server.py` HTTPS 4430 静态服务）。无独立上位机程序仓——**头显端 App 源码位置待外问**（README 指向外部腾讯文档）。remote_hal 出货分支待外问（main 停 06-02，qiuyi/develop 09-28 未并）。

### 6.4 其他

- **mos_vlm 零消费方**（全 workspace grep 只命中自身）；mos_auto_stream_service = 纯 mediamtx 二进制打包无自研代码；无 Web/语音/调度客户端仓。
- **deb 命名漂移冲突点**：mos_hal2.0 当前分支 deb 名 `mos_hal_2_0`，而 teleop_app Depends 写 `mos_hal2`——**两条名字不一致，实机装的是哪条待验**。
- mos_sdk README 提到的 `example_ros` 不存在（文档漂移）。

## 7. 未决问题（影响下一批执行的真实缺失证据）

**实机侧四件套（全部待实机一次只读探测或维护者提供）**：
1. 实机安装包清单（`dpkg -l | grep -E 'mos|teleop'`）——判定 mos_sdk vs mos_sdk2、mos_hal2 vs mos_hal_2_0（deb 名漂移冲突）、teleop_app2 及配套版本。
2. 实机运行实例：跑的是 SDK 线还是 teleop_app 线（§6.2 两线并存，WBC 实现不同）——/proc maps + 服务定义 + /opt/lumos/config 清单。
3. **实机 HAL yaml**（/opt/lumos/config/mos_hal*/<MOS_TYPE>.yaml）——joint_name→槽位绑定真源 + direction[] 符号表；bus4 槽 8 是否绑 body_joint 目前仅反推。
4. **`*_calibrated.urdf` 实例**（加载通道存在但仓内无文件）+ 头部限位三源不一致哪份是真值。

**需产品/方案裁决（不阻塞取证）**：
5. arm_controller 基线两代差（§2.3）：换基 plan-status-feedback 线 vs p21-release 线+登记差异。
6. mos_hal2.0 参考基线换 main（§4：checkout 落后 75 提交，含 0x51/手协议/真名 yaml）。
7. 两套 canonical 关节序（27 维 SDK vs 19 维 teleop_app，§5.2）继承哪套做产品映射——motor_inhibit_policy.cpp 是唯一可读分段范本。

**待外问（电控组/维护者）**：
8. 固件版本号与查询通道——仓内协议**无任何版本字段**（§4.4 实锤）。
9. **急停位**：ODE「ctl_status 急停位已实证」在本仓无佐证（§4.2）——真源在驱动器层还是需板端确认，急停域（裁1）设计依赖此答案。
10. UDP_DLY_TIME 数值与超时后板端行为；底盘 error(uint32) 位语义；零化查询 id（0x02 vs 0x00）板端是否校验；ADRC 运行态 0x51 vs 0x05 对应哪代板固件；SpeedPI/PP yaml 键名。
11. mos_apt_source 仓位置/上传方式/版本 pin 策略；VR 头显端 App 源码位置；remote_hal 出货分支（main 停 06-02）。
12. p21 是否真实出货机型（资产近乎 p20 复刻）。

## 附：本轮执行问题报告（工作流要求的"遇到的问题"）

- **fault_injection F6 回归（既有，非本批引入）**：`test/fault_injection.sh --robot piper --chain mock` 的 F6"断流收敛-到位"稳定 FAIL（joint1 终值 0.000，目标 2.4）。隔离实验：`git stash` 全部融合改动后在干净 HEAD（620fc82）上**同样失败**——问题早于本次全部融合改动。现象为测试床（python rclpy 发布者）的命令未达 CM（链上零条"回调采纳"遥测），而 CLI `ros2 topic pub` 正常投递（手动探针 joint1 精确到位 0.5）。测试床文件自 6e8a779 未改动。怀疑方向：床的发布者模式与 CM 订阅的 DDS 匹配竞态（本机 lo 无组播的机器病根族）。**不阻塞 S0**，建议单独立项排障。
