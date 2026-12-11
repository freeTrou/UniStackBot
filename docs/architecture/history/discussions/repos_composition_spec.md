# mos 仓组合规范（2026-11-03 定稿：clone 进工作区 + 分仓开发）

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

> **2026-11-04最新安排**：暂停实现、部署及上机推进，先讨论确认总体架构；原仓、补丁及已有验证保留。本文与旧执行单提供参考事实，当前设计入口为[总体架构讨论稿](robot_control_architecture.md)，后续测试顺序固定为手臂→腰部→底盘→全身→全量测试。

> **模式**：保持 mos 原有的分仓开发（Lumos 各团队继续在各自仓），验证后的仓以 git clone 进
> `UniStackBot_ws/src/`，与 UniStackBot 主仓并列，colcon/cmake 组合编译——与 mos 原
> deb 组合等价，但组合根换成 UniStackBot 基座。
> **决策链**：用户裁决 2026-11-03——"保持分仓库的开发"、"就像 mos 之前的组合一样"。

> **2026-11-04上游及测试分支更新（用户已确定）**：mos_sdk=`SDK_V2`（原本正确）；mos_hal2.0=`release/1.0`；arm_controller=`zcl/plan-status-feedback`；gripper_controller=`main`；chassis_controller=`feature/liyang`。五个MOS参考仓均在正确分支；`unistackbot`是各仓基于指定上游的适配/测试分支。以下旧PoC不代表已迁移到新基线；具体补丁迁移和HAL差异见[当日执行单第18节](../plans/mos_arm_lift_today_2026-11-04.md#18-用户确定的上游分支与版本冻结)。

> **进程及新增仓更新**：用户明确原仓库保留，新增robot_control做控制集成；原mos_sdk改薄并保留对上接口/teleop/监控，ros2_control独立节点。下文“teleop抽取/新写SDK”旧执行项由第4节更新替代；详细方案见[多进程设计](mos_robot_control_process_design_2026-11-04.md)。仓库保留不意味着原HAL替换已选自写UDP。

> **robot_control定位勘误**：它就是基于当前实现的ros2_control控制仓，包含控制器、RobotSystem、主站/协议/安全机及相关配置；不是在现有ros2_control上方新增中转进程。以[总体架构v0.2](robot_control_architecture.md)为准，实际拆包/迁移仍暂停。

## 1. 组合拓扑

```
UniStackBot_ws/src/
├── UniStackBot/            (github.com/freeTrou/UniStackBot @ StationPro)  ← 主仓·组合根
├── arm_controller/         (git.lumosbot.tech/.../arm_controller @ unistackbot 分支) ← fork
├── mos_log/                (git.lumosbot.tech/.../mos_log @ main)          ← 直接 clone
├── chassis_controller/     (同 arm_controller, @ unistackbot 分支)
├── remote_hal/             (VR 桥, 直接 clone)
├── robot_control/         (计划承载当前ros2_control控制实现，尚未创建/迁移)
└── mos_sdk/               (按组合路径使用原SDK仓：公共接口/teleop/监控，见 §4)
```

**上游与融合侧登记表**（短SHA用于阅读，完整SHA以执行单18.1节为准）：

| 仓 | 正确上游分支 | 源SHA | 当前融合侧与动作 |
|---|---|---|---|
| mos_sdk | SDK_V2 | c54fc11 | 参考仓分支本来正确；teleop/接口复用保持该来源，需要原仓改造时从此建立unistackbot |
| mos_hal2.0 | release/1.0 | 1ed512a | 冻结对拍参考；运行仍为新UdpMaster，HAL本身如需适配才建立unistackbot |
| arm_controller | zcl/plan-status-feedback | a246228 | 融合unistackbot仍在20eba4e＋3文件改动；保留旧成果，隔离迁移到正确基点后重落必要补丁 |
| gripper_controller | main | 8f336cd | 固定复用参考；今日运动关闭，后续需要适配再从此建立unistackbot |
| chassis_controller | feature/liyang | f4c29ed | 融合unistackbot基点已相同；保留CMake适配并验证，不重复移植 |

其余既有组合保持：mos_log当前main/a08f1a9有前缀适配，remote_hal当前main/83584f8待配套mode/时间接口；需要修改时也按已确认配套基点建立unistackbot。本次用户未重新指定它们的上游，不擅自选新功能线。历史PoC和测试成绩保留其实际源码/补丁/产物条件，不能自动转记新组合通过。

## 2. 分支策略

- `unistackbot`是每个需要改造的维护仓的**适配/测试分支**，从该仓正确上游分支的固定SHA建立，只放必要适配补丁。
- 上游Lumos原分支保留维护者版本；同步时先取得指定引用、审阅增量，再迁移测试补丁。不对已有脏工作树或共享历史直接执行rebase/reset，也不将错误基点上的同名分支当作正确来源。
- 迁移前保留旧HEAD、完整未提交补丁与未跟踪资产；在隔离检出验证后再更新测试分支/构建路径。当前arm需换基，chassis基点已正确，SDK保持SDK_V2来源。
- 组合交付记录上游分支与SHA、测试分支HEAD/未提交补丁、实际构建及加载库路径；不只登记分支名字。
- **主仓不吸收这些仓的源码拷贝**（vendor 拷贝方案就此退役，clone+链库取代——diff 对上游可见、跟新零成本）
- 原 vendor 目录 `algorithm_solvers/whole_body/vendor/mos_wbc/` 保留接口头快照（编译期 pimpl 需要），实现链接 clone 仓的产物

## 3. 依赖闭包（实测 2026-11-03）

arm_controller 的 `pkg_check_modules(PKG REQUIRED eigen3 urdfdom pinocchio ruckig qpoase yaml-cpp mos_log)`：

| 依赖 | 现状 | 解法 |
|---|---|---|
| eigen3 / urdfdom / yaml-cpp | ✓ 系统有 | — |
| **mos_log** | ✓ 独立 cmake 可编（已实证 /tmp 编译通过） | clone 进 src/ |
| **ruckig** | 我们仓有 vendored v0.14 | unistackbot 分支小 patch：链我们的 ruckig 或导出 ruckig.pc |
| **pinocchio** | ✗ 本机无 | `sudo apt install ros-humble-pinocchio`（apt 源有；或 mos 机拷 deb） |
| **qpoase(s)** | ✗ 本机无 | `sudo apt install libqpOASES-dev`（或源码编，BSD-3 单库很轻） |

**已知坑**：`qpoase` pkg-config 名与上游 `qpOASES` 大小写差异——fork 分支可能要一 pc 别名，验证时确认。

## 4. 薄mos_sdk与robot_control（更新后的实施边界）

TeleopManager/ControlManager继续留在mos_sdk/SDK_V2，调用原MosController公共接口；通过unistackbot测试分支替换其内部硬件/算法直连为控制后端连接，同时保留有来源的状态监控。原C++/Python/ROS接口保持一致，不另造SDK类或复制teleop形成第二份业务实现。

唯一新增robot_control仓基于当前ros2_control实现整理，承载现有控制器/适配、RobotSystem、硬件分层、接口与启动配置；mos_sdk直接与其中的控制器/ControllerManager接口通信。原维护算法库继续独立，原有仓库全部保留，不另加ros2_control上方的转发进程。

remote_hal继续提供VRData。对上消息包身份与请求/回执语义在原SDK维持，内部使用框架契约；已有mos_compat映射和测试择需复用，避免两个网关同时暴露同一控制面。详见[多进程设计](mos_robot_control_process_design_2026-11-04.md)。

## 5. 组合验证 PoC（下一步，半天）

1. `sudo apt install ros-humble-pinocchio libqpOASES-dev`（需你执行或给 deb）
2. clone mos_log + arm_controller 进 src/，arm_controller 切 unistackbot 分支
3. ruckig 接我们的（patch 或 pc）
4. colcon build 全组合 → arm_controller 库产物落 install/
5. 主仓 WB 适配层（upper_body_hqp_mos.hpp）链接 clone 仓的 `libarm_controller.so`——替换 vendor 头 pimpl 链接占位
6. 仿真验证：mos_p20 WB 走真 mos WBC 解算（当前 dualarm_dls 占位）→ 仿真绿 = 组合成立

## 6. 与既有裁决的关系

- 不违反"mos 仓零改动"（Phase 4 判据③）——clone 是消费不是改动，fork 分支的补丁住在我们这边
- 与"每个包=逻辑独立仓库"一致——算法团队外部包走兄弟包，mos 算法仓走 clone，colcon 视角等价
- M6 重宿主（WBC）从"vendor 源码"升级为"clone+链库"——工作量从 1-2 天降到 ~1 天
- M3 底盘（4WS）同款：chassis_controller clone + 适配（§7.1）

## 7. 各仓导入完整分析（2026-11-03，实码核对）

> arm_controller 已全链打通（登记表），本节是余下三件 + teleop 的完整对账。
> 通用手法与 arm_controller 完全同款：**install 前缀 patch（`/opt/lumos` 硬编码）+ BUILD_PYTHON=OFF（py 绑定写死系统 site-packages）+ 产物进 `~/.mos-compat-deps/` + env.sh 一行**。
> 用词纪律：mos **模块**（不叫器官，2026-11-03 用户令）。

### 7.1 chassis_controller —— P20/21 四舵轮底盘（M3 本体）

**构成**（@unistackbot f4c29ed）：4WS 全链——`FourWheelSteeringKinematics`（逆解 solve/solveStable 三运动分区选支 + 正解 estimateTwist 最小二乘）+ `TrajectoryPlanner`（速度规划）+ `SteeringStateMachine`（IDLE/运动/减速/软急停/故障锁存）+ `FourWheelSteeringController`（编排：模式分区更新/舵角平滑/减速锁存/防滑角/motion profiles 五组参数热切）+ `TwoWheelController`（P15/16 老件，P20 yaml 不用）。**P20/21 用 `four_wheel_steering_controller:` 配置节（yaml 原样直用，同 WBC vendor 配置先例）。**

**API 形状 = 有状态周期控制器**（不是无状态映射）：
```
ctor(YAML::Node)                              // 配置错 throw runtime_error×1 → 适配层 catch
update(Input{vx,vy,wz,dt, 当前舵角×4, fault,soft_estop,clear_estop})
  → Output{wheels×4{steering_angle_rad, drive_velocity_rad_s},
          Status{state, stop_reason, motion_regime, smoothed_vx/vy/wz, command_age_s, steer_aligned…}}
updateWheelFeedback(实测舵角/轮速, dt) → 正解估计滤波缓存   // odom 真值源, 独立于 update
setMotionProfile(ByName)/stop/emergencyStop/clearEmergencyStop/setFault/reset
```

**与我们的关系（裁决已定 2026-11-03：方案 A 整件插件缝）**：mos 模块 ⊃ 现有 BaseKinematics n_steer——n_steer 只有 twist↔轮映射（过零翻转/低速死区/Cramer 正解），mos 件在此之上多出**速度规划+状态机+选支迟滞+减速舵角锁存+防滑+参数组**——全是真机验证过的行为，正是"4WS 重述 M3"不该重写的部分。**接缝（用户拍板 A）——已落地 2026-11-03**：
- **A. 整件插件缝（✓ 已实施）**：`unistackbot_algorithm/chassis/chassis_solver.hpp` 契约（cycle RT 环调用 + estimateTwist odom 真值 + 轮位序 [FR,FL,RL,RR] 条款）→ 适配层 `solvers/chassis/four_ws_mos.hpp`（pimpl+throw 翻译+恒等轮序排列表）→ 插件注册 `chassis_plugins`（yaml 名 `four_ws_mos`）→ **BaseVelocityController 分岔**：`chassis_solver` 与 `base_kinematics` XOR（都填/都空拒）；解算器路径旁路 VelocityStream（mos 自带规划器）、限幅权威=vendor yaml、断流→零速命令语义不变、反馈先读（cycle 要实测舵角）。**离线验证 13/13**（零命令停/vx 轮速 4.62=0.3/0.065 整除/纯旋转 ±45° 对称反向舵角+反向轮/横移 ±90°/断流减速停/软急停-清除/正解 0.300 精确对账; 测试假体教训: 舵角实测须随动模型, 静态零喂=mos 对齐门正确保持驱动 0）。mos_p20 yaml 已配 BVC 段（链上启用待真机/udp——mock 底盘关节 state-only 是既定裁决）。
- ~~B. 只包 solveStable 数学当 BaseKinematics 实现~~（否决——丢状态机/规划器 = 丢 mos 真机行为，违背"算法全部保留"）。

**结构改动需求**（算法零动）：①install 前缀 patch（含 .pc 的 `prefix=/opt/lumos`）②构造吃 YAML::Node 与 vendor_config_path 模式直接匹配（yaml 原样）③轮序映射住适配层：mos = FR,FL,RL,RR ↔ URDF = L_F,L_R,R_F,R_R（yaml wheel_positions 首项 [+0.248,-0.248] 已证是 FR）。

**依赖闭包：零新增**——yaml-cpp（系统✓）+ mos_log（ml_install✓）+ Eigen3（系统✓）；mos_hal 仅 examples 且默认 OFF。**组合环境不用编任何新库。**

### 7.2 remote_hal —— VR 遥操作数据源（M2 输入端）

**构成**（@main 83584f8，698 行小件）：`WebSocketServer`（libwebsockets，TLS 可选）+ `RemoteHal(cert,key).start() → get_vr_data()` 轮询 → `VRData{headset, controller_l/r (Vec3+Quat), gamepad(按键/扳机/摇杆)}`——VR 客户端连 WSS 推 JSON，它解析成结构体。**独立性最好的 mos 模块**：零 mos 仓依赖，纯系统库。

**依赖**：libwebsockets **4.0.20 系统已有✓**；eigen3✓；**nlohmann/json 头缺失**（CMake 未声明它——mos 部署时靠别的 deb 落进 /opt/lumos/include；单头库，apt `nlohmann-json3-dev` 或 vendor 一个 .hpp 进 MOS_DEPS 即解）；pybind11 仅 python 面（BUILD_PYTHON=OFF 同先例）。

**安全档案**：`config/cert.pem + key.pem` 私钥入库实锤（"私钥入库×3仓"之一）——**我们不消费该私钥；部署侧必须换新证书**（接入时 README 记档）。

**接缝**：M2 遥操作——未来 teleop 包（外部化）的 VRData 生产者；`get_vr_data()` 轮询模型与 SpLatest 值通道语义同形（取最新）。工作量半天（前缀 patch + nlohmann + 编译验证；接入等遥操作包立项）。

### 7.3 mos_log —— 已组合（唯一注意项）

ml_install 就位，arm_controller 链它实证，chassis_controller 也将链它。上游 main 仍在演进（a08f1a9）——**登记表 commit 钉版本是收口项**（所有仓同：实验期跟 HEAD，产品化时钉 commit）。

### 7.4 teleop保留原SDK维护（更新）

TeleopManager/ControlManager继续在mos_sdk/SDK_V2维护，调用MosController原公共面。按第4节改薄SDK内部后端、接robot_control，不再抽取到主仓或另写SDK库；remote_hal仍是输入类型与真实接收状态来源。

### 7.5 导入次序建议（依赖+产品价值双轴）

1. **chassis_controller**（§7.1）——依赖零缺口 + P20 底盘产品功能 + 接缝 A/B 裁决待用户拍板
2. **remote_hal**（§7.2）——半天轻件，nlohmann 头是唯一缺口，接入节奏跟遥操作包（M2）
3. **薄SDK与teleop接入**（§7.4）——robot_control后端闭环后接入，保留原业务和接口

**环境账总结**：pinocchio/qpOASES 大关已随 arm_controller 趟完；chassis 零新依赖；remote_hal 只差一个单头库。**MOS_DEPS 不再扩容。**

## 8. mos 全仓处置总表 + 日志统一裁决（2026-11-03，实码核对）

> mos 仓 15 个模块逐一处置。五档：**已接入 / 改造接入中 / 改造接入（排期）/ 原样共存（零改造）/ 不接**。

| 模块 | 代码量 | 定位 | 处置 | 说明 |
|---|---|---|---|---|
| arm_controller | 4805 | 双臂 WBC | **已接入** | 组合 PoC 全绿（登记表） |
| chassis_controller | 4878 | 4WS 底盘 | **改造接入中** | 接缝 A 已裁决（§7.1），~1 天 |
| mos_log | 692 | spdlog 封装日志 | **已接入→升格统一日志库** | §8.1，用户裁决弃自研 ulog |
| remote_hal | 933 | VR WSS 数据源 | **改造接入（M2）** | §7.2，nlohmann 头+换证 |
| gripper_controller | 120 | 夹爪/手维护模块 | main已选为复用参考 | 今日运动关闭、保留真实反馈；不以旧“不接/自写”决定替代新基线，后续按能力和维护边界接入 |
| mos_hal2.0 | 2928 | UDP 板 HAL + 协议 | 不接 | 已有自研四轴等价（UdpMaster+board_protocol+56 golden）；留作**协议对拍 oracle**（字节 golden 实录在 debug/） |
| mos_sdk | 12744 | 原接口、teleop与监控 | 原仓保留并改薄 | SDK_V2→unistackbot适配；内部连接robot_control，对外保留原C++/Python/ROS面及消息包身份 |
| teleop_controller | 3229 | 旧WBC/IK库 | 不接 | SDK_V2已移除其依赖，保留原仓供维护/历史对照；不据源码推断其他机器仍在使用，见[路线复核](../probes/mos_teleop_route_probe_2026-11-04.md) |
| teleop_app | 2225 | 旧独立遥操作应用 | 不接 | 本批复用SDK_V2内部teleop；旧应用不进入融合构建/运行/发布依赖，原仓保留 |
| mos_sensor2.0 | 56938 | 传感器栈（最大件） | **原样共存** | launcher 一文件拉起（裁决在案）；TLS 私钥轮换 |
| mos_slam | 18519 | fast_lio/gicp/PGO | 原样共存 | 感知域进程级，零改造 |
| mos_vlm | 729 | Qwen3-VL 本地推理 | 原样共存 | 边界外共存件，等编排器 |
| mos_auto_stream_service | 纯二进制 | 流媒体 | 原样共存 | bin 直跑（x86_64/aarch64）；TLS 私钥轮换 |
| mos_urdf | 295 脚本 | 一代 URDF 资产 | 不接 | mos_p20 已迁统一 description；死档案 |
| lumos-dev | — | 容器环境 | 在用 | RK 版容器是后续计划（用户 2026-11-02） |

**改造接入全集就四件半**：arm ✓ / chassis（排期，接缝 A）/ mos_log（升格统一库，即日）/ remote_hal（M2）/ teleop 三文件（SDK 批次 1 后）。其余要么原样共存要么不接——**mos 仓整体保持冻结零改动**。

### 8.1 统一日志库 = mos_log（用户裁决 2026-11-03：弃自研 ulog）

**裁决**：不再用自己写的日志组件（unistackbot_common/ulog），**mos_log 作为全工程统一日志库**。

**API 对齐度（迁移是机械替换）**：`MOS_TRACE/DEBUG/INFO/WARN/ERROR/CRITICAL(...)` printf 风格同 ULOG；**自带限流族** `MOS_*_EVERY(period, ...)` 与 ulog 限流 WARN 同构 + `MOSLOG_ONCE` + `MOSLOG_SYNC()` 刷盘——ulog 独有能力里只差"定长 POD 零格式化前端"。

**迁移规模**：14 文件 ~183 调用点（ERROR 77 / INFO 74 / WARN 22 / DEBUG 5）。`ULOG_INFO→MOS_INFO` 直换。

**工程注意项（唯一 RT 账）**：mos_log 后端 = spdlog 封装（系统 spdlog 1.9.2，mos_log.cpp 内建 thread_pool）。spdlog 异步 enqueue **有锁+分配**——ulog 的零 malloc 无锁前端在 RT 热路径的优势此处没了。实测 RT 环内调用点仅 sim_control read/write 防线的**限流故障 WARN**（2-3 处，只在故障时触发非稳态）——迁移时用 `MOS_WARN_EVERY` 承接即可接受；若日后 RT 日志需求加码，mos_log 加 lock-free 前端属"结构可改"范围（结构加法，算法/行为零动）。

**额外收获**：mos_log 自带**信号处理 + 崩溃 backtrace**（load_test 段错误现场实证自动打印调用栈）——ulog 没有的能力，对真机排障价值高。

**ulog 处置**：迁移完成后 unistackbot_common/ulog 退役（common 其余组件 sp_latest/ruckig/mpsc_ring 等不受影响——裁决只针对日志）。迁移本身排批次：非 RT 调用点先行（controller/sim_control 的 init/configure 面），RT 防线 2-3 处随迁移验证。
