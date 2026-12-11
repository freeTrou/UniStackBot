# 实施与退出责任清单 v2

更新：2026-11-06。按[总计划RC-00～08](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)执行；旧D0～D7编号仅留历史定位，不另起任务路线。当前状态查[状态表](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_status.yaml)。

## 1. 改动清单

| 工作包 | 文件/模块 | 交付与必要验证 |
|---|---|---|
| RC-00/RC-00R | 源src/UniStackBot→已有mos_sources/robot_control及19包robot_control_*、原仓跨仓引用；来源与构建 | 保留dirty，记录实际头/库/配置；remote_hal配套版本闭合；环境/前缀隔离 |
| RC-01 | arm_controller/src/arm_controller.cpp、include/arm_controller/* | advanceOneCycle替代自主循环；同版ExecutionSnapshot；原锁域校验后提交；本仓核心/单步/停止测试 |
| RC-01 | arm_controller/adapters/robot_control/*、docs/robot_control_integration.md | step直接推进；显式模式；删除回滚；q/dq/gravity参考与能力声明；本仓构建说明 |
| RC-02 | algorithm/control/*、cmake、interface IDL/CMake | 一次ABI=2与同版安装；真实mode/soft-stop/collision、通道掩码和状态映射 |
| RC-02 | controller/algorithm_host/*、runtime/* | CM委派、单worker、真实观测/参考、结果入账、停止/回收；无原库后台线程 |
| RC-03 | RobotSystem、bus/backend/protocol/statemachine | 通道/CM拥有权/最终门控、PCL limit_vel与非零tar_tor、valid/stamp与诊断；MOS私有解析归后端 |
| RC-03 | bringup/recipe_assembly、launch、description资产 | deploy生成资源/命令组合/控制器，未选无状态，禁止手写第二允许集与补零回灌 |
| RC-04 | mos_sdk/src/mos_sdk.cpp、backend_client、头/pybind、teleop、ros_interface、ros_viz | 公共面保留；删除本地算法/HAL/整机环；目标/模式/停止/回执直接走同一后端 |
| RC-04 | products/mos_compat/*、sdk_machine.launch.py | 启动原MosRosInterface；旧吸收网关和JS/WBC路由退出；一台一CM |
| RC-05 | test/single_manager/*、M1_report.md | SM-01～12、实际加载来源、干净整链及调试命令；脚本归仓 |
| RC-06 | 正式构建/现场资产/部署 | lumos-dev候选、F0、MOS手臂→腰→组合实机与回退 |
| RC-07 | chassis/gripper原仓适配、头/灵巧手、第二形态资产 | 同一接口、原数学复用；真实模型下FK/碰撞/重力正确，底盘→全身 |
| RC-08 | 全量接口/业务/性能/故障/配置/产物验证 | 固定基线逐项、旧二进制、持久化与升级回退 |

## 2. 生产退出清单

| 旧入口 | 终态承接者 | 退出时点 |
|---|---|---|
| 原ArmController自主loop/start/thread | advanceOneCycle，由CM所属worker调用 | RC-01；原示例改外部循环，历史基点保留 |
| SDK整机循环与本地HAL/算法实例 | 业务型BackendClient＋CM控制器/硬件 | RC-04；不留use_backend=false生产回退 |
| BackendClient::setRobotCmd远程HAL形式 | submit业务模式/目标/停止、真实state/receipt | RC-04；不能把已规划参考再发另一规划器 |
| 适配ensureMode/ModeSnapshot/rollback/旧目标重放 | 显式kSetMode＋原库校验后提交 | RC-01校验通过后同批删除 |
| 旧mos_compat吸收版/sdk服务与状态 | 原MosRosInterface/ROSViz，经薄SDK | RC-04；不能同时起两套同名权威 |
| MOS旧JS/WBC普通控制实例 | arms_host/torso_host | RC-03/05生产装配；不得并发认领 |
| 旧IkSolver/WholeBodySolver/ChassisSolver生产loader | ControlAlgorithm唯一接入，数学代码可内部调用 | MOS链M1退出；其他受影响机型RC-07完成转换后退出生产清单 |
| profile/xacro/启动列表重复权限与legacy回退 | deploy/2一次装配 | RC-03；旧脚本仅隔离历史验证 |
| 内部ExecutePlan Action、session/claim/lease草案平台 | 现有SubmitCommand/Receipt/State与CM资源管理 | 不进入生产实施；旧文档留归档 |
| 缺关节补零回灌/joint_states | 显示辅助流单独命名；真实状态仅已选资源 | RC-03/05 |

按一个终态分批实现，未接功能明确不可用，不依赖“暂时旧链执行”。仓库、Git历史、数学实现和隔离开发资料保留，不为瘦身删除无关模块。

## 3. 外部面承接

原公共头/pybind/7msg/9srv/3action/13命令Topic及状态/TF/QoS/配置入口以c54fc11固定摘要逐项对账。内部接口统一robot_control_interface，外部仍mos_sdk_msgs。SDK连后端不要求业务额外init/spin或改消息包。

PlanReceipt/future、原Action和实时PlanStatus/target_reached投影同一任务，不重复执行。disconnect/析构的停控含义通过控制侧请求实现；原MosRosInterface观察停止不自动取消运动。固定14维命令和27位LUT不变，动态状态按所选逻辑关节。

## 4. 验收与证据

总计划SM-01～12是M1直接验收。沿用AC-ALG/PLAN/PART/BUS/STALE/EXT/MODEL/DEPLOY类别索引，不要求为每个历史ID重跑全部矩阵。已验证数学/组件作为回归基础；新推进组织、真实健康消费、所需输出通道和SDK闭环必须有新证据。

旧17/17、mock29/4以及未提交dirty继续保留；未知现场数值不填默认“已通过”。每项报告分代码/本地/部署/实机，执行方成绩与审核者重跑分别登记。

仓库导入先于功能并行，保留目标.git、源dirty/新增/删除事实，包prefix/namespace/include/CMake/插件/IDL消费一批换装；旧源树退出colcon，原MOS公开类型/名字不改。H0后只改新仓。
