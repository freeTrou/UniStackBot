# 配置归属与装配方案

日期：2026-11-04；2026-11-05整理。状态：当前配置维护责任说明；字段以[配置schema](robot_configuration_schema_v1.md)为准，进度不在本文登记。用户只维护一份部署选择，原仓私有参数仍各自维护。

结论：保留多个配置文件及各维护仓的配置所有权，以一个部署装配入口引用、校验并记录本次有效组合。统一schema约束跨模块绑定，不要求重写各算法私有配置或合并成一个大YAML。

## 1. 原MOS实际做法

以下依据已选五仓固定源码；现场安装内容和实际加载文件仍待采集。

| 原仓/配置 | 主要内容 | SDK默认安装配置入口 |
|---|---|---|
| mos_sdk/config/mos_p20.yaml | 主循环/分频、控制模式、真实硬件开关、waypoint | /opt/lumos/config/mos_sdk/mos_p20.yaml |
| mos_sdk/config/teleop/mos_p20.yaml | VR滤波/死区、映射、手部目标、腰速/高度、初始化姿态 | /opt/lumos/config/mos_sdk/teleop/mos_p20.yaml |
| mos_hal2.0/config/mos_p20.yaml | 板地址、收发频率、槽位/方向、enable及PCL/ADRC等参数 | /opt/lumos/config/mos_hal/mos_p20.yaml |
| arm_controller/config/mos_p20.yaml | 规划约束、WBC任务/权重、头/臂限制、碰撞配置引用 | /opt/lumos/config/arm_controller/mos_p20.yaml |
| arm_controller/config/mos_p20_collision.yaml | 碰撞球、平面及几何 | 由主yaml的model_file相对其目录解析 |
| chassis_controller/config/mos_p20.yaml | 轮位/轮径、舵角、速度/加减速及控制模式参数 | /opt/lumos/config/chassis_controller/mos_p20.yaml |
| gripper_controller/config/mos.yaml | 夹爪速度/加速度/力矩比例、开合映射 | /opt/lumos/config/gripper_controller/mos.yaml |

这些仓的CMake分别安装自己的config目录；mos_hal2.0的CMake项目名是mos_hal，所以安装路径不是mos_hal2.0。

原`mos_sdk/src/mos_sdk.cpp`读取`MOS_TYPE`，随后找各模块配置并构造HAL、臂、底盘和夹爪。臂优先使用`<机型>_calibrated.urdf`，否则使用普通URDF；主yaml还有`mos_sdk/arm_controller/`兼容回退路径。四轮底盘由SDK读YAML后以YAML::Node传入，其他若干模块直接接收文件路径；这些都是原模块私有配置入口，不必为统一插件强改解析器。

遥操作另有路径优先级：当前目录`config/teleop/`→上一级`../config/teleop/`→安装目录。碰撞配置明确相对主yaml目录解析。不能把二者都描述成“统一按工作目录找文件”。

原方式已具备分仓维护，但装配主要靠SDK内固定路径与同名机型文件；不能由此推断跨仓版本、模型或参数一定一致。当前SDK还要求底盘/夹爪等配置存在并初始化，不符合新profile下无依赖禁用模块无需加载的目标。

## 2. 新架构的配置所有权

| 类别 | 默认维护位置/责任方 | 装配方式 |
|---|---|---|
| SDK公共行为、teleop、监控、产品故障LUT | 原mos_sdk仓及对应维护者 | 保留原配置入口与既有持久化语义；SDK不再用这些配置创建HAL/算法实例 |
| 算法私有参数、规划/碰撞配置 | arm/chassis/gripper等原维护仓 | ControlAlgorithm适配器引用原资产并调用原解析器；不把所有私有字段提升成通用ROS参数 |
| 通用控制器/宿主机制、后端配置schema和验证规则 | robot_control对应包 | 各机制由所属包验证；通用RobotSystem不理解厂商私有字段 |
| 机型模型、拓扑、传动、设备参数及标定绑定 | 现description/机型配置包，归机型维护者 | 按名绑定；MOS原HAL配置可保留为硬件资产来源，由MOS后端适配，避免再人工抄一套参数 |
| 运动profile及禁用后的保护策略 | robot_control产品/机型配置 | 唯一运动允许集，下发同版授权；不删除已安装反馈节点 |
| 主机端口、CPU、CM地址、实例组合、所选profile | robot_control bringup部署入口 | 引用已安装资产并显式覆盖允许的部署字段；不新增转发进程 |
| 单机实测标定、现场调参和动态策略状态 | 现场设备维护流程 | 与仓内默认模板分开管理；保留兼容路径，升级不得静默覆盖有效现场资产 |

“各仓维护自己的配置”指明确责任，不代表同一物理参数可在所有仓分别手写一份。原仓可保留历史模板；产品运行必须明确哪一份是当前权威值。

例如轮径/几何以本机选定模型/机型资产为准；旧底盘库如仍要求私有yaml字段，由适配装配生成或校验这些值。算法速度约束、硬件PCL速度上限、teleop速度比例是不同语义，分别维护并验证约束关系，不强行同名同值，也不相互冒充。

## 3. 一个装配入口，多个独立配置

部署配方只选择组合和路径，不复制所有模块参数。下面仅是引用关系示意，字段名不是已批准schema：

```yaml
robot: mos_p20
profile: arm_lift
assets:
  model: /opt/lumos/config/arm_controller/mos_p20_calibrated.urdf
  hardware: /opt/lumos/config/mos_hal/mos_p20.yaml
  arm_algorithm: /opt/lumos/config/arm_controller/mos_p20.yaml
  sdk: /opt/lumos/config/mos_sdk/mos_p20.yaml
  teleop: /opt/lumos/config/mos_sdk/teleop/mos_p20.yaml
```

配方选择的模型必须实际存在；示例不表示现场已经取得calibrated资产。保留原SDK入口和MOS_TYPE，无需业务自己读取这份配方或增加init代码。SDK私有客户端从后端能力/状态确认实际机型、profile及配置版本；SDK的本地MOS_TYPE与后端不一致时拒绝运动，不能再暗中创建另一套硬件。

部署装配负责解析引用图、版本及跨层一致性；具体模块仍负责自己的配置解析。它不等于一个能任意覆写所有模块键的全局YAML合并器。

## 4. 规则与验收

1. **归属明确**：每个跨层字段记录owner、语义/单位、作用范围、默认及可覆盖项。厂商模式等可能属于整条总线，不能假设每个关节能独立选择。
2. **覆盖明确**：默认资产→明确选定的机型/现场资产→允许的部署覆盖→profile装配。禁止未知字段悄悄生效或依靠模糊的“最后加载者优先”；权限交集及保护规则不能靠覆盖放宽。
3. **路径确定**：记录实际选中的绝对路径；相对资产按配置所属目录解析。原teleop查找优先级作为兼容项保留/审核，不能不经核对改掉旧业务依赖。
4. **来源可追溯**：记录源码/配置版本、文件摘要、模型及传递引用摘要、解析结果。启动config_digest覆盖有效组合；运行期持久化LUT另回显policy_revision，不能把动态策略更新假装成原启动配置未变化。
5. **按依赖加载**：arm_lift只装配所需控制模块；没有用途的底盘算法配置可缺省。已安装底盘的反馈拓扑/协议参数仍必需；手臂碰撞依赖的腰/头观测配置也不能省略。
6. **无第二控制开关**：原HAL enable需要按实机语义迁移，不能与profile形成两份互相覆盖的运动权限；物理收发/驱动使能与业务运动许可分别表达。
7. **启动一致性**：模型/关节名、单位、PCL来源、算法周期、原子资源及观测依赖逐项验证。未安装和配置遗漏分开；必须存在的已安装设备缺项拒启。
8. **升级保护**：打包默认配置与现场有效配置分开追溯。保留旧路径不等于允许包升级覆盖标定/策略；部署需记录替换、回滚及最终生效版本。

本方案只明确责任与装配边界。实际schema、覆盖白名单和转换规则仍进入后续文档审核，不修改控制代码，不证明现场配置正确。

## 5. 核对入口

- [原SDK配置选择与模块构造](/home/work/project/git_project/mos/mos_sdk/src/mos_sdk.cpp:1058)。
- [SDK配置安装](/home/work/project/git_project/mos/mos_sdk/CMakeLists.txt:265)。
- [遥操作路径顺序](/home/work/project/git_project/mos/mos_sdk/src/teleop/teleop_manager.cpp:30)。
- [HAL配置加载](/home/work/project/git_project/mos/mos_hal2.0/src/mos_hal.cpp:52)。
- [臂配置和附属文件安装](/home/work/project/git_project/mos/arm_controller/CMakeLists.txt:160)。
- [碰撞资产相对路径](/home/work/project/git_project/mos/arm_controller/src/wbc_controller/collision_constraints.cpp:180)。

源码基点沿用接口规格五仓表；以上为源码行为，不代表实机安装文件内容已核实。
