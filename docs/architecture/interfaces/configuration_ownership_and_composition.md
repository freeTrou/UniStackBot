# 配置所有权与装配 v2

更新：2026-11-06。沿用各仓配置、用户一份deploy的设计，按ros2_control唯一管理实施。字段见[schema](robot_configuration_schema_v1.md)，步骤见[总计划RC-03](../history/2026-11-06_rc00r_migration_plans/robot_control_execution_plan_v1.1.md)。

## 1. 原MOS怎么做

SDK读取MOS_TYPE及/opt/lumos/config/mos_sdk/<robot>.yaml，再分别读mos_hal、arm_controller、chassis_controller、gripper_controller配置并创建对象。臂优先calibrated.urdf；碰撞yaml相对主yaml解析；遥操作按原当前目录/上一级/安装目录顺序找配置。

因此原工程本来就分仓维护配置；欠缺的是跨仓版本/引用一致性与按部位装配，不需要把所有参数搬进一个大YAML。原SDK强制初始化不需要的底盘/夹爪配置，在薄化时移除。

## 2. 参数唯一维护者

| 内容 | 维护者与权威位置 |
|---|---|
| 模型/拓扑/关节单位/几何/标定/传动绑定 | description机型资产与现场标定 |
| MOS槽位、方向、PCL/ADRC/设备模式 | 原mos_hal配置为来源，选定的实际硬件资产为运行真值 |
| 规划、WBC任务/增益、碰撞几何 | 原arm等算法仓，依旧独立安装解析 |
| 底盘运动学/平滑、夹爪映射 | 原chassis/gripper仓；共享几何引用/校验模型，不再人工多份 |
| SDK公共行为、teleop/waypoint/显示 | 原mos_sdk仓；不再用它们启动算法/HAL |
| 通用宿主、后端schema和校验 | 所属框架包 |
| 选择部位/后端/地址/CPU/CM实例 | bringup的一份deploy及机型默认模板 |
| LUT及现场持久化策略 | 保持原配置入口，控制侧唯一评价/生效；SDK服务只是转换/请求 |

硬件PCL速度上限、算法速度约束、teleop速度比例不是同一个参数，分别维护并检查关系。原模板不代表现场真值，包升级不能覆盖有效标定/策略。

## 3. 用户只选一次

deploy/2列出robot与parts/motion，引用已有资产并选择后端连接。装配器由同一结果生成有效关节、URDF命令组合、控制器/算法绑定、后端配置与元数据；profile等是生成件，不再让用户改第二份。

未选无逻辑状态/命令；已选motion=false只观测；未知部位/名字/重复拥有者/缺必需依赖拒配。物理板库存独立保留，未选不是空槽，也不主动使能未选设备。

## 4. 路径、版本和换算

- 相对路径以引用它的配置目录为基准；ROS包引用在装配时解析实际安装位，禁止cwd巧合或旧env遮蔽。
- 原仓解析器继续使用，装配只解析必要公开绑定/引用，不造一个任意覆盖所有键的合并平台。
- 拓扑/模型、算法、传动/校准、模式/PCL、teleop与部署有效值及引用文件摘要形成配置摘要；实际路径单独记录，动态policy_revision单独回显。
- raw↔device与device↔joint分域，方向/减速/零偏每条TX/RX路径各应用一次。MOS升降非互逆、固有符号/0.5偏置按实际表达式保留，不为了“统一”改成假逆变换；复合joint空间对拍作验收。
- 通用RobotSystem只认关节/接口/传动与后端工厂，MOS槽位/kind/模式验证由后端/协议承担。

## 5. 回归范围

RC-03验证15轴、只观测部位、多通道CM认领、引用缺项/未知组拒绝、非零方向/前馈与lift独立变换。三自由度torso样例只证明配置/单位/拥有权；真实模型的FK/碰撞/重力另验，不冒充实机。
