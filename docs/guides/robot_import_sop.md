# 接入一款机器人

目标是用同一份资源表贯通模型、控制器和算法，在 mock 验证反馈与命令后再换物理后端。第一次接入请先跑[仓外配置示例](getting_started.md)，保留打印的配置目录为当前 shell 的 `$cfg`。

## 1. 选择最接近的样例

| 机型 | 参考点 |
|---|---|
| [Piper](../../unistackbot_bringup/config/robots/piper/) | 单臂、夹爪、mimic 与内外宿主 |
| [arm7_test](../../unistackbot_bringup/config/robots/arm7_test/) | 七轴与 MuJoCo |
| [StationLite](../../unistackbot_bringup/config/robots/stationlite/) | 双臂分域与合一切换 |
| [R1 Pro](../../unistackbot_bringup/config/robots/r1_pro/) | 轮式底盘与多通道、逐资源停止 |

仓外开发用绝对路径 `config:=`。需要随框架发布时，配置放入 `unistackbot_bringup/config/robots/<robot>/robot.yaml`，模型放入已安装的描述包。清单用 package:// 指向实际形态目录，重新构建、加载安装环境后用 `robot:=` 选择机型。无需在启动文件加机型分支。

## 2. 建立模型和资源清单

将自有模型入口放入 urdf/robot.xacro，核对相对 include、网格 URI、惯量、坐标轴和限位。入口接受 use_ros2_control、use_gazebo 两个参数。从仓库根目录运行以下检查。

```bash
xacro "$cfg/urdf/robot.xacro" use_ros2_control:=false use_gazebo:=false > "$cfg/robot.urdf"
python3 unistackbot_tool/scripts/robot_dissect.py "$cfg/robot.urdf"
```

清点几何关节时先关闭 ros2_control，避免把其内部同名 joint 标签重复计数。再用 use_ros2_control:=true 展开并对照接口。它的 capacity 提示和旧指纹片段不代表 ABI v5 资源上限或必填文件。逐项记录可控关节、实际反馈、只读传感器和被动关节。检查 prismatic 的米制单位、continuous 的速度方向以及 mimic 映射。不要独立认领由其他关节驱动的从动接口。

## 3. 连接宿主

1. 在 robot.yaml 填写机型名、description.sim、controllers_file、modes 和 runtime。顶层 schema 使用 unistackbot.robot/1。
2. 根据[配置指南](controller_config_guide.md)登记宿主，逐项对齐命令通道和观测。严格健康模式要求资源提供 feedback_valid 与 feedback_stamp。
3. 在 algorithms/ 下填写限位、最大速度、单拍步长或断流超时。核对模型、算法文件和物理后端执行器的名称、单位与范围。为各宿主分别选择急停策略。
4. 单独加载 mock，先观察，后在限位内发送小目标。以下命令最后三行在第二个终端运行。

```bash
ros2 launch unistackbot_bringup robot.launch.py config:="$cfg/robot.yaml" backend:=mock
ros2 control list_hardware_interfaces
ros2 control list_controllers --claimed-interfaces
ros2 topic echo /joint_states --once
```

验收时记录静止初值、单轴方向、实际到位误差、停止保持、拒收与恢复。多宿主还要核对切换前后接口唯一归属和位置连续性。已有回归只覆盖内置机型，新增机型需按[验收索引](../../test/README.md)补充独立用例。

## 4. 更换后端

为 MuJoCo 配好刚体、关节和执行器，Gazebo 分支使用当前分层 controllers.yaml。分别展开 use_gazebo:=mujoco 和 use_gazebo:=ign 检查插件和资源，再切换启动参数。真机另备 description.real 与总线装配，先通过环回验证。详见[后端、传感器与真机验证](sim2real_backend_guide.md)。
