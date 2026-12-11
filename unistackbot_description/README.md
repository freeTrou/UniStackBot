# unistackbot_description

机器人描述横切层：URDF/Xacro 模型 + mesh 资源 + RViz 配置。被所有层经 URDF/TF 消费，不依赖任何其他功能包。

## 目录约定（2026-10-14 起按本体形态分类）

```
arms/<robot>/                  固定基座机械臂
mobile_manipulators/<robot>/   带移动底盘的操作机器人
humanoids/<robot>/             人形机器人（双足; 暂空）

<任一类别>/<robot>/urdf/       模型文件
<任一类别>/<robot>/meshes/     visual/ + collision/ 两套网格
<任一类别>/<robot>/mujoco/     MJCF 资产（MuJoCo 链; URDF 惯量/结构改动后须再生成, 见其 README）
<任一类别>/<robot>/ik/         IK 种子库等生成资产（生成器在 unistackbot_algorithm/dls_ik/test/）
<任一类别>/<robot>/original/   原始 URDF 留档（死档案 diff 基线, 永不修改, 见 arms/original_README.md）
```

机型发现 = 各类别目录下 glob（launch/verify 已按 `CATEGORIES = (arms, mobile_manipulators,
humanoids)` 搜索, 无 robot→类别映射表）。mesh 路径一律用 `package://unistackbot_description/...`
前缀。**新机器人照 Piper 的模式抄**。

## 机型登记表（当前仓库保留模型; 详录在各机型目录 README/original/）

> **边界更新**：本仓不再内置任何 MOS 机型模型资产（`mobile_manipulators/mos_p20/` 及 `config/rviz_mos_p20.rviz` 移出本仓，改由外部资产仓/外部路径提供）；`mobile_manipulators/` 与 `humanoids/` 当前作为空形态目录保留（以 `.gitkeep` 维持 `CMakeLists.txt` 安装目录结构）。

| 机型 | 类别 | 形态 | 开源来源 | 导入日期 | License |
|---|---|---|---|---|---|
| **piper** | arms/ | 6-DoF 球腕臂+夹爪, 参考模型 | [Piper 社区 ROS 包](https://github.com/Piper-Lang)（社区发起方 AgileX 系; 提取提交 `94fea82`） | 2026-09 早期 | 见 `original/` |
| **arm7_test** | arms/ | 7-DoF 通用测试臂（替代原 xArm7 示例） | 仓内 7 轴验证模型 | — | 见目录内说明 |
| **stationlite** | arms/ | 双臂：底座 + 左右 6-DoF + 夹爪 | Lumos StationLite | 2026-10 | 见目录内说明 |

> 新机型接入时**本表必须同步登记**（来源 URL + 提取提交/日期 + License 三要素）——
> 这是开源合规与回溯的单一入口；死档案与提取方法见 `arms/original_README.md`。

## Piper（参考模型, 新机型照此抄）

| 文件 | 职责 |
|---|---|
| `piper.urdf.xacro` | 顶层入口，声明五个 arg：`use_gripper` / `use_ros2_control` / `use_world` / `use_gazebo` / `headless`（mujoco 链专用） |
| `piper_macro.xacro` | `piper_arm` 宏（base_link → link6）；`use_world:=true` 时加 world 并固定 |
| `piper_gripper_macro.xacro` | 夹爪宏：prismatic `gripper` 关节 + 两个 mimic 手指 |
| `piper_ros2_control.xacro` | `<ros2_control>` 块，插件随 `use_gazebo` 四态切换 |
| `piper.urdf`、`piper_with_gripper.xacro` | 平坦（非宏）变体，备用 |

## 用法

```bash
# 可视化（默认 ros2_control 关闭, joint_state_publisher_gui 拖关节）
# model 必填（机型无默认值）, 指向对应机型的 xacro 入口
ros2 launch unistackbot_description display.launch.py \
    model:=$(ros2 pkg prefix --share unistackbot_description)/arms/xarm7/urdf/xarm7.urdf.xacro
# 参数: model:=<xacro>(必填) use_gripper use_ros2_control use_world gui rviz
```

## 注意事项

- `use_gazebo` 是四态：`false` → SimControlHardware（mock）；`true`/`classic` → Gazebo Classic（链已删，仅惰性保留）；`ign` → Gazebo Sim (Fortress)；`mujoco` → mujoco_ros2_control（MJCF 资产路径经 `mujoco_model` 参数）。
- `gripper_link` 虽近乎空载也必须保留 `<inertial>` —— Gazebo 会丢弃无惯量 link，连带删掉控制器配置依赖的 `gripper` 关节。
- 关节 / 接口改动时，同步 `<robot>_ros2_control.xacro`（限位、`max_velocity`、mimic 参数）与 bringup 的 `<robot>_controllers.yaml`，三处是同一契约；改了惯量/结构还要再生成 MJCF（机型目录 `mujoco/README.md` 有命令）。
- gz 链注意：关节静置压在限位上会被 ODE 限位约束咬死（上游 gz_ros2_control #165）——ign 分支易冻关节的 state_interface 已加 `initial_value` 略离限位线；运行时仍避免命令关节精确停限位静置。
- IK 裁决卡：piper/xarm7/stationlite 各有 `ik_decision_card.md`（机型目录内）。
