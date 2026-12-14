# unistackbot_mujoco — MuJoCo 集成层 (第三条控制链)

> 当前内置机型为 piper、stationlite 和 r1_pro。统一入口示例为 `ros2 launch unistackbot_bringup robot.launch.py robot:=piper backend:=mujoco`。下文的 xarm7 和旧启动命令为历史记录。

MuJoCo 仿真链: 真实动力学回归验证, 对照 mock 链 (理想执行器) 与 gz 链 (Gazebo Fortress)。
纯 launch 胶水零 C++ —— 控制器管理器宿主是 `mujoco_ros2_control` 的**定制 ros2_control_node**
(controller_manager + MuJoCo 引擎 + 物理线程 + 渲染同进程), 上游 ros2_control 合入仿真 PR
后可换回标准节点 (临时措施)。双线程架构 (CM RT 线程核1 + MuJoCo 物理线程) 与 SpLatest
通道语义在仿真下保持不变。

## 起链

```bash
ros2 launch unistackbot_mujoco mujoco.launch.py robot:=piper
# 默认带 MuJoCo Simulate 渲染窗 (需 DISPLAY); 基准/录制显式 headless:=true; use_rviz:=true
```

与 mock/gz 链同款三件套: `joint_state_broadcaster` + `joint_stream_controller` (active)
+ `cartesian_motion_controller` (inactive 注册, switch_controllers 切换)。控制器配置共用
bringup 的 `<robot>_controllers.yaml` (update_rate 500Hz + RT 线程官方参数)。

命令通道与其他链一致:

```bash
# 关节空间 (注意: piper 的 mujoco 链手指为 passive, 只列 7 个主关节;
# xarm7 裸臂 7 关节本来就全命令):
ros2 topic pub -r 50 /joint_stream_controller/command unistackbot_interface/msg/JointCommand \
  "{joint_names: [joint1, joint2, joint3, joint4, joint5, joint6, gripper], mode: 1, position: [0.5, 1.0, -1.0, 0, 0, 0, 0.05]}"
# 笛卡尔空间 (base 系):
ros2 topic pub --once /cartesian_motion_controller/command geometry_msgs/msg/PoseStamped ...
```

已有 MJCF 资产的机型: `piper` (2026-09-20), `xarm7` (2026-09-21, 管线同; xarm7 侧差异
——关节 damping 10/5/2 来自 URDF 厂商值、零位零接触无需 exclude、无 mimic——见
`arms/xarm7/mujoco/README.md`)。E2E: piper 跟踪 4.7mrad / xarm7 1.0mrad, CM 双机型收敛。

## 与其他链的差异

| 项 | mock (SimControlHardware) | gz (GazeboSimSystem) | mujoco (MujocoSystemInterface) |
|---|---|---|---|
| 动力学 | 无 (运动学一阶逼近) | ODE | MuJoCo (implicitfast, timestep 2ms) |
| mimic 手指 | 后端 step() 推导 | 插件 mimic 参数 | MJCF equality (手指 passive, 仅状态接口) |
| JointStream 关节集 | 9 (含手指) | 9 (含手指) | **7 (主关节; 手指由 equality 跟随)** |
| CM 宿主 | standalone ros2_control_node | gz 插件内 | mujoco 定制 ros2_control_node |
| /sim_control | 插件内服务 | side-car 适配器 (`sim_control_gz_node`) | **适配器已接 (0d, 2026-09-21)**: `sim_control_mujoco_node` 桥原生四服务 |
| 清残留 | mock 双清 | `gz_clean.sh` | 无孤儿进程问题 (普通进程收场) |

## /sim_control 语义 (适配器已接, 0d 2026-09-21, `sim_control_mujoco_node`)

E2E 实测 (2026-09-21): pause 后 /clock 冻结 (Δ=0.000s) / resume 恢复行进 (Δ=1.2s);
reset 后关节重力下垂值与首启逐位一致 (真复位)。

| /sim_control | mujoco 原生 | 状态 |
|---|---|---|
| pause / resume | `set_pause(true/false)` | ✓ 实测时钟冻结/恢复 |
| reset | `reset_world` (空 keyframe=启动初态; **原生支持, 比 gz 强**——Fortress 的 reset 有毒只能拒) | ✓ 注意: 世界级复位含时间回卷, 控制器命令保持位每拍拉回, **配合 pause 使用** |
| step | `step_simulation(steps=1)` | ✓ 语义=暂停态推进一步 (调用者先 pause) |
| set_joint_state | 无运行期等价 | ✗ 诚实拒绝 (reset_world 的 state_overrides 是世界级复位+时间回卷, 语义≠瞬移; MJCF keyframe 经 reset 用) |

另有 `/mujoco_ros2_control_node/apply_external_wrench` (扰动力注入, gz 链没有; 力控批次接入)。

## 已知坑

- **headless**: apt 0.1.2 无 `MUJOCO_HEADLESS` 环境变量支持 (PR #157 未随发布),
  走 URDF `headless` 硬件参数; **默认带界面** (2026-09-23 翻转, 与 gz 链 gui 默认对齐;
  verify/fault/rt_chain_bench 均已显式 `headless:=true`, 自动路径不受影响)。
  GUI 模式需可用 DISPLAY, 收场时渲染线程
  有已知段错误 (GL 析构顺序, demo 同款, 无害——控制器已全部干净关闭)。
- **单链互斥**: 节点与其他链同名 (robot_state_publisher / controller_manager),
  起链前确认无残留 (同 CLAUDE.md 通用规则)。
- **MJCF 资产**: `unistackbot_description/arms/<robot>/mujoco/` (生成/策展/equality
  方向坑见其 README); URDF 惯量/结构改动后需再生成。
