# mos_compat 分层计划：SDK 库层归位（2026-11-03，基于 mos 实码分析定稿）

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

> **2026-11-04更新：本文保留为历史分析，以下“另造MosSdk库＋teleop抽取＋单进程条件”不再执行。** 用户确定原仓保留，原mos_sdk/SDK_V2改薄并保留公共接口/teleop/监控，新增robot_control集成，ros2_control独立运行。原问题清单及可复用测试仍有价值，实施以[多进程设计](mos_robot_control_process_design_2026-11-04.md)和[当日执行单第19节](../plans/mos_arm_lift_today_2026-11-04.md#19-薄sdk与robot_control保留原仓多进程集成)为准。

> **性质**：执行计划——网关与控制器之间的语义层缺位问题，修法已从 mos 实码（mos_sdk.cpp 1953 行/arm_controller.cpp 1200 行逐层精读）找到完整背书。
> **触发**：外部全测暴露 4 个真问题（模式守卫缺失/TCP 放错层/speed_rate 丢弃/网关职责无清单）。

## 1. 目标结构（mos 实码背书，已用户确认）

```
外部 App (/sdk 话题面, 不变)
    │
mos_compat 网关        = 纯 ROS 适配 (薄, mos 的 RosInterface 同款地位 1201 行→只做转发)
    │ 进程内直调 (非 ROS)
    ▼
MosSdk 库层 (新建)     = 守卫与变换 (mos 的 MosController 同款, 1953 行的核心语义)
    │  · 守卫链: 连接态 → 急停态 → 模式匹配 (每个 set* 入口)
    │  · TCP offset: 存储 + 目标变换 target×offset⁻¹ (库层做, 控制器只认法兰)
    │  · speed_rate: 解析校验 → 传控制器缩放 (归宿是控制器 OTG 参数, 不是库内消化)
    │  · waypoint: config 点表直读 → setJointPlan (mos goWaypoint 同款)
    │  · 急停: 软停状态机 (保持位置语义) + 网关 CM 路由
    ▼
框架控制器 (JS/CM/WB)  = 法兰目标, 不知道 TCP/mode 枚举/speed_rate 的 sdk 语义
```

**关键裁决**（对照 mos 实码）：
- TCP 在**库层**做变换（mos_sdk.cpp:1380 `target * offset.inverse()`），控制器收法兰目标
- 模式守卫**两道**（mos 双层同款）：库层 mode 匹配检查 + 控制器自身状态守卫
- speed_rate **透传控制器**（mos planner ruckig vmax/a/j 三量缩放 planning_controller.cpp:150-156），不在库层消化
- waypoint 表住机型 yaml `waypoint:` 段（mos config 同款）

## 2. 实施批次

### 批次 1：MosSdk 库骨架 + 归位（核心，~1 天）
- `unistackbot_products/mos_compat/include/mos_sdk/` 新建：
  - `mos_sdk.hpp/.cpp`：MosSdk 类（守卫链/TCP/waypoint/急停语义状态机）
  - 纯进程内库零 ROS，接口形状对齐 mos 的 mos_sdk.h（46 方法中的 C++ 子集先做）
- 网关改造：四通道（TCP/speed_rate/模式守卫/急停）从网关体内迁入库层调用
- 网关参数（arm_joints 等）经构造注入库层

### 批次 2：speed_rate 控制器消费（~半天）
- JS 控制器：JointCommand.msg 或参数面加速度缩放入口（OTG vmax 缩放，mos 三量同款）
- WB 壳：vendor_config 或命令级缩放（对齐 mos WBC 语义，M2a 一并）

### 批次 3：waypoint 表 + goWaypoint（~半天）
- 机型 yaml `waypoint:` 段；库层 goWaypoint(id, speed_rate)
- /sdk 面暂不加新话题（mos 原版走 C++/py 库，ROS 面无此入口——对齐）

### 批次 4：C++/py 库面兼容（挂账本体，M2a 后）
- Python 绑定（pybind11 或纯 py 话题客户端包装）
- 46 方法面逐一对齐，示例程序跑通

## 3. 已完成的铺垫（不用重做）
- /sdk ROS 面 13 订阅+9 服务+状态板已全对齐（2026-11-02）
- mos_sdk_msgs 已吸收进 unistackbot_interface（7 msg+9 srv+3 action）
- 机型参数化 + machine_main 单进程已就位（库层进程内直调的物理条件已成立）

## 4. 验收
- 外部全测四问题归零：模式错发拒绝有反馈 / TCP 对所有调用者一致 / speed_rate 生效 / 网关职责一页清单
- 库层零 ROS（单测 g++ 直编）；网关仅剩词汇翻译+转发
- mos 示例程序（cpp/py）不改一行跑通 = 库面兼容达标
