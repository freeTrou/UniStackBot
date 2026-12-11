# M1 报告：本地臂腰可调试初版（阶段汇报 2026-11-05）

## 0. 结论

**链上验收 17/17 全绿**（m1_e2e_verify.py，kinematic 全链+真实算法）。M1 八项中 1-4/7-8 有证据；5 部分（/sdk 网关就绪，调用未验）；6 原遥操作未做。M1 未标 done。

| # | 完成条件 | 状态 |
|---|---|---|
| 1 | 正式产物可运行 | ✓ 两进程形态（见 §1） |
| 2 | 15 资源真实装配 | ✓ parts 派生 15 命令+15 状态；JSB 15 关节 |
| 3 | 真实算法与腰通道 | ✓ A1-A3（非零锚定不跳零/关节目标经原 ArmController/腰 0.46 到位） |
| 4 | 受理结果保护闭环 | ✓ A4-A5（计划 seq+账本终态/停止屏障/锁存拒 kSoftStop/Recover 后旧目标不复活）+ A6 域内笛卡尔（EE z 实移 3cm） |
| 5 | 原SDK三类入口 | 部分：/sdk 网关随机型段就绪；C++/Python/ROS 调用未验证 |
| 6 | 原遥操作跑通 | 未做（D4 承接） |
| 7 | 完整本地演练 | ✓ d3_chain_start.sh（入库）+ m1_e2e_verify.py（入库） |
| 8 | 能交给用户调试 | ✓ §2 命令集 + §4 已知限制 |

## 1. 两进程形态（2026-11-05 用户裁决回退）

- **进程 1 = 官方 ros2_control_node**（零定制）：参数 = robot_description 临时 yaml + mos_p20_d3_controllers.yaml + host_params.yaml
- **进程 2 = machine_main**（纯业务）：RSP + supervisor + /sdk 网关 + boot（经 CM 服务跨进程引导，"整机就绪 active=4 失败=0"）
- machine_main 的进程内 CM 复刻控制环**已全部删除**（含中间版 posix_spawn 也删）
- LD_LIBRARY_PATH 须 `mos_sources/.install/arm_controller/lib` **置前**（env.sh 的旧 ac_install 会盖 RUNPATH → undefined symbol getJointNames，实测）

## 2. 复现命令

```bash
bash unistackbot_bringup/scripts/d3_chain_start.sh start mos_p20   # launch 链（含 rviz）
# 或两进程:
ros2 run controller_manager ros2_control_node --ros-args --params-file <rd.yaml> \
  --params-file <mos_p20_d3_controllers.yaml> --params-file /tmp/unistackbot_d3/B/assembly/host_params.yaml &
ros2 run mos_compat machine_main --ros-args --params-file <mos_p20_d3_controllers.yaml &
python3 unistackbot_bringup/scripts/m1_e2e_verify.py   # 17 断言
```

## 3. 验收明细（17/17）

A1 锚定（initial_value=安全姿态 0.46/−0.5，不跳零）/ A2 关节点流（真实算法输出收敛）/ A3 腰目标到位 / A4 计划受理 seq + 账本 Completed+reference_finished / A5a 停止受理 / A5b 停止保持钉住 / A5c 锁存期拒 kSoftStop / A5d Recover / A5e 旧目标不复活 / A5f 新目标可受理 / A5g 收敛 / A6 域内笛卡尔受理+执行。

## 4. 已知限制（如实）

- `/arms_host/state` 话题不流（宿主 RealtimePublisher 死点，22s 双 QoS 零消息）——E2E 已改行为语义断言绕开；根因待查
- FakeBoard(UDP) 后端可用但初始姿态约束空间窄（mos 碰撞+腕域+限位三重），当前主用 kinematic
- 跨 E2E 轮软停锁残留（单轮干净链通过；连续跑需先 recover）
- SDK 调用验证、原遥操作、RViz Grid 位置微调等尾项

## 5. 本轮关键修复清单

machine_main 去 CM 化 / scanMini 引号感知 / rcl 空数组坑 / xacro 宏 init 参数+重复 command_interface 段错误 / SimControlHardware initial_value（Humble InterfaceInfo.initial_value 字段）/ 宿主参数 has_parameter 探测式（两种 Parameter 异常免疫）/ kJointPlan=8·kStop=6 枚举位 / recover 过渡窗重试 / A6 前置收臂（腕径 0.854>0.840）/ joint_states 补零节点（不订阅防回环）。
