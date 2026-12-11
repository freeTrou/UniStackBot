# D3-H1 进度报告（一）：构建来源切换 + 接线三类问题修复

日期：2026-11-05。批次：D3-H1（四步中的第 1、2 步）。第 3 步（I1/R1/H1 宿主）与第 4 步（15 轴整链）未动，登记承接。

## 0. 结论

| 步 | 内容 | 代码完成 | 本地通过 |
|---|---|---|---|
| 1 | 切换构建来源到 mos_sources | ✓ | ✓（干净环境 ldd + 离线测试对新前缀全绿） |
| 2 | 接线修三类实际问题 + 冻结声明 + 停用所有权 | ✓ | ✓（新增 4 组断言全绿） |
| 3 | 最小宿主 I1/R1/H1 | ✗ | — |
| 4 | 15 轴整链 | ✗ | — |

## 1. 第 1 步：构建来源切换

- `src/mos_sources/arm_controller`（unistackbot@271f5b9, clean）→ 构建安装至 **`src/mos_sources/.install/arm_controller`**（RelWithDebInfo）。
- BuildID `2b8ce8db…` ≠ 旧 `dbe3b459…`：同为 271f5b9 源内容，差异来自 RelWithDebInfo 调试信息嵌入的源码路径（s1a_verify vs mos_sources）——如实记账，非来源差异。
- **统一 MOS_ARM_PREFIX**：solvers 重建 `-DMOS_ARM_PREFIX=<新前缀>`；运行脚本与测试 CMake 的 s1a_verify 硬编码全部移除（grep 归零）。
- **实际加载库核对**：`env -u LD_LIBRARY_PATH ldd libcontrol_solvers.so` → `libarm_controller.so => mos_sources/.install/arm_controller/lib/...` ✓。注意 env.sh 的 `LD_LIBRARY_PATH` 含旧 ac_install 会遮蔽 RUNPATH（已知坑，ldd 必须清环境核对；运行期库序由脚本显式置新前缀在前）。
- 离线测试对新前缀复跑：全部断言通过。

## 2. 第 2 步：接线修复（`mos_arm_controller.hpp` + 测试）

| 问题（审核指出） | 修复 | 断言证据 |
|---|---|---|
| ① 命令未按本条 joint_targets 名字映射（沿用资源表序） | `toMosOrderNamed`：逐 mos 轴在**本条命令** joint_targets 里按名查位取值；缺任一轴/名字不符 = kInputInvalid | 逆序名字表提交（名字-值对不变、表序全变）→ 双肩精确收敛 −0.1800/+0.1800 |
| ② 腰观测失效/被拒仍返回 Normal 新参考 | 腰门控：失效或 setWaistState 被拒 → 撤 Normal 新参考（ref_count=0、参考序不递增、kNoNewReference）；停止路径（Braking/Holding）不受门控；恢复后自动回流 | 腰 valid=false → ref_count==0 且序不变；恢复 → refs 回流 |
| ③a 参考代次每拍递增（轮询≠新输出） | 逐轴比对 getControlResult：变了才递增参考序/kNewReference；未变 = 同序 kNoNewReference | 保持相首拍 NewReference、后 4 拍 NoNewReference 同序；点流窗口 ≥5 新参考拍 |
| ③b 停止回执被新事务号重盖 | echo 绑定**发起事务**：kStopping 起点登记事务号（含事务晚开场景），转 kStopped 时只 echo 那个号；**轮询间隙内直接完成**（kInactive→kStopped 跳过 kStopping 观测）以本拍输入事务号兜底绑定；已停后换号不再 echo | 停 tx=777 → echo==777；停后置 tx=888 → 无 brake_complete、echo==0 |
| ③c output_epoch 取参考序（与停止事务纠缠） | epoch 改为**输出类迁移**计数（Normal/Braking/Holding 变更才推进），与参考代次分离 | 测试间接覆盖（编译+全链绿）；专项断言随宿主批 |
| ④ 冻结名能力 true 无既定证据 | 诚实申报 **false**：头在 mos 可独立规划（未接线但非冻结保证）、腰由独立通道拥有可动——本层只承诺不命令腰/头 | `CHECK(!frozen_non_commanded_joints)` |
| ⑤ deactivate 超时冒充完成 | 预算内未到 kStopped → **保留对象所有权**（不析构、线程仍在），kTimeout + threads_stopped=false；预算内完成才 reset | 1ns 预算 → kTimeout/!threads_stopped 且 step 仍服务；二次 2s 停用 → kOk/threads_stopped |

附带修复：Eigen Index/size_t 符号比较告警清零。

命令：`colcon build --packages-select unistackbot_algorithm_solvers && bash control_plugins/run_mos_arm_test.sh` → 全部断言通过 exit=0。

## 3. 未动项与承接（第 3、4 步）

- **I1**：robot_control_interfaces 生成及转换（msg/srv ↔ 契约类型；观测并行表 fields↔bindings 的宿主归一化在此落）。
- **R1**：进程级 RuntimeContext + 两阶段生命周期（configure→activate / deactivate→cleanup 非实时协调；超时保留所有权的宿主侧对账）。
- **H1**：唯一宿主最小命令闭环直连真实插件（单执行线程串行五方法）；stop 事务分配与 echo 端到端对账；**普通 Resume 不绕过 Recover**（宿主命令语义约束，执行单条款）；epoch 输出类迁移的专项断言。
- **15 轴整链**：臂 14 普通 command + 腰 1 普通 command（腰通道唯一写入）+ 15 关节反馈；真实目标/计划结果/停止恢复验证；**域内笛卡尔目标**（安全域内锚姿态）与冻结能力证据随接线补齐，不重开 A1 全矩阵。

## 4. 执行命令

| 命令 | 结果 |
|---|---|
| `cmake -B .build … mos_sources/arm_controller` → 安装 `.install/arm_controller` | BUILD OK |
| `colcon build --packages-select unistackbot_algorithm_solvers -DMOS_ARM_PREFIX=<新前缀>` | 绿零警告 |
| `env -u LD_LIBRARY_PATH ldd libcontrol_solvers.so` | 解析到新前缀 ✓ |
| `bash control_plugins/run_mos_arm_test.sh` | 全部断言通过 exit=0（含 4 组新断言） |
