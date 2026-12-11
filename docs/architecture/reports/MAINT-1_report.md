# MAINT-1 报告：arm_controller 维护者交付版收尾

日期：2026-11-05。批次：arm_controller 单仓维护者交付（优先级调整：先交付版，宿主集成顺延）。
收口标准：算法维护者拿到本仓 + 明确列出的依赖，即可构建、测试、阅读全部适配改动。

## 0. 结论

| 项（用户四件） | 代码完成 | 本地通过 |
|---|---|---|
| 1 适配实现归仓 | ✓ | ✓（本仓测试入口全绿；框架薄壳重建绿） |
| 2 补齐必要语义 | ✓ | ✓（新增断言组全绿） |
| 3 完善安装导出 | ✓ | ✓（pc prefix=实际安装位） |
| 4 离线验证+说明更新 | ✓ | ✓（mock 29/4 同基线；文档已更新） |

## 1. 交付物（仓内）

| 提交 | 内容 |
|---|---|
| `271f5b9` | S1A 结构补丁（getter 出口/CMake 直移，a246228 基点） |
| `3bedaaf` | **适配出口**：`getControlResultStamped()` 参考生产身份同版读取（序号在 setJointCommand 成功路径递增 = 真实生产帧计数；同值可能是新合法生产帧）+ arm_controller.pc.in 按安装前缀生成 |
| `786a9c1` | **适配归仓**：`adapters/robot_control/`（ArmControllerAdapter 五方法实现 + 离线测试 + 运行脚本 + adapter.cpp 编译 TU + CMake 可选开关 RC_BUILD_ADAPTER） |
| `9de6366` | 维护者文档更新（构建/测试入口/依赖清单/验证记录/边界记账） |

交付物路径：`adapters/robot_control/{arm_controller_adapter.hpp, adapter.cpp, test/, run_rc_adapter_test.sh}`；文档 `docs/robot_control_integration.md`。

## 2. 四件对照

**① 归仓**：ArmControllerAdapter（更名裁决：表达"把原 ArmController 接入统一接口"；名称中性 ≠ 已适配所有机型——双臂 14 轴约束经能力声明与 configure 校验显式表达）。框架侧删除重复实现/测试/脚本（unistackbot_algorithm_solvers/control_plugins 仅剩注册薄壳），pluginlib 名 `arm_controller_adapter`，消费 MOS_ARM_PREFIX 安装产物（缺适配产物 FATAL_ERROR 拒配置）。核心库默认独立构建不受适配影响。

**② 语义**（对应用户三条）：
- **真实参考生产序号/时间**：同版读取出口（vendor 补丁，wbc 锁域内一致）；适配以生产序号前进判新帧——**同值≠无新帧**（断言：伺服收敛后值不变而序号前进 = kNewReference；空闲无生产 = kNoNewReference 序不前进）。数值比较仅去重，不再作生产判据。
- **epoch 与停止事务关联**：epoch = 每次受理命令/停止推进一代（不再用输出类变化次数替代）；停止回执 echo 绑定发起事务号（含轮询间隙直跳兜底；已停换号不再 echo）——断言：伺服受理 epoch=1、停止受理 +1、tx=777 echo 777 且 tx=888 不 echo。
- **失效恢复不自动续跑**：运动中腰失效 → 适配触发受控停并作废旧目标；恢复后锁存保持（kHolding、伺服拒 kSoftStop），kResume 后需**新**目标——断言：停在半途（未达在途目标 −0.30）、新目标 −0.16 到位、旧目标不复活。

**③ 安装导出**：pc 静态 `/opt/lumos` 退役 → `arm_controller.pc.in` 按安装前缀生成（验证：安装后 prefix = `.install/arm_controller` 实际路径）。头/库/配置/适配成套安装；契约头为**列出依赖**（RC_CONTRACT_INCLUDE 指向 unistackbot_algorithm install include，缺失 FATAL_ERROR 列文档）。

**④ 离线验证**：本仓唯一测试入口 `bash adapters/robot_control/run_rc_adapter_test.sh` 全部断言通过 exit=0（含新增语义断言）；原库四测试构建绿；框架 mock 回归 29/4 同基线（薄壳替换无回归）。

## 3. 命名分层（用户裁决，头注固化）

ControlAlgorithm = 通用算法接口 / AlgorithmHost = 通用运行宿主（框架侧，待 D3-H1）/ `core::ArmController` = 原算法库（数学实现未重写；公开出口与生产元数据有增量）/ `ArmControllerAdapter` = 本仓适配实现。

## 4. 已知边界（如实记账，文档同步）

- 注册 TU 因头内 inline 实现自携带类代码副本（弱符号去重，行为一致）；robot_control_adapter.so 主要供独立构建测试消费；如需框架强链接适配库，后续把实现拆出头部（记账不阻塞）。
- mos bool 不分类拒因 / target_reached 恒 false / fields↔bindings 并行表 / EE 四元 [x,y,z,w] / kJointServo 全 14 轴 / 笛卡尔需域内锚姿态——见集成文档"已知边界"。

## 4b. 审阅版小修（2026-11-05，审核指出的明确遗漏）

- **规划受理漏推进代次**：kJointPlan/kCartesianPlan 成功分支提前返回跳过 `command_epoch_` 递增——已补（两分支各推进一次，拒绝不推进），测试断言：规划受理后 epoch +1、拒绝后 epoch 不变。
- **内部失效停与宿主停止事务明确关联**：观测失效触发的停止无宿主事务号（echo 不绑定 tx），以**代次推进 + 事件 code=5**（subject_seq=代次，detail 标 "no host tx"）交付，不冒充事务回执。
- 措辞修正：报告/头注"算法数学零改动"→"**数学实现未重写**（公开出口与生产元数据确有增量）"。
- 修后本仓测试全断言通过 exit=0。

## 5. 待维护者确认（文档"维护者重点确认"节）

模型缩减范围、腰/头几何同步语义、初始化与模式切换顺序、参考/停止出口一致性、规划结果与真实到位区别。宿主集成（D3-H1 步3/4）顺延，不受本批阻塞。

## 6. 执行命令

| 命令 | 结果 |
|---|---|
| `cmake -B .build … -DRC_BUILD_ADAPTER=ON -DRC_CONTRACT_INCLUDE=…` + build + install | BUILD_OK（含原库四测试 + 适配 + 测试目标） |
| `bash adapters/robot_control/run_rc_adapter_test.sh` | 全部断言通过 exit=0 |
| `colcon build --packages-select unistackbot_algorithm_solvers`（框架薄壳） | 绿零警告，类符号/链接新前缀核对过 |
| `verify_robot.sh mos_p20` | PASS=29 FAIL=4 同基线 |
| 安装后 `lib/pkgconfig/arm_controller.pc` | prefix = 实际安装位 ✓ |
