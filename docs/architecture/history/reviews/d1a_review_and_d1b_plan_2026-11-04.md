# D1-A验收复核与D1-B安排

> 历史评审记录，不作为当前任务。返回[当前规范](../../interfaces/README.md)或[当前执行](../../plans/README.md)。

日期：2026-11-04。审核对象：[隔离报告](/home/work/d1a_verify/report/d1a_report.md)、脚本、原型源码和日志。

**结论：D1-A部分通过，尚不能整体验收或冻结ABI。** 原架构与D0收口不变；本轮问题在验证实现/证据，不重开文档设计。D1-B环境盘点可并行，正式组件落位、ABI冻结及D2控制迁移等待下面阻塞关闭。

本轮只读源码/日志并独立运行两个既有离线二进制；未重跑会重建隔离目录的run_demo.sh，未改隔离代码或现役控制代码，未接设备。

## 1. 可以接收的部分及证据范围

| 项 | 本轮判断 |
|---|---|
| 来源/环境清单 | 接收为主机侧盘点；尚不能替代lumos-dev容器的指纹与运行库核对 |
| 四件契约头/类型约束 | 接收为可编译的候选布局和本地消费冒烟；不等于安装导出/独立find_package已验证 |
| v1整组CAS | 接收为该替身的竞争/序号/溢出验证；不升级为真实控制周期或完整宿主已通过 |
| v2同步入账 | 接收为该单线程替身的容量、顺序和幂等验证；仍需真实契约载荷接入时验证 |
| v3墓碑/缓存 | 接收为单会话简化替身的部分分支验证；保护请求在测试中直接Accept，不证明身份校验或完整保护链 |
| v4 | 确认组件存在缺陷；“TSan零报告/暂存模式恒安全”不能接收 |
| v5 | 独立watchdog的概念演示可保留；所有权/配额/无detach验收不通过 |
| ABI | 能发现并创建最小插件的冒烟成立；匹配检查和整套成功/拒绝验收不通过 |

## 2. 阻塞B1：ABI比较自证，且正确路径实测退出1

位置：[abi_host_demo.cpp](/home/work/d1a_verify/contract/abi_host_demo.cpp:97)。

- 正常模式下`expect_hdr = sc_hdr`，再比较`sc_hdr == expect_hdr`，并未使用宿主独立指纹。前面计算的contract_digest没有参与比较，且只指一个头/路径也不对应安装头族。
- 工具链只判断compiler字符串包含gcc，没有核对架构、实际编译器版本、stdlib及关键ABI选项。
- 构造前-1表示尚未载入，不是计数器实际值；-1→1不能直接断言after==before+1。当前代码打印PASS后返回1。
- 拒绝分支总返回0，没有区分“预期正确却被拒绝”和“预期错误且正确拒绝”；会掩盖错误。

独立复验（仅运行现有演示，不重建）：

```bash
env AMENT_PREFIX_PATH=/home/work/d1a_verify/contract/install:/opt/ros/humble \
  LD_LIBRARY_PATH=/home/work/d1a_verify/contract/install/lib:/opt/ros/humble/lib \
  /home/work/d1a_verify/contract/build/abi_host_demo /home/work/d1a_verify/contract/install
```

观察：`check: abi=1 hdr=1 lib=1 cc=1`、打印PASS及`constructions -1 → 1`，**进程退出码1**。因此当前带set-e的run_demo.sh会在该处退出，不能把整套演示视为成功。

修复验收：宿主使用构建时独立嵌入的完整契约头指纹；sidecar来自插件自己的构建与最终安装库。正例必须真实创建一次且exit=0；分别篡改ABI、契约头、库字节、架构/工具链和关键ABI选项的负例须在创建前拒绝，错误结果令测试非零退出。载入状态和构造计数分开记录，不用-1参与算术。拒绝路径和正确路径均有完整日志。

## 3. 阻塞B2：快照内部有真实竞争，且现役命令读者忽略失败

位置：[run_tests.sh](/home/work/d1a_verify/run_tests.sh:23)、[抑制文件](../../../../unistackbot_common/sp_latest/tsan_suppressions.txt)、[快照实现](../../../../unistackbot_common/sp_latest/dynamic_sp_latest.hpp:97)。

TSan使用`race:dynamic_sp_latest.hpp`抑制整个被测组件，故“白名单外零报告”不能证明组件无竞争。暂存只隔离调用方的持久值，不能消除内部普通槽被并发读写的竞争；事后检查序号也不能补上槽位访问的同步。C++数据竞争涉及未定义行为，不能靠改注释或忽略值将其变成安全实现。[标准工作草案](https://eel.is/c++draft/intro.races)

本轮无组件抑制复验：

```bash
env TSAN_OPTIONS=halt_on_error=1:exitcode=66 setarch x86_64 -R /tmp/v4_tsan
```

实际**退出码66**，报告同一槽的publish第97行写与read第138行读存在data race。该结果针对已有v4二进制和当前组件，不是新写的控制测试。

调用方范围也需勘误：[UdpMaster TX](/home/work/project/git_project/UniStackBot_ws/src/UniStackBot/unistackbot_hardware/udp_board_master/src/udp_master.cpp:482)直接把read目标设为cmd_rx_并忽略返回值；失败时目标可能已变，随后继续消费。take_state和RobotSystem的失败早退只能说明这些路径未采纳失败结果，不能概括全部现役读者安全，也不能消除组件内部竞争。

修复验收：实现具备明确槽位所有权/同步的无数据竞争快照，或使用满足同一RT约束的已验证方案；按SPSC/多读者实际用途安排通道。无该组件race抑制运行TSan；验证失败不发布、不刷新身份、写者追上读者和所有调用方的返回值/暂存处理。修改同步而非只改注释。现役命令路径修复要单列受影响文件和回归范围，不能混入ABI演示提交。

## 4. 阻塞B3：Finalizer替身没有验证承诺的所有权和配额

位置：[v5_finalizer.cpp](/home/work/d1a_verify/tests/v5_finalizer.cpp:17)。

- RuntimeContext析构和main主动detach，违背已定“不detach、不析构仍运行上下文”的规则；detach不等于移交给Registry。
- all容器未登记实际上下文，reaper捕获ctx和pool的this，未证明pool/Registry可以安全越过外部生命周期，也未证明常驻库/算法库真的被持有。released只是布尔标志，无实际库句柄释放验证。
- 线程在RuntimeContext构造时已经启动，配额检查却放在deactivate；suspended又只在超时后增加。可以在首个deadline到达前放入多于M个上下文；所谓“第三个被拒绝”实际已经启动第三个线程。

修复验收：Registry在创建/启动前原子预留运行上下文配额，登记实际对象、线程和库句柄；并发满载拒绝必须发生在线程启动前。watchdog与join执行者分离。测试用可控阻塞：证明超时和保留后再解除阻塞，所有模块/reaper/watchdog均join，无detach、无悬空pool/控制器this。用实际库卸载/析构计数证明保留与最终释放，而非仅设置released=true。真正永久不合作的场景可在子进程中测试，退出测试进程不等于完成安全库卸载。

## 5. 待补B4：独立安装消费验证

位置：[CMakeLists.txt](/home/work/d1a_verify/contract/CMakeLists.txt:7)。

consumer与契约在同一个CMake工程、直接include源码目录；当前没有安装头族、export target及Config包文件。因此已验证“头可编译/consumer不链接KDL”，尚未验证正式纯导出和安装后独立消费。

D1-B补一个真正独立源码目录/构建树的消费工程，只通过安装前缀find_package和导出target使用契约。编译命令不指回生产者源码或相邻包；配置和链接依赖均不传递FK/KDL。检查脚本须发现依赖就失败，不能只是grep打印数量后仍返回成功。占位ament索引只作演示，不代替真实包导出。

## 6. 下一批执行安排

1. **D1-A修复，仍在隔离目录**：关闭B1、B2替代快照验证、B3及其原测试的失败断言；报告精确退出码与原始日志，不用PASS字符串替代结果。
2. **D1-B可并行环境/归属准备**：lumos-dev内记录镜像ID/摘要、编译器/stdlib ABI宏、运行库路径/Build ID、依赖前缀及包归属；保留dirty改动，不混合提交。
3. **D1-B正式落位前**：A修复验收通过，完成B4安装后独立消费；快照组件修复及全部受影响调用方作为独立补丁审核/回归，不把孤立原型原样复制为生产实现。
4. **冻结门槛**：容器内正反ABI矩阵、独立消费、无关键竞争抑制的验证、Finalizer无detach与配额前置证明齐备，才冻结ABI=1的实际头摘要/工具链指纹。
5. D2硬件/控制迁移、真实HAL握手和上机仍不开始；F0只读证据采集继续独立。

## 7. 报告口径修正

保留原报告作为执行记录，增加勘误：TSan仅v1/v4被运行，v4带组件抑制；本轮无抑制复验确有竞争。ABI打印PASS但exit=1；“计数-1→1=+1”、全部工具链严格匹配、独立安装消费以及现役调用方均安全等说法撤回或缩小。v5标为“概念部分验证，所有权/配额待修”，不列全通过。

本轮未修改/home/work/d1a_verify或控制代码，仅新增审核文档及入口状态；未提交，未访问机器人。
