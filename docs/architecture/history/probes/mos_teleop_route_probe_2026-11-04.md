# MOS遥操作路线复核：SDK_V2与旧teleop仓库

日期：2026-11-04。触发：用户补充teleop_app和teleop_controller应已不用。本次只读检查MOS参考工作区、融合工作区、已存在的本地Git引用与提交历史；未fetch、未切分支、未构建、未启停程序、未访问机器人。

## 1. 结论与本批路线

**对于本批采用的mos_sdk/SDK_V2，teleop_app和teleop_controller已经退出源码构建依赖与遥操作调用链。** 用户补充与当前源码、历史替换记录及SDK遥操作说明一致。本批不迁移这两个旧仓库，也不再把“两条遥操作路线二选一”列为实现阻塞。

遥操作复用源固定为mos_sdk@SDK_V2/c54fc11的src/teleop模块与对应配置，算法继续使用配套arm_controller，输入使用配套remote_hal。融合运行时由新产品桥与新硬件后端承载；不能直接运行原SDK示例作为新链验收，因为原MosController仍会创建原HAL。

本地旧仓库保留供维护者/历史对照，排除本产品的构建、运行和发布依赖。没有据此证明所有历史机器人均已停用旧程序，也没有在仓内找到统一的全线退役声明；现场入口与实际加载库仍作为部署配置追溯项记录。

## 2. 当前依赖的直接证据

| 检查项 | 已读到的事实 | 含义 |
|---|---|---|
| mos_sdk/CMakeLists.txt:27–34 | 依赖mos_hal、mos_log、arm_controller、chassis_controller、gripper_controller、remote_hal | 无teleop_app/teleop_controller依赖 |
| mos_sdk/CMakeLists.txt:54–59 | control_manager.cpp、teleop_manager.cpp直接编入mos_sdk共享库 | 新遥操作业务在SDK内部 |
| mos_sdk/mos_sdk.pc | Requires列含arm_controller与remote_hal，无两个旧仓 | pkg-config公开依赖同样已切换 |
| mos_sdk/src/mos_sdk.cpp:1776–1827 | startTeleop创建sdk::teleop::TeleopManager；update/stop经该实例路由 | SDK内部遥操作入口已连通 |
| mos_sdk/example/cpp/mos2/example_teleop.cpp | RemoteHal→startTeleop/updateTeleop/stopTeleop | 示例消费SDK接口，不消费旧应用 |
| arm_controller/CMakeLists.txt:12–18 | 自编译WbcSolver/规划模块，不依赖teleop_controller | 新臂算法没有绕回旧库的构建依赖 |
| UniStackBot构建/launch清单搜索 | 未发现teleop_app/teleop_controller构建或启动依赖 | 当前融合没有必要补入这两个仓 |

直接源码入口：[SDK构建清单](/home/work/project/git_project/mos/mos_sdk/CMakeLists.txt)、[SDK遥操作模块](/home/work/project/git_project/mos/mos_sdk/src/teleop/teleop_manager.cpp)、[SDK入口](/home/work/project/git_project/mos/mos_sdk/src/mos_sdk.cpp)、[遥操作示例](/home/work/project/git_project/mos/mos_sdk/example/cpp/mos2/example_teleop.cpp)。

## 3. 替换过程有提交证据

以下提交均已通过merge-base --is-ancestor核实在当前SDK_V2历史中：

1. **7b2097f，2026-07-14**：CMake依赖从teleop_controller改为arm_controller，并移除当时的src/control_manager.cpp构建项。这是旧控制实现退出SDK依赖的直接差异，不只靠提交日期推断。
2. **2863aca，作者日期2026-08-04、提交日期2026-08-18**：新增src/teleop/control_manager、teleop_manager、control_mode及业务接口、示例、测试和配置。作者日期与合入日期分开记录。
3. **a3593e9，2026-08-18**：合入zcl/add_teleop到SDK_V2；其后该模块仍有腰映射、精细模式、实测FK、末端和MOS_TYPE配置等更新。

复验示例：

```bash
git -C /home/work/project/git_project/mos/mos_sdk show 7b2097f -- CMakeLists.txt
git -C /home/work/project/git_project/mos/mos_sdk show --stat a3593e9
git -C /home/work/project/git_project/mos/mos_sdk merge-base --is-ancestor a3593e9 SDK_V2
```

## 4. 为什么旧仓库仍然看起来能运行

| 仓库 | 本地当前引用 | 最近提交日期 | 保留的旧链 |
|---|---|---|---|
| teleop_app | feature/dexterous-hand-teleop / 82b0e7e | 2026-08-19 | mos_p20_wbc→teleop_controller；包teleop_app2 |
| teleop_controller | main / 741a02e | 2026-06-12 | 旧WBC/IK库；缓存分支dev/mk在2026-08-11仍有提交 |
| mos_sdk | SDK_V2 / c54fc11 | 2026-10-16 | SDK内部teleop→arm_controller |

旧teleop_app还保留完整构建与启动脚本。bin/start_remote_control.sh会启动/opt/lumos/bin/mos_p20_wbc；它能证明旧启动路径存在，不能证明现场还在执行。不要在本次新链启动中复用该脚本。

**分支陷阱**：mos_sdk/main停在2026-06-03，仍依赖teleop_controller；SDK_V2才包含上述替换。只读main或旧README容易得到与本批相反的结论。当前本地远程引用未经刷新，提交日期也不能用来断言服务器上没有后续更新。

SDK的docs/teleop_guide.md提供/opt/lumos/examples/mos_sdk/python/example_teleop.py入口，且说明了SDK与remote_hal配套；其中zcl/add_teleop分支名已经被当前SDK_V2合入历史覆盖，实际接入仍按固定SHA和接口对账，不盲用过时分支指引。

## 5. 对先前报告的更正

S0报告把teleop_app分支称为“生产活跃”，依据仅为分支存在、源码可构建和最近提交。该证据只能证明存在一条历史实现，不能证明生产部署或目前使用情况；先前措辞过强，应撤回。

“两个实现曾存在且算法不同”仍是源码事实；“实机必需在两者之间继续选线”不再是当前设计前提。用户新补充与本次依赖/历史证据共同支持本批固定SDK_V2复用路线。现场只读检查保留，用于确认脚本、版本、配置和加载库，发现旧入口时按部署遗留项处理。

## 6. 给GLM的执行增量

1. 不克隆到融合构建集合、不构建/改造/发布teleop_app和teleop_controller；保留参考仓库现状。
2. 从SDK_V2复用src/teleop/control_manager.{h,cpp}、teleop_manager.{h,cpp}、control_mode.hpp及匹配配置/测试。按用户最新薄SDK方案保留在原mos_sdk仓，通过MosController内部后端适配连接robot_control；不复制到另一仓形成第二份业务，不引入第二个HAL拥有者，见[多进程设计](../discussions/mos_robot_control_process_design_2026-11-04.md)。
3. 继续配套remote_hal的mode/真实输入时间，完整ArmController观测与生命周期，以及arm_lift权限/腰rate=0语义；不将SDK内部TeleopManager误认为已退役的teleop_controller库。
4. 原执行单A/B批的状态、停止、新鲜度、完整反馈与授权问题不受此次路线澄清影响，仍先关闭；C批不再等待SDK/旧应用选线讨论。
5. 部署前只读记录当前启动命令和加载库即可；旧deb安装存在不等于正在使用，进程未运行也不等于服务将来不会启动。核对发现旧脚本后明确替换入口，不自行执行其start/stop脚本。
