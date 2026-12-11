# D1剩余契约、依赖与包归属收尾计划

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。性质：基于当前源码的范围分析与GLM执行清单，不新增主阶段，不修改控制实现。总体顺序仍为D0～D7；当前快照、主站聚合、Finalizer缺陷按[最新补丁审核](../reviews/d1_fix_patch_review_2026-11-04.md)补修。

**用户最新范围澄清优先**：当前在搭框架，不以前置完成全部验证工具及隔离原型作为下一阶段开发条件。D1基础搭建范围收口，允许进入D2；本单旧的整体验收门槛按[执行计划§1.1](robot_control_execution_plan_v1.0.md#11-d1尾项的承接阶段)分配到实际消费者与集成阶段。历史失败证据保留，不宣称已修或正式ABI已冻结。

**D1的交付目标：让后续D2/D3从可追溯的源码、正确依赖和可独立消费的正式契约开始。隔离演示通过不等于仓库已具备这些基础。容器复验及正式ABI冻结继续后移。**

## 1. 本次只读核对的事实

| 项目 | 当前事实 | 判断 |
|---|---|---|
| 契约头 | 四件候选头在`/home/work/d1a_verify/contract/`；正式`unistackbot_algorithm/control/`不存在 | 已有候选，正式落位未完成 |
| 纯导出 | 正式algorithm CMake仍整体find/export KDL、urdfdom及FK库；隔离工程才有纯INTERFACE导出 | 安装消费演示不能替代正式导出 |
| target命名 | 文档为`unistackbot_algorithm::contract`，演示消费为`unistackbot_algorithm::unistackbot_algorithm_contract` | 正式落位统一到文档名称 |
| 正确上游 | `/mos/`五仓分支/SHA符合定档基线，均clean | 来源锚可保留 |
| 工作区arm | `src/arm_controller`是`unistackbot@20eba4e`，3个dirty文件；正确上游为a246228 | 正确源仓存在，工作区迁移仍未完成 |
| 工作区chassis | `unistackbot@f4c29ed`，1个dirty文件 | 基点正确，保留补丁并登记，不重复换基 |
| 依赖装配 | solvers CMake从工作区取arm/chassis头，从MOS_DEPS的ac_install/cc_install取库，缺库可静默降级 | 头、库、资产来源仍需绑定 |
| gripper | 正确上游main@8f336cd存在；当前src无并列gripper仓 | 登记构建来源，不等于必须再复制一份仓库 |
| 包身份 | 本次rg可见源码扫描20个package名，无重复；内部robot_control_interfaces及原mos_sdk_msgs不在当前src | 仅源码扫描结论，外部overlay/安装索引仍需检查 |

工作树数量会随文档变化，不能把历史87 dirty当成本次恢复目标；本次核对主仓为92条状态记录。后续执行以实际文件清单与摘要区分A批、D1和文档，不自动清理“多出来”的文件。

## 2. 六项有边界的收尾任务

### T1：来源、补丁与包归属清单

交付一个可版本化的来源清单：每仓路径/分支/SHA、dirty补丁及未跟踪文件摘要、使用它的target、安装前缀、构建选项、依赖来源。另列逻辑robot_control归属与当前目录映射，不为完成D1移动仓库或复制第二套同名包。

| 内容 | 归属 | D1动作 |
|---|---|---|
| ControlAlgorithm四件头、版本词汇、纯导出 | `unistackbot_algorithm` | 正式落位，分离消费依赖 |
| FK工具 | algorithm内独立工具target | 保持显式链接；兼容既有target名 |
| 算法适配、pluginlib注册、原库链接 | `unistackbot_algorithm_solvers` | 确认归属及依赖入口；完整实现属D3 |
| 执行宿主、会话/账本/生命周期协调 | 控制仓controller/runtime边界 | 登记包和目标责任；生产实现属D3 |
| 总线、codec、安全机、传动解析 | 控制仓现有hardware/RobotSystem | 登记，通用配置改造属D2 |
| 物理模型/标定引用；部署/profile装配 | description；bringup | 保持资产与部署分工，具体实现属D2 |
| 内部ROS IDL | 新`robot_control_interfaces` | 确定唯一身份，建包/生成完整API属D3 |
| 外部C++/Python/ROS与mos_sdk_msgs | 原mos_sdk及其原消息包 | 冻结所有者；业务兼容改造属D4 |

旧IkSolver/WholeBodySolver/ChassisSolver现役加载器在D1保留用于隔离回归，按原D3～D5替换计划退出生产；不把“D1包无重复”误读为现在删除旧入口。D1新demo不接入产品launch。

### T2：将候选契约正式导出，分离FK依赖

落四件头`contract_version/types/algorithm/capabilities.hpp`，公共包含路径统一为`unistackbot_algorithm/control/*.hpp`；导出target统一为`unistackbot_algorithm::contract`。对照D0-R2逐项核对签名、四域枚举、观测身份、停止信封、类型化计划结果与容量，不以“能编译”代替语义一致。

明确两层依赖：只消费契约不需要查找/链接KDL；选择FK工具才引入其依赖。保留现有ROS包名及旧FK目标兼容面。推荐沿用隔离演示已验证的独立CMake Config：由同一algorithm源码包安装`unistackbot_algorithm_contractConfig.cmake`和纯target，不创建第二套ControlAlgorithm或第二个pluginlib基类包。全功能algorithm Config可保留原工具依赖，但纯Config不能include它后再次拉入KDL。

FK工具另设显式构建选项，原完整构建默认保持开启；纯契约配方关闭工具时不查找FK依赖。这样同时验证“只安装消费契约”和“从源码只构建契约”两条构建路径；它们共享同一套契约定义，不是两种算法接入方式。

验收不仅看ldd：独立消费源码只用安装前缀find_package，检查Config的查找轨迹、target的传递include/link属性以及编译命令；不得回指工作区或隔离原型目录。ldd零KDL只能证明运行链接的一部分，不能证明configure阶段没有查找KDL。旧FK消费者单独做一次构建冒烟。

### T3：正确基点与同源依赖装配

arm从a246228建立隔离适配工作树，逐项重落已有必要补丁。保留旧20eba4e工作树与三文件修改；S1A已验证补丁以存档为输入，不能直接套旧diff。主yaml/碰撞yaml与模型资产成套安装。D1验证正确候选库可构建、接口可消费及已验证模型用例；完整规划/停止适配与维护者新增观测出口属于D3。

chassis保留f4c29ed基点及现有修改；gripper登记8f336cd的构建来源；mos_log/remote_hal及Pinocchio、Ruckig、qpOASES等实际使用依赖一并记录。HAL release只作独立参考，不因整理依赖装进新硬件运行链。

为每个选中的依赖绑定同一安装清单中的头、库及配置。可使用原库已有pkg-config、CMake导出或控制仓的薄导入target，不必重写所有维护仓构建系统。MOS部署配方明确需要的模块缺失时拒绝配置；通用非MOS配方可明确关闭这些依赖，不能静默用空注册库冒充已装载。

旧回归链若必须使用20eba4e，使用单独前缀和配方，不能让a246228头与旧ac_install库混用。原env.sh保留，给新构建提供隔离环境入口；D1不强制旧WBC调用方现在兼容新完整ArmController。

### T4：把ABI演示整理为可复用构建工具

头摘要、宿主独立指纹、最终安装库sidecar、创建前核验使用同一规范。工具归契约构建辅助目录；demo/test fixture只引用正式安装头，不保留第二份手工维护的头定义。pluginlib使用真实基类包索引，撤掉演示用伪造algorithm包索引的依赖。

指纹取实际CMAKE_CXX_COMPILER、实际构建选项/标准库ABI宏与运行库来源，不用系统gcc/dpkg版本字符串代替所有信息。记录架构、契约ABI/头摘要、编译器、标准库、关键ABI选项及库摘要；布局报告含关键载荷sizeof/alignof/字段偏移。对RT载荷作必要平凡可复制断言，非RT配置不强制POD。

补compiler/stdlib及缺失/非法manifest用例；保持已有通过用例，负例单维破坏，验证器误判必须非零退出。安装后及任何strip/RPATH修改后再生成最终摘要；不得给旧头或被安装步骤修改前的库盖章。

### T5：从正式安装产物完成最小插件闭环

独立源码/构建树消费纯契约，构建一个最小ControlAlgorithm插件；独立宿主校验后经pluginlib创建并串行调用五方法。输出实际解析到的包前缀、头摘要、库绝对路径/摘要和Build ID。加载插件和回收均留在隔离测试，不创建生产控制器或接真实HAL。

至少排除旧env.sh、旧安装prefix、demo伪包索引导致的串库。复验入口使用参数化source/build/install目录，不要求固定`/home/work/d1a_verify`路径；在新的临时消费目录重做该小闭环即可，不重跑全部历史测试。

### T6：针对性验收和D1结项表

当前三项实际缺陷与证据缺口按[补丁审核](../reviews/d1_fix_patch_review_2026-11-04.md)关闭；同时提交三主站/JointStream逐通道读写者清单，区分本批已迁移、保留和未覆盖项。

正式契约/依赖变更只跑受影响构建、最小插件、纯消费/FK消费及相关回归；组件修复按其反例、无抑制并发检查、状态聚合/重启与相应离线链验证。逐条登记命令/产物/退出码/日志，不用mock29/4替代未执行的故障注入。

## 3. 顺序与结束条件

T1先确定映射；T2/T3可分别推进，T4依赖T2，T5依赖T2/T4并核对T3依赖来源。当前组件补修可独立推进；T6汇总两条工作的真实结果。保留A批和原维护仓，不stash/reset，不自动混合提交。

**进入D2的宿主门槛**：已审基础缺陷关闭；来源/包归属清楚；正式契约与工具隔离导出成立；正确上游依赖能独立构建消费；最小插件创建与ABI拒载验证成立；报告可复验。允许依赖清单中的未来D3实现项仍标待做。

**后移门槛**：lumos-dev镜像/工具链矩阵、正式ABI头摘要冻结及部署资格，仍按原约定在正式冻结/部署候选前集中完成。宿主通过可以进入D2源码开发，不宣称跨环境二进制兼容。

D1不要求完成内部全部ROS接口、生产算法宿主、薄SDK、模型配置迁移或真实设备验证；这些分别属于D2～D6。五件D0文档不重写，旧测试不无条件重做。
