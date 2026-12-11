# 执行入口历史归档（2026-11-05）

本文件仅保存原文，不作为待办或门槛。当前入口为[执行计划v1.1](../plans/robot_control_execution_plan_v1.1.md)及[状态表](../plans/robot_control_execution_status.yaml)。

## 原CLAUDE推进段

````markdown
## 当前架构定档与后续计划（2026-11-04，优先于历史推进顺序）

- **2026-11-05 JSB首批收口，主任务转EEB**：按[计划§5.6](docs/architecture/robot_control_execution_plan_v1.0.md#56-jsb接缝收口与eeb执行范围2026-11-05)。预分配与profile前置检查已源码核实；mock29/4及四态结果引用执行方，当前脚本仅3关节抽样，报告别写26逐项断言，不为此重跑全矩阵。EEB加require_feedback_health（默认false/UDP显式true），按名分别映射position/valid/stamp，缺接口拒绝，失效/重复旧输入不生成新FK观测，恢复续发；保留/ee_state，mock兼容，非RT预分配。不要按旧待办重复返工JSB，也不扩D1/全后端/idle范围。

- **2026-11-05 D2-R4续接顺序**：[执行计划§5.5](docs/architecture/robot_control_execution_plan_v1.0.md#55-接缝修复后首次运行的顺序2026-11-05)。UDP独立参数覆盖/漏配检查前移认可；先修JSB骨架初始化顺序（当前在names_.clear后、URDF解析前预分配=零长，update将越界），补四态前三态真实断言与失败汇总。再跑mock→四态→EEB最小接入及相关验证，及时写实际报告；不执行全局pkill清场草稿，不扩验收范围，不重开D1。

- **2026-11-05 JSB健康通路已接通，下一步EEB**：按[执行计划§5.4](docs/architecture/robot_control_execution_plan_v1.0.md#54-jsb健康通路审核及eeb最小接入2026-11-05)推进。随下一批修健康消息configure预分配/header.stamp、UDP开mock关的真实节点参数覆盖、cleanup健康资源；漏配检查仍需移至master前，stamp重配置零；三处debug工具target误拼名恢复。四态脚本目前偏观察打印，补失败出口和同次arms权限+腰反馈证据，清理限自有PID。EEB只接FK链健康输入和无效时不生成新观测，D1尾项/全部后端/idle不前置，不把旧WBC加载失败扩大为本批主任务。

- **D2-R3最新范围**：[执行计划§5.3](docs/architecture/robot_control_execution_plan_v1.0.md#53-d2-r3局部修正复核与jsb最小接入)。腰依赖/valid重配清零已认可；JSB/EEB未消费不标完成。当前stamp_未定容却导出/写入，先on_init assign并configure fill；profile漏配return ERROR仍在master_->start之后，要前移。随后只接JSB健康伴生发布：保留三字段JointState路径，另建valid/stamp命名索引，参数默认off/MOS UDP显式on，可用已安装control_msgs/DynamicJointState；源stamp为本机steady接收秒，不能当ROS stamp。四态链过后再接EEB，不扩为全框架返工。

- **D2-R2本批接收，进入反馈发布层**：独立xacro/静态核对arms=14轴、arm_lift=15轴；未知组/关节反向校验已在master前，feedback_valid在on_init定容并导出。按[执行计划§5.2](docs/architecture/robot_control_execution_plan_v1.0.md#52-d2-r2审核与反馈发布层下一批)继续JSB/EEB有效性及源时间消费，仅打通一条UDP反馈链；顺手补arms依赖body_joint、on_configure清零valid、无profile且非legacy时master前实际返回ERROR。当前源码漏配仅日志ERROR后仍SUCCESS，不能写已拒启。D1尾项不重开，D3依赖/idle执行仍待接入，不一次补齐所有功能。

- **D2首批接缝认可，继续框架实现**：profile→RobotSystem::write已接，read不按motion过滤；静态核对15个允许关节均在26关节声明中。下一批按[执行计划§5.1](docs/architecture/robot_control_execution_plan_v1.0.md#51-d2首批审核与下一批范围)：统一profile/1（当前内嵌groups及observations等字段与定稿不一致），补未知关节/组在master启动前拒绝，bringup传入可选profile，然后贯通反馈valid/源时间。依赖/idle YAML目前仅声明，控制器资源认领尚未贯通；RR轮缺项保留。不要为首批接缝补齐所有后续能力，也不重新阻塞D1尾项。

- **用户最新范围澄清：先搭框架，逐模块接入验证**。D1基础搭建范围收口，可以进入D2配置/反馈源码实现；不继续以完整ABI工具/隔离Finalizer/全仓并发验证阻塞无依赖开发。已发现问题不作已修声明，按[执行计划§1.1](docs/architecture/robot_control_execution_plan_v1.0.md#11-d1尾项的承接阶段)承接：摘要/实际指纹和RuntimeContext在D3实际接入时处理，完整ABI/容器矩阵在D5正式冻结/部署候选前验证，组件测试随D2改动完成。下方历史“D1全部关闭才进D2”门槛失效；原功能、接口兼容、权限/反馈及上机条件不因范围调整自动算通过。

- **D1-R3最新审核**：[定点补修复核](docs/architecture/interfaces/d1_r3_acceptance_review_2026-11-04.md)。Q3来源核对/Q4重init/正式组件两测试认可；仍有三处实现缺陷：安装JSON写字面量`${_sha_hex}`，ABI宏探针遗漏目标实际选项，reaper在真实join前归还配额；内部钩子测试尚缺hook_entered确认。只按本轮具体项补修并同步报告/两目录入口；旧libTRUE.so和旧三字段比较已修不重复立项。D2资产盘点可并行，D1未整体结项；容器/正式ABI冻结继续后移。

- **D1 T1～T6最新验收**：[收尾交付复核](docs/architecture/interfaces/d1_t1_t6_acceptance_review_2026-11-04.md)。正式契约安装消费/arm候选库可复现/原seq竞争已认可；D1尚未整体结项：正式helper安装仍PENDING且T5脚本另行补写，正式宿主漏ABI维度拒载；重init未清seq_atomic，完成reaper滞留不受配额约束；BUILD_INTERFACE与配置/运行库来源约束待补。只修本轮列明缺口，D2配置盘点可并行；旧“契约未落位”等条目按最新结果视为历史，不重复返工。容器与正式ABI冻结仍后移。

- **D1其余收尾范围**：[契约、依赖与包归属收尾计划T1～T6](docs/architecture/interfaces/d1_completion_scope_and_plan_v1.md)。正式control契约/纯target尚未落位；工作区arm仍20eba4e+3文件修改，正确候选a246228须隔离整理；源码头与旧ac_install库须绑定同源。完成正式契约导出、正确依赖前缀、ABI构建工具与独立安装消费；不将D3生产宿主/完整IDL或D4薄SDK提前列为D1门槛。容器复验与正式ABI冻结仍后移。当前组件缺陷另按紧随条目的补丁审核关闭。

- **D1 FIX-0～FIX-5最新审核**：[补丁审核与定点补修](docs/architecture/interfaces/d1_fix_patch_review_2026-11-04.md)。组件/四模块补丁已落工作树，但暂不整体验收：seq绕过持槽实测TSan exit=66；Serial/CANFD聚合漏Unknown且重启缓存需复位；Finalizer健康路径误报超时，常驻服务自主收尾证据待补。认可已修ABI判据及真实DSO证据，不重复旧问题；按新审核R1～R4定点修复，暂停D2生产迁移。容器仍后移至正式ABI冻结/部署候选前，不阻塞本批宿主补修。

- **当前修复执行单**：[D1修复执行单v1](docs/architecture/interfaces/d1_repair_execution_plan_v1.md)。GLM按FIX-0～5执行：基线保护→ABI判据→快照所有权/身份→Finalizer自主回收→common及三主站/JointStream独立补丁→宿主回归。容器验证后移到正式ABI冻结/部署候选前，不阻塞当前开发，不要求立即改Docker权限。本助手本轮仅交计划，未修改控制代码。
- 当前设计入口：[总体架构定档基线v1.0](docs/architecture/robot_control_architecture_baseline_v1.0.md)和[执行计划v1.0](docs/architecture/robot_control_execution_plan_v1.0.md)。总体边界已收口；具体C++布局、内部IDL与schema先进入D0详细设计，不据旧待审表重新选择总体分层。
- D0-R2已审核，**结构有条件收口，可进D1-A隔离基础验证**，以[R2验收及D1范围](docs/architecture/interfaces/d0_r2_acceptance_and_d1_scope_2026-11-04.md)为准。按正文整组CAS等勘误落最小契约/ABI演示与隔离并发验证；不动现役控制行为、不连真实设备。ABI正式头摘要待D1-A通过；旧D0暂停标记仅作历史，不重开总体架构。
- D1-A交付后复核为**部分通过**，详见[D1-A复核与D1-B安排](docs/architecture/interfaces/d1a_review_and_d1b_plan_2026-11-04.md)。ABI正例实测exit=1且头摘要自比；v4去组件抑制实测TSan race/exit=66；v5 detach/Registry/配额验证未闭合。先修隔离验证；D1-B容器/包归属盘点可并行，正式ABI冻结与D2仍等待。禁止把TSan组件白名单当内存安全证明。
- 上条为旧版复核。**d1a_fix最新结论**见[新修复批复核与组件补丁准入](docs/architecture/interfaces/d1a_fix_review_and_component_patch_2026-11-04.md)：旧自比/计数已修；新ABI expect_reject未参与判定、库篡改未还原；新三缓冲实测payload=4/seq=1；Finalizer最后引用/真实DSO证据待补。批准独立原型修正→common→各读写调用方补丁，待隔离回归再合入；Docker由本机有权限操作者复验，不自动usermod。架构不重开，不将已修旧问题重复立项。
- D0五稿已交付并经修订，不再作为“下一批先交”的任务；最新安排按上方D1修复执行单。现场证据F0可独立安排，不把需要运动的确认称为只读采集。生产宿主/SDK等后续迁移和实机仍按分阶段计划，不混入本批组件修复。
- 原MOS各仓维护私有配置，一个部署入口装配；完整反馈含有效性/来源时间贯穿算法，profile只决定控制权限。保持原SDK/绑定/ROS消息身份，统一一个ControlAlgorithm入口，不复刻原算法规划/停止。
- 实施按D0→D1→D2→D3→D4→D5→D6→D7依赖推进；新执行单取代旧“当日执行单”顺序。用户与方案负责人审核，GLM执行并按代码完成/本地通过/已部署/实机通过分栏报告。
- 运动顺序：手臂→腰部→底盘→全身→全量；原MOS双臂当前按原子组，严格单臂未验证不开放。旧仓、dirty改动、补丁和历史成绩保留，不因定档升级验证状态。


````

## 原接口索引

````markdown
# robot_control接口评审入口

当前状态：D1基础搭建范围收口；JSB首批健康接缝收口，下一批主任务为EEB健康输入与FK发布门控。正式ABI、部署与实机尚未通过。

**当前执行入口：[计划§5.6](plans/robot_control_execution_plan_v1.0.md#56-jsb接缝收口与eeb执行范围2026-11-05)**。认可预分配顺序/漏配检查修正，mock与四态成绩引用执行方报告；当前自动验证是三关节抽样，勿写成26关节逐项断言。EEB直接按名读取链内position/valid/stamp，UDP开启/mock关闭，失效不生成新FK，恢复续发，保持/ee_state接口。

**当前续接入口：[执行计划§5.5](plans/robot_control_execution_plan_v1.0.md#55-接缝修复后首次运行的顺序2026-11-05)**。健康消息骨架必须在URDF解析后初始化，当前在空names_上预分配会导致update越界；四态前三态目前只打印，须真实影响失败出口。先局部修正并运行已有链，不新增验收范围。

**2026-11-05当前安排：[执行计划§5.4](plans/robot_control_execution_plan_v1.0.md#54-jsb健康通路审核及eeb最小接入2026-11-05)**。认可状态通路进展；正常/断流/恢复值为执行方报告，本轮审源码/日志未重跑清场脚本。先修健康消息结构与ROS发布时间、UDP/mock开关覆盖，补小范围可失败的四态脚本；EEB只接健康输入/FK门控，不扩整套产品验收。

**当前最小执行范围：[执行计划§5.3](plans/robot_control_execution_plan_v1.0.md#53-d2-r3局部修正复核与jsb最小接入)**。保留JSB原三数据字段，健康索引与伴生发布单独增加；参数门控，只跑一条四态链，EEB随后接。stamp必须on_init定容，profile漏配检查必须实际位于master启动前。

**D2-R2当前安排：[执行计划§5.2](plans/robot_control_execution_plan_v1.0.md#52-d2-r2审核与反馈发布层下一批)**。两套xacro独立展开及14/15轴校验通过；下一批以JSB/EEB健康/源时间消费为主，顺手补arms腰观测依赖、configure清零valid、漏配profile实际拒启。无需一次补完全部D2/D3能力。

**D2首批历史安排：[执行计划§5.1](plans/robot_control_execution_plan_v1.0.md#51-d2首批审核与下一批范围)**。其中组引用、反向校验和启动配方选择已接收，不重复返工；后续以§5.2为准。

**当前推进依据：[执行计划§1及尾项承接表](plans/robot_control_execution_plan_v1.0.md#1-顺序与阶段门槛)**。先搭框架，再按模块接入并验证；不要求D1一次性完成产品化和全部隔离验证。下方审核发现仍是问题事实，其旧“阻塞D2所有开发”结论不再作为当前推进门槛。

**最新审核：[D1-R3定点补修复核](d1_r3_acceptance_review_2026-11-04.md)**。干净安装JSON仍为字面量`${_sha_hex}`；实际ABI=0的库被盖为ABI=1，隔离摘要错误后宿主放行并发生加载符号错误；release到done窗口可让配额1积累4个reaper。Q3来源核对、Q4重init及两组件测试认可；先修本轮三处实现与内部hook握手，D2资产盘点可并行，容器继续后移。

**上一轮审核：[D1 T1～T6收尾交付复核](d1_t1_t6_acceptance_review_2026-11-04.md)**。部分问题已在R3修正，当前认可范围及剩余项以上方最新审核为准，不重复旧libTRUE.so、三字段比较或重init问题。

**上一轮审核：[D1 FIX-0～FIX-5补丁审核与定点补修](d1_fix_patch_review_2026-11-04.md)**。其中原seq竞争、Unknown聚合及健康完成旗标已修；本轮认可范围与剩余项以上方最新审核为准。下列旧版失败记录仅供历史追溯。

**D1其余收尾范围：[契约、依赖与包归属收尾计划](d1_completion_scope_and_plan_v1.md)**。已核对正式契约尚未落位、工作区arm仍为20eba4e、源码头与预编译库混用；按T1～T6完成正式导出、正确基点装配及独立安装消费，不把D2/D3/D4实现提前塞进D1。容器与正式ABI冻结仍后移。

**当前执行入口：[D1修复执行单v1](d1_repair_execution_plan_v1.md)**。按ABI判据→快照→Finalizer→common/三主站/JointStream补丁→宿主回归推进。容器验证后移到正式ABI冻结/部署候选前，不阻塞当前开发，不要求现在改Docker权限。此前阶段状态为历史记录。

当前入口：[总体架构定档基线v1.0](../design/robot_control_architecture_baseline_v1.0.md)与[执行计划v1.0](plans/robot_control_execution_plan_v1.0.md)。总体边界不再以早期草案的待审状态反复选型；具体ABI正式头摘要待D1-A验证后冻结。

**最新D0-R2验收：结构有条件收口，可进入D1-A隔离基础验证。** 见[R2验收、最小勘误与D1范围](d0_r2_acceptance_and_d1_scope_2026-11-04.md)。整组CAS等勘误已写入正文；先验证契约/ABI、终态交付、快照与退出假设，不启动现役控制迁移或实机。ABI摘要尚未正式冻结。历史见[D0首审](d0_review_2026-11-04.md)及[R1二审](d0_r1_second_review_2026-11-04.md)。

**最新D1-A复核：部分通过，ABI/快照/Finalizer尚未验收。** 见[D1-A复核及D1-B安排](d1a_review_and_d1b_plan_2026-11-04.md)：独立复验ABI正例exit=1、无组件抑制的v4 TSan exit=66；先修隔离验证，D1-B容器环境/归属盘点可并行，正式ABI冻结及D2迁移等待。

**修复批最新复核**：[新修复批复核、Docker执行人及独立组件补丁范围](d1a_fix_review_and_component_patch_2026-11-04.md)。旧ABI自比等错误已修；新三缓冲仍有确定性帧身份反例，新ABI判据仍误报成功，Finalizer独立收尾证据待补。批准独立组件修复批，不将当前原型直接落位；容器由本机有权限操作者复验，不改账户组。

最新结论见[R-01～R-12架构收口评审](architecture_review_r01_r12_2026-11-04.md)：总体边界可按修正稿提交定稿；原收口建议涉及实时生命周期、ABI、故障权限和能力证明的错误不能原样进入实施单。

执行方修正版的后续意见见该文[第6节](architecture_review_r01_r12_2026-11-04.md#6-修正版回报的二次复核)：限定跨HAL参考证据，补齐观测有效性、保护输出、激活准备以及缓存过期语义；总体分层保持不变。

配置维护分工见[配置归属与装配方案](configuration_ownership_and_composition.md)：原MOS分仓配置的实际加载方式、原维护仓与robot_control责任、单入口引用以及覆盖/版本规则。

1. [接口评审稿 v0.1](robot_control_interface_spec_v0.1.md)：统一审核入口，覆盖SDK通信、单一算法契约、新机型接入、部分部位配置以及总线/协议/状态机/关节绑定。第13节是逐项待审核清单。
1a. **D0五件详细契约（2026-11-04 交审，未写代码）**：
   [算法契约布局与ABI](control_algorithm_contract_v1.md)（五方法签名/固定布局载荷/原子组/sidecar清单+创建前检查）；
   [内部ROS API](robot_control_ros_api_v1.md)（robot_control_interfaces包归属/12接口字段级草案/QoS/回执映射与future终结/错误映射表）；
   [生命周期与权限](lifecycle_and_safety_contract_v1.md)（四层状态分离/CM回调边界/两阶段激活/停用D1-D5/停止四阶段/权限公式执行点/观测失效传播）；
   [配置schema](robot_configuration_schema_v1.md)（五文件族归属/topology通用词汇与双总线样例/profile/deploy白名单/config_digest）；
   [迁移与测试清单](migration_change_list_v1.md)（按仓改动面/原补丁去向/接口承接者/首批修复五项定位/测试→验收ID映射/共存互斥）。
   **D0-R1 修订（2026-11-04 第二轮，仅文档）**：五件已升 v1.1 关闭首轮审核 D0-R01～R10——逐项对照与跨文档字段表见 [d0_r1_revision_notes](d0_r1_revision_notes.md)（审核单=[d0_review](d0_review_2026-11-04.md)）。
2. [MOS SDK外部源码基线](mos_sdk_external_baseline_c54fc11.md)：固定SDK_V2/c54fc11的完整公共头、Python绑定、19份IDL和外部ROS实体索引；用于核对必须保留的业务接口。
3. [机器可核对的基线JSON](mos_sdk_external_baseline_c54fc11.json)：实体、来源Git对象和文件SHA-256。快照不是ABI或运行兼容性通过报告。

已确认的总体要求见[总体架构讨论稿](discussions/robot_control_architecture.md)；外部完整保留的硬条件见[兼容性约束](../interfaces/mos_sdk_external_compatibility_contract.md)。此前接口讨论中的内部名字/结构如与评审稿不同，汇总到评审稿审核，不并行维护多个实现口径。

审核顺序：外部兼容与唯一拥有者→内部ROS契约和回执→统一算法生命周期→部位/profile与总线绑定→新机型改动预算→待定项及实施批次。

````
