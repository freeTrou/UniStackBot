# D1 T1～T6收尾交付复核

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。范围：正式algorithm/solvers构建文件、候选契约、D1-R2基础修复及`/home/work/d1a_verify/d1a_fix/report/d1_fix_report.md`。本轮只读审核、`/tmp`离线探针和文档更新，不改控制代码、不提交、不连接硬件。

**结论：正式落位取得实质进展，仍不接受“T1～T6全部完成、D2宿主门槛六项全过”。安装摘要生成和正式ABI拒载尚有可复现错误，另有生命周期及来源绑定缺口。D0/总体架构不重开；容器仍后移，不是本轮阻塞原因。**

## 1. 本轮确认通过或修正成立的部分

- 四件契约头已正式落位，纯target名称统一为`unistackbot_algorithm::contract`，FK默认ON及纯Config分离存在。
- 审核者新建独立消费目录，从正式安装前缀配置、构建、运行均exit=0；配置轨迹未见KDL/urdfdom/orocos的find_package调用。安装消费这一部分认可，不重复起草契约。
- 候选arm原安装与ac_install_repro的libarm_controller.so独立SHA-256比较一致：`80aba7cd822bb938ea461a985320bf474ab6cb6dc61fc85d9454286645f2e560`。保留旧20eba4e树、使用已验证a246228候选前缀符合隔离原则，不要求破坏旧树再做一次换基。
- seq改为独立原子后，审核者用原并发publish/seq探针重编，**无抑制TSan exit=0**；原数据竞争认可关闭。重初始化问题另见Q4。
- Serial/CANFD源码已恢复Unknown聚合规则，并在start复位聚合缓存/已消费序号；旧缺陷不重复列为未修。实际两后端失鲜/重启回归证据仍应单列，构建绿和UDP套件不能替代。
- Finalizer健康完成标志顺序已修，reaper句柄已移入Registry，调用方不再逐个join。资源有界性仍未通过，见Q5。
- 旧隔离ABI二进制的correct/compiler/stdlib三例审核者复跑均符合预期；这些成绩认可，但它们使用旧隔离生成器和验证器，不能替代正式工具闭环的负例。

## 2. Q1/P1：安装helper未重算目标库，T5通过依赖额外补写

源码：`unistackbot_algorithm/cmake/unistackbot_algorithm_abi_manifest.cmake:54–78`。

第56行把TARGET传入cmake_parse_arguments的options栏，导致AR_TARGET为布尔TRUE。T5生成的cmake_install.cmake实际查找`lib/libTRUE.so`，找不到后静默跳过。因此当前正式helper没有完成报告声称的安装期重算。

审核者复制T5插件源码到新目录，独立configure/build/install全部exit=0，最终sidecar仍是 **PENDING_INSTALL_RECALC**。原T5的run.sh:22–28另用Python改写摘要，掩盖了helper失败，不能据此关闭T4。

修复：TARGET按one-value解析；修正后续安装脚本变量展开、错误检查及`OUTPUT_STRIP_TRASH_WHITESPACE`拼写；使用最终实际目标库名。缺库、缺sidecar、摘要失败必须安装失败。常规安装仅靠正式helper完成，删除测试端事后补写摘要。干净安装后直接验证实际库哈希相等；后续strip/RPATH变更也须重新生成。

## 3. Q2/P1：正式生成器与宿主不覆盖完整ABI，旧九例没有测这条链

源码：正式manifest helper:44–49；T5 `host/t5_host.cpp:64–68`。

正式manifest没有stdlib、关键ABI选项/宏等字段，compiler标签硬编码gcc；cxx_standard取全局变量也未证明是目标实际标准。T5宿主只比较ABI号、头摘要、库摘要，未比较已有的arch/compiler字段。

独立反例：在新的插件安装副本中只改arch为wrong-architecture，T5仍创建插件并 **exit=0**；改compiler并加入不匹配stdlib/key_flags同样创建且exit=0。这是正式闭环缺少检查，不能用旧隔离九例通过关闭。

修复：正式生成、宿主独立指纹和加载前验证共享同一字段/schema规范，覆盖既定全部ABI维度；正反矩阵消费正式安装契约及正式生成器，不再手写一份更完整manifest绕开它。每次只改一个维度，断言拒绝且构造未执行；缺失/非法manifest也必须失败。布局报告需实际交付关键RT载荷的sizeof/alignof/offset及检查结果，不能只写“交消费侧static_assert”而没有产物。

## 4. Q3/P1：前缀提高了构建一致性，尚未封闭配置及运行库来源

源码：`unistackbot_algorithm_solvers/CMakeLists.txt:134–149`，以及chassis对应分支。

当前只检查一个头文件和一个.so是否存在，未校验yaml/collision/urdf及来源清单，也未把运行配置解析绑定到这个前缀。报告“缺件FATAL、头库配置一体”需缩小为已实现的检查范围。

构建产物使用`-larm_controller`和DT_RUNPATH。审核者在ldd时前置旧ac_install/lib，实际解析为旧`/home/work/.mos-compat-deps/ac_install/lib/libarm_controller.so`。这不是要求消除动态链接器的环境机制，而是说明设置MOS_ARM_PREFIX本身并未实现运行来源约束；启动环境与实际加载核对必须纳入配方。

当前solvers缓存的MOS_CHASSIS_PREFIX仍为空，旧路径回退只靠STATUS文字标“隔离回归”，没有显式配方门控。缺依赖时通用fallback也仍在，不能声称所有MOS装配均已拒绝静默降级。

修复：明确MOS新候选与旧回归配方，旧回退仅在显式隔离选项下启用。为候选前缀登记头/库/配套资产与来源摘要，按启用模块验证缺件；运行启动入口隔离旧env并核对实际加载路径/摘要。可以使用导入target明确链接文件，但不能宣称绝对链接名就能阻止运行时LD_LIBRARY_PATH覆盖。无需把D3完整适配提前实现。

## 5. Q4/P2：重新init遗漏seq_atomic_复位

源码：`unistackbot_common/sp_latest/spsc_exchange_buffer.hpp:40–54`与`:90/:153`。

frame_counter、published及持有状态已复位，新增seq_atomic_未复位。独立probe在publish一次后重新init，得到 **seq_after_reinit=1，exit=1**，此时read却表示从未发布。重新开始首帧还可能让轮询计数从旧值倒退。

修复：合法停止读写后的init统一复位发布提示与协议观察状态；验证未发布seq=0/read=false，重启首帧seq=1且为Live。保留当前已通过的并发修复。

## 6. Q5/P2：Finalizer的完成reaper没有自主回收，配额未涵盖其资源

源码：隔离`tests/v5c_registry_dso.cpp:80–95,119–131,180–188`。

每次停用创建一个reaper并放入vector；上下文结束后归还active配额，但线程句柄仅shutdownAll时join。常驻运行可无限积累已退出但未join的线程资源。

审核者直接复用当前Registry/submitDeactivate，quota=1依次完成4个上下文：**active=0，retained_reapers=4，exit=1**。这不满足执行单“全部未收尾资源纳入配额”。

修复：由有界常驻服务执行回收，或由服务及时join并删除完成reaper；明确服务自身和每上下文资源的计数/退出时点。补多轮复用下资源不增长的断言。健康watchdog仍等满deadline、健康断言`!obs || ...`在weak已过期后恒真，也应改为独立完成结果记录和可唤醒退出；不重做已经成立的真实DSO用例。

## 7. Q6/P2与验收缺口

- **源码构建消费路径不成立**：contract的BUILD_INTERFACE只有algorithm目录，但公共include为unistackbot_algorithm/control/algorithm.hpp。按该导出include编译独立consumer失败“没有那个文件或目录”。安装接口有效不覆盖这个错误；修正build include布局并用真实target消费做一次冒烟。
- **交接窗口仍只测手抄模型**：v4d的“协议孪生”未调用正式组件的read，且未检验独立载荷/序号复制。保留其模型参考价值，正式实现须通过仅测试启用的内部钩子或等价的实际代码调度验证，不能用TSan声称能发现任意逻辑错配。
- **实例清点只有数量**：BVC×1/CM×3/WBC×6未给逐通道写者、读者、接口和保留风险；补实际映射即可，不要求D1迁移所有旧实例。D3被新宿主替换的实例登记退出点。
- **报告需修正来源陈述**：旧ABI矩阵、正式闭环、脚本补写及实际helper分别列证据；“基础缺陷已审关闭”在本轮审核前只能写执行方自验。原mock旧段与新纠正段冲突应标历史/撤回。点位运动与帧数不等于逐字节不变证明，字节结论须引用独立对拍或TX比较日志。
- **pluginlib记录勘误**：T5实测c0=-1表明创建前未载入插件；本机Humble构造器源码负责索引发现，并不能据此写“构造即dlopen全部插件库”。此前c0/c1误读应按实际观察说明。

## 8. 本轮独立证据与下一批范围

探针目录：`/tmp/codex_d1_t1_t6_review_z6ho5l84/`。包含干净插件构建/安装日志及PENDING产物、T5正确/错误指纹日志、独立consumer日志、重新init和reaper复用源码/日志、当前正式组件的无抑制seq并发检查。正式helper摘要`de9f3661f34e52b8947479c97ca761bd40593917a7f00d1f052c0f826a267452`；组件摘要`b75048408f8cff7c175166b7b24d117645b8cd6fe3efd94edc95ff9f3ea64cfb`。

| 收尾任务 | 当前审核状态 | 最小剩余工作 |
|---|---|---|
| T1 来源/归属 | 方向认可，清单不完整 | 补逐产物来源及实际通道归属，保留旧工作树 |
| T2 正式契约 | 安装消费通过，源码消费待修 | 修BUILD_INTERFACE并补实际target消费 |
| T3 正确依赖 | arm候选可复现认可，装配约束部分通过 | 补显式配方、资产检查、运行加载来源 |
| T4 ABI工具 | 未通过 | Q1/Q2正式工具自身正反验收 |
| T5 安装闭环 | 正例通过，拒载及自动摘要未通过 | 去补写脚本，用同一正式链跑正反例 |
| T6 结项 | 未通过 | Q4/Q5及实际组件调度/两主站针对回归、准确证据 |

下一批仅补上述具体缺口。先修Q1/Q2及Q4，再补构建/装配与Finalizer有界性和对应验证；不重写D0、不改算法、不改SDK、不上机。D2配置资产盘点与schema对照可以并行，D1暂不标完整结项。关闭后审核宿主进入D2的条件；lumos-dev/正式ABI冻结保持后移。
