# UniStackBot 瘦身盘点与执行建议

日期：2026-11-05。范围：当前工作树的包清单、CMake、插件注册、启动入口、配置引用和文件体积。只读盘点，不删除源码、不运行控制链。构建及运行成绩沿用执行方报告，不作审核者重跑。

## 结论

可优先减少重复的执行入口和默认构建依赖；不能把“当前MOS首测未使用”当作“整个框架无用”。新AlgorithmHost尚未接管，旧控制器仍有实际消费者，暂不整包删除。

最新MAINT-1已把唯一ArmControllerAdapter实现迁入mos_sources/arm_controller。框架control_plugins目前只做pluginlib注册，仍是新入口所需的装配代码，不再把它当成重复适配实现清理。

## 1. 当前可以清理或移出运行交付的内容

| 路径 | 核对结果 | 建议 |
|---|---|---|
| unistackbot_common下生成的test_asan/test_tsan/test_mpsc_ring/test_sp_latest及__pycache__ | 本机产物；抽查为未跟踪或忽略文件 | 仅按明确清单清理，不用test_*通配删除源码；已核实的mpsc_ring三个可执行文件合计约1.10 MiB |
| unistackbot_hardware/ethercat_master | 只有README，无package.xml或实现 | 若近期不做EtherCAT，可撤去占位目录，将路线图留在docs/bus；功能体积收益极小 |
| unistackbot_common/mpsc_ring、stale_watch | 本仓扫描未发现组件以外的实际源码消费者；有自身测试/文档，存在历史文字引用 | 可列为非运行必需组件，移出默认交付；D3队列/看门狗选型确定后再决定是否退役，不宣称外部无人使用 |
| `unistackbot_common/ulog` | 原 2026-11-05 盘点时为工作树删除态；**最新仓内裁决已变更**：本仓继续保持 `ulog` 作为统一日志组件，回退 `mos_log` | 按 [codex_repo_cleanup_and_ulog_task.md](../plans/codex_repo_cleanup_and_ulog_task.md) 恢复 `ulog` 并清理 `mos_log` |
| docs中的过期批次入口 | docs/README仍写D2-E1，实际已进入MAINT-1/D3 | 修正入口和标注历史版本；文档约1.14 MiB，清晰度收益大于删除收益，保留来源与验收证据 |

test/results是已跟踪的基线文档，不按临时输出删除。也不修改.git、原稳定分支或原维护仓。

## 2. 新链接管后退役的旧实现

| 旧模块 | 为什么退出新生产路径 | 当前阻止直接删除的实际引用 | 退役时点 |
|---|---|---|---|
| controller/whole_body_controller + solvers/whole_body/upper_body_hqp_mos.hpp及编译哨兵 | 只重宿主WbcSolver的旧路线，被完整ArmControllerAdapter取代 | sdk_machine.launch仍装载；mos_compat网关仍切换它；MOS配置指定upper_body_hqp | 新宿主与SDK对应模式接管后先撤MOS装配，再删旧适配及注册 |
| controller/cartesian_motion_controller + IkSolver加载入口 | 新生产统一由ControlAlgorithm接入 | piper/stationlite/arm7_test/MOS配置及多个launch、工具仍引用 | 各保留机型转统一适配后退出；算法数学实现可保留作为新插件内部组件 |
| controller/base_velocity_controller + ChassisSolver加载入口 | 底盘也应进入同一契约与宿主 | four_ws_mos、差速底盘测试及原速度整形/里程计实现仍有用途 | 底盘适配接管目标、反馈、超时停止和里程计职责后退出旧入口，不能把这些职责一起丢掉 |
| products/mos_compat/src/machine_main.cpp | 独立维护一套CM循环、参数预扫描和启动编排，当前不要求单进程 | CMake仍构建安装，MOS yaml仍有machine_main段，历史部署资料可能引用 | 先确认当前部署不用它；移出默认构建，再连同专有配置/依赖删除。不是必须删除所有进程内组合能力 |
| products/mos_compat的旧网关与吸收版MOS接口 | 最终由原mos_sdk薄门面保持原消息身份和业务语义 | sdk_machine当前仍启动mos_compat_node，使用unistackbot_interface消息 | D4薄SDK替代对应外部面后撤旧网关；不直接删整个interface包 |
| algorithm中的IkSolver/WholeBodySolver/ChassisSolver旧契约与对应注册 | 不再保留第二条生产算法加载路线 | 旧消费者仍编译、配置、测试 | 先迁消费者再撤注册/导出；如数学工具仍有内部用途，可保留内部接口，但不作第二种生产入口 |

按模块退役，不整包删除unistackbot_controller或unistackbot_algorithm_solvers。

## 3. 做成按需开发/构建的扩展，保留源码

| 扩展 | 处理方式 |
|---|---|
| unistackbot_moveit_config与JTC自动装载 | MoveIt属于可选集成；首版MOS不默认装载JTC。保留Piper集成作为开发能力，后续执行仍服从唯一资源拥有权，不能与新宿主同时认领 |
| unistackbot_sim_control/gazebo、mujoco | 开发/仿真按需构建和安装，实机部署可排除；不能删core，当前kinematic、bringup的暂停契约及既有回归依赖它 |
| unistackbot_demo、大点位JSON、调试工具 | 不进入最小实机交付；保留最小上手样例和维护所需诊断/录制工具 |
| analytic_piper、analytic_stationlite、trac_ik_solver | 仍为对应机型实际算法，按机型选构建；TRAC-IK已有开关，其他选项需实际增加，不冒充现成能力 |
| CANFD、Serial及对应协议/状态机 | 多形态框架的可选后端，当前RobotSystem只注册UDP不代表它们无用；接入第二硬件拓扑时消费 |
| piper/stationlite/arm7_test机型资产 | 开发工作区保留；实机安装只选目标机型。stationlite仍承担第二形态装配样板 |

只跳过顶层包不一定能减少依赖：controller/solvers仍把多类实现编进同包；bringup/supervisor直接依赖sim_control暂停契约。构建选项、find_package、package.xml、安装规则及launch须一起调整，不仅增加一个开关。

JointStream暂留作现有链和其他机型的回归执行器；新生产链不能让它与AlgorithmHost争同一关节。未来其插值是否保留，按统一插件实际需要决定，不与原ArmController重复做同一输出整形。

## 4. 体积收益最大的资产整理

按实际文件字节计，description约199.38 MiB，其中MOS 104.13、stationlite 46.82、piper 27.36、arm7_test 21.06 MiB；du分配空间会不同。

SHA-256分组发现67组字节完全相同的网格，重复副本总计约51.49 MiB：

- MOS四个转向STL相同，连同另一小组重复，可合并约26.56 MiB。
- stationlite多组visual/collision网格相同，可共享资产约23.36 MiB。
- arm7_test重复资产约1.57 MiB。

执行方式：保留一个公共网格，修改所有URDF/xacro/MJCF及相关加载器中的引用，保持各实例origin/scale不变，再删除无引用副本。扫描零文本引用不足以独立证明无用，还要检查动态路径拼接及实际加载入口。不能直接删当前被引用的文件，也不借此改变碰撞几何。

这是工作树及新安装产物的潜在收益。历史大文件仍在Git对象中，普通提交不会等额缩小历史克隆体积；本轮不重写历史。

## 5. 推荐执行顺序

1. **不影响主链的整理**：精确清理生成文件、修正文档入口、标记可选包和待退役路径。无需重新跑整套运动测试。
2. **原臂适配与最小宿主继续交付**：消费归仓产物；新旧臂控制器互斥；完成15资源装配和腰独立命令通道。不要先删除现有可用链再等替代实现。
3. **随功能接管撤旧入口**：先MOS旧WBC路线，再D4旧门面/可弃machine_main；其他机型/底盘逐项接管后撤旧loader，删除连带CMake/XML/yaml/spawner。
4. **并行做模型去重和部署裁剪**：只验证引用可解析、代表模型可加载及目标安装清单；不为纯文件整理重跑算法全矩阵。

每个退役补丁给出“旧消费者→替代消费者”对应及相关引用变化，构建受影响包、验证一条受影响链。新插件注册薄壳、JSB/EEB、配置解析器、RobotSystem及总线/协议/状态机核心保留。

## 6. MAINT-1审阅对后续的影响

源码已确认原仓提交至9de6366，适配归仓、可选构建、pc安装前缀及生产序号出口存在；原数学求解/规划实现继续复用。报告“core零改动”应理解为数学实现未重写，公开出口及生产元数据已有增量。

发现一个进入宿主前的局部补修：ArmControllerAdapter::submit中kJointPlan/kCartesianPlan成功分支提前return，跳过末尾command_epoch_递增。统一成功收尾，并验证两类计划各推进一次、拒绝不推进；适配内部观测失效触发的停止也要与宿主停止事务明确关联。该补修与宿主开发并行，不重开历史全矩阵。

其余：pluginlib注册仍编译头内实现，属于单一源码、多编译单元，不是第二套维护代码；不宣称实际执行一定经librobot_control_adapter.so。实现移入.cpp、生产ABI/卸载验证随真实宿主接入处理，不阻塞维护者阅读。
