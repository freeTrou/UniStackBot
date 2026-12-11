# D1-R3定点补修复核

> 历史评审/修复记录：用于追溯，不作为当前开工或审批门槛。现行规范见[接口目录](../../interfaces/README.md)，任务见[并行执行单](../../plans/d3_two_terminal_parallel_plan.md)。

日期：2026-11-04。依据：[T1～T6验收复核](d1_t1_t6_acceptance_review_2026-11-04.md)。审核范围限本轮Q1～Q6，不重开架构、不改控制代码、不执行部署/硬件操作。探针与新构建均在`/tmp`。

**结论：部分关闭，D1宿主基础暂不整体验收。Q3来源配方和Q4重初始化修正认可；Q1安装摘要、Q2实际编译指纹、Q5未收尾资源计数仍有独立反例；Q6调度证明缺少内部到达确认。容器与正式ABI冻结继续后移。**

## 1. 本轮认可的修正

- Q1的TARGET one-value解析、缺库/sidecar/sha失败拒绝安装已落代码，原libTRUE.so问题修正；摘要写入还剩转义错误，见下。
- Q2主T5宿主已增加八项字段检查。隔离Q1摘要错误后，审核者复跑正常正例exit=0、仅错arch时exit=1且只有arch比较失败。这部分检查有效，不重复修旧的“三字段宿主”问题。
- Q3已增加arm主yaml/collision资产检查及显式legacy选项。审核者执行check_runtime_load.sh，解析到ac_install_repro，SHA/Build ID符合已登记候选。此处认可给定候选环境下的ldd解析，不扩大为完整实机启动验收；D2/D3按原计划承接通用资产/运行装配。
- Q4 init已复位seq_atomic和protocol_violated；审核者重编正式exchange测试，exit=0，原重新初始化缺陷关闭。
- Q5已改为cv谓词唤醒、独立健康完成计数及完成reaper清扫；这些改进成立，配额归还窗口仍不闭合。
- Q6的BUILD_INTERFACE镜像布局及正式read内部钩子已落位。审核者重编exchange/handoff两测试，均0 FAIL；这不等于下述内部调度已被确定性证明。

## 2. Q1/P1：正确哈希只打印到日志，sidecar写入字面变量名

位置：`unistackbot_algorithm/cmake/unistackbot_algorithm_abi_manifest.cmake:101–105`。

安装脚本对替换字符串过度转义。生成的cmake_install.cmake使用`\\${_sha_hex}`对应的字面变量形式，最终JSON字段为 **"library_sha256": "${_sha_hex}"**；日志却打印真实哈希。

独立复验：复制最新主T5插件源码到新目录，干净configure/build/install均exit=0；不执行run.sh或任何摘要补写，实际库哈希与sidecar不相等。正式八字段宿主输出lib=0，正例 **exit=1**。

两份现有T5 run.sh仍包含Python补写摘要步骤，尚不符合回报“已删除”的描述。修复安装脚本变量展开；安装阶段必须实际读取写回后的JSON验证哈希与最终库相等，失败返回非零。去掉测试端补写后再验证正例，不能用日志中的哈希代替文件内容。

## 3. Q2/P1：宏探针未带实际编译选项，会给不兼容库盖相同指纹

位置：正式helper:29–54，T5宿主指纹生成run.sh。

helper用独立的`compiler -std=... -dM`探针读取宏，没有带目标的实际compile definitions/options；探测失败还默认ABI=1。宿主run.sh也使用系统gcc及默认选项，未绑定宿主实际构建参数。

独立反例：插件通过`CMAKE_CXX_FLAGS=-D_GLIBCXX_USE_CXX11_ABI=0`构建，flags.make确认实际值为0，helper却在stdlib/key_flags中写 **ABI=1**。这不只是字段不全，而是新字段内容与产物不符。

为单独研究Q2，审核者仅在探针安装副本填入正确library_sha256，隔离已知Q1错误，未修改生产文件或声称Q1通过。运行正式主T5宿主：八项比较全部为1，随后尝试加载不兼容插件，发生class_loader符号查找错误，**exit=127**；没有在ABI检查阶段拒载。

修复：从目标实际编译上下文生成指纹，包括有效编译器身份、标准库ABI宏、目标/配置级编译定义和ABI选项；探针失败应拒绝生成，不以默认1伪装成功。宿主同样由实际构建生成独立指纹。至少补“实际以ABI=0编译的库”负例，不能只改JSON验证字段比较。

## 4. Q5/P1：active提前归还，sweep之前仍可积累未退出reaper

位置：隔离`tests/v5c_registry_dso.cpp:151–163`、`:233–235`。

release先active--；reaper返回finalize后才设置done。若线程在两者之间被抢占，新的acquire会发现active有余量，而sweep发现旧done=false并保留旧线程，仍可继续领新资源。原“配额1四轮残留0”测试只覆盖了全部线程及时跑完的调度。

独立调度探针只在当前finalize调用release之后暂停reaper，不改变计数/回收算法；quota=1仍可连续创建4个上下文，得到 **active=0、unreaped_before_resume=4、exit=1**。解除暂停后全部join退出。

修复：尚未真正收尾的reaper继续占配额；完成信号加真实join后才归还对应资源名额，或由固定有界服务执行回收。不要依赖“下一句马上设置done”。补该暂停窗口反例，并保留现有健康/超时/DSO测试，不重做已认可的cv改进。

## 5. Q6/P2：有内部钩子，但测试没有确认到达钩子

位置：`unistackbot_common/sp_latest/test_spsc_handoff.cpp:40–55`，隔离v4e同类用法须一并核对。

reader_started是在调用read之前置位。主线程看到它，只能证明读者线程开始执行，不能证明读者已经load(published)并停在钩子。读者可能在置位后被抢占，写者先发布完2/3/4，读者恢复后直接读4，测试照样全绿。

补两个测试信号：hook_entered由正式read内部在load之后置位；allow_resume控制恢复。主线程确认hook_entered并记录暂停时槽/帧身份后才执行多轮publish。生产构建应禁用测试等待路径；若保留默认空指针分支，文档写清仍有原子load/branch，不称“零开销”。无抑制TSan保留，但不能代替该调度断言。

## 6. 回报与磁盘产物需对齐

本轮读取的`/home/work/d1a_verify/d1a_fix/report/d1_fix_report.md`没有R3章节；主T5已更新八字段检查，但换目录recheck副本仍为旧三字段宿主，两份run.sh仍补写摘要。报告尚不能作为所述R3复验包的完整入口。

主T5矩阵当前是correct、6个负例、correct-final，共8个调用；与“九例”不符，cxx_standard与库字节并非该正式矩阵的单维负例。布局报告及逐通道清单按最终实际产物链接/摘要归档，旧报告中的旧结论标历史，不只修改聊天摘要。

## 7. 独立证据与下一步

探针根目录：`/tmp/codex_d1_r3_review_l88_udgq/`。

- `normal/`：当前正式工具的干净构建/安装日志、未修正的字面变量JSON及宿主失败日志。
- `abi0/`：实际ABI=0的flags.make/manifest；`hash_control_install`仅用于隔离Q1，`hash_control_unbuffered.log`记录八项通过后加载错误。
- `reaper_release_window.cpp/.log`：release后调度暂停，配额1积累4个未收尾线程的反例。
- `test_spsc_exchange.log`、`test_spsc_handoff.log`：正式组件两测试本轮独立运行0 FAIL。

下一批仅修三处实现与一处测试握手：**JSON写入 → 实际编译指纹 → join后配额归还 → 内部hook到达确认**，然后更新同一份可复验报告/两目录入口。只跑对应正反例和受影响回归；不重复D0、正确arm基点、纯导出、Q3和Q4。D2配置资产盘点可并行，D1暂不标完整结项；部署/实机仍按后续阶段，lumos-dev门槛不提前。
