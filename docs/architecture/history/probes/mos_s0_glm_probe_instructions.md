# 给 Claude / GLM 的 MOS S0 只读探测任务

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

## 任务与已确认边界

你负责执行探测并回报事实，供用户与方案负责人讨论下一步；本任务不授权实现融合方案。

- 先完成 MOS 融合，再用现有完整 MOS 机器人复测；StationPro 硬件未到，之后单独测试。
- 对上接口保持一致，内部代码允许适量修复。公共 ROS、C++、Python 面都须盘点。
- 用户判断实机应使用 SDK_V2 线，其他仓的分支/版本不确定。此项是待验证线索。
- 开发目录：`/home/work/project/git_project/UniStackBot_ws/src`；参考 MOS 源码：`/home/work/project/git_project/mos`。先核实路径存在。

只读检查源码、安装包、配置及已有进程。不得切分支、fetch/pull、安装卸载、重新构建、修改配置、启停服务、连接 SDK、发布运动命令或进行实机动作。可以新增探测报告；不覆盖已有报告。普通权限不足时记录缺失证据，不自行提权。

## 1. 区分开发机与实际机器人

记录执行位置、`uname -m`、OS、ROS 发行版以及是否有 `/opt/lumos`。仅从当前环境和实际启动配置提取 MOS_TYPE，不据此单独认定机型。

报告中分开列“开发机源码”“机器人安装产物”“机器人当前运行实例”。若只能访问开发机，完成本地部分并标注机器人部分未探测，禁止将开发机安装库视作实机库。

## 2. 源码组合与版本

对当前工作区和参考 MOS 工作区各个实际 git 仓运行：

```bash
git -C <仓库> branch --show-current
git -C <仓库> rev-parse HEAD
git -C <仓库> status --short
```

记录 untracked/dirty，不覆盖任何现有修改。只读检查已有远端引用，不联网更新。

重点核实以下已发现的不配套关系：

- `mos/mos_sdk@SDK_V2` 的 types.h 引用 `arm_controller/plan_status.h`，实际实现调用 PlanReceipt、getPlanStatus、带 expected_sequence 的 commandSoftStop。
- 当前 `src/arm_controller@unistackbot` 与参考 `mos/arm_controller@zcl/mos-p21-release` 的 HEAD 均为 `20eba4e`，目前都没有 plan_status.h。
- 本地 `origin/zcl/plan-status-feedback@a246228` 有这些接口，但尚未证明它是实机所用版本。

复验示例：

```bash
git -C /home/work/project/git_project/mos/arm_controller ls-tree -r --name-only origin/zcl/plan-status-feedback -- include/arm_controller/plan_status.h
git -C /home/work/project/git_project/mos/arm_controller show origin/zcl/plan-status-feedback:include/arm_controller/arm_controller.h
git -C /home/work/project/git_project/mos/arm_controller diff --stat HEAD origin/zcl/plan-status-feedback -- include src
```

列出当前与候选分支的接口差异、碰撞/软停/规划变化、当前适配补丁；不要自动推荐整分支覆盖，也不要只补缺失头文件。

## 3. 实机安装包、库与真实加载路径

在实际机器人上检查：

- 用 `dpkg-query` 查 MOS SDK/HAL、arm/chassis/gripper、remote_hal、mos_log、sensor 等安装包的精确版本及文件归属。Deb 名可能带 2，与 pkg-config 名不同。
- 用 `pkg-config --modversion <模块>` 和 `--variable=prefix` 查询可发现模块；找不到的如实记录。不要先 source 开发机依赖环境改变查询基线。
- 对实际 SDK、arm_controller、HAL 等 `.so` 记录 realpath、SHA256、ELF Build ID、NEEDED、RPATH/RUNPATH；使用 readelf、nm 等只读工具。
- 如果已有控制进程运行，读取其 `/proc/<pid>/maps` 中相关库路径，核实实际加载哪一份库。只提取所需路径，不能启动第二套控制程序。
- 用导出符号核对是否包含 getPlanStatus、PlanReceipt 规划重载、带序列号的软停，以及公共 MosController 方法。
- 检查安装头文件和 `.pc` 元数据是否与二进制相符。有 Build ID 或 hash 不等于已知道 git commit；无法建立对应关系就写“未知”。

Python 面只检查模块定位和绑定源码/安装文件，不调用 connect，不初始化设备。若有既有进程或服务定义，从中核对其解释器、库路径及配置入口。

## 4. 实机有效配置与映射

从实际服务定义、启动脚本或已有进程的启动信息追踪配置入口。仓库示例只能作对照，不能直接当成实机配置。

需要记录的配置资产：

- 机型、固件标识（仅已有文件/记录；不得为查版本发送板命令）。
- SDK yaml、HAL yaml、arm/chassis/gripper yaml、teleop yaml。
- 实际 URDF，是否优先使用 `<robot>_calibrated.urdf`；文件路径与 hash。
- 每个运动关节的 `joint_name → bus/slot → control_mode → direction/scale/offset/gains`。
- 左右夹爪比例、HAL 输出单位与模型行程的对应关系。
- 总线频率、执行环频率、WBC worker/内部积分频率。
- 停止、断能、看门狗及复位行为的已有证据；没有固件/记录证明的标为待实机验证。

只摘录有关字段，不输出私钥、口令、令牌或完整进程环境。

## 5. 对上接口和功能范围

以实机已安装接口、已有客户端和配套源码为基线，核对：

- 原 `mos_sdk` C++ 头入口、namespace、类与签名；Python 模块导入及方法。
- 原 `mos_sdk_msgs` 包身份、7 msg / 9 srv / 3 action 定义，字段、单位、QoS 与调用结果。
- 规划完成、失败、取消、被替代、软停与恢复的语义和可观察状态。
- 实际使用 SDK_V2 的 teleop，还是独立 `teleop_app + teleop_controller`；两套分别记录，不能互相代替。
- 首轮是否需要相机视频、VR、灵巧手、SLAM；以实际设备和使用入口举证，未知则列问题。
- MOS2 遥操作原示例在 BUILD_EXAMPLES=ON 时依赖 mos_sensor，不能由 SDK 核心库是否引用传感器推断整套示例无此依赖。

无需启动 ROS 节点来制造“已运行”证据；已有运行图可在不发送命令的前提下查询，未运行则检查定义和已有日志并标注。

## 6. 输出格式与完成标准

新增 `UniStackBot/docs/architecture/mos_s0_probe_report.md`；若已存在，另建带日期时间的报告，不覆盖他人成果。

报告必须包含：

1. **环境与访问范围**：确实探测了哪台机器，哪些未访问。
2. **版本矩阵**：模块、源码 branch/SHA/dirty、安装包版本、实际 .so 路径/hash、配套判断与证据。
3. **缺口矩阵**：缺源码仓 / 缺正确版本 / 缺接口包 / 缺有效配置 / 已有替代 / 实机安装即可复用。
4. **有效映射与时钟表**：只填已验证值，未确认留“未知”。
5. **兼容接口清单**：ROS/C++/Python 与实际客户端覆盖。
6. **建议补齐项**：区分必须、按功能需要、只作参考；说明整仓引入还是提取资产，不做实现。
7. **未决问题**：仅列影响下一批执行的真实缺失证据。

每个关键断言带来源路径/版本及复验命令；区分源码判断、安装产物判断和运行观察。完成后先返回报告摘要与路径，等待方案负责人和用户讨论收口，再领取下一批任务。
