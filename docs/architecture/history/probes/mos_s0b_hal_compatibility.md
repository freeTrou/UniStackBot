# S0B · HAL 双分支增量与映射对账

> 历史设计/探测快照：保留原文和证据；下文“当前、暂停、下一步、待修”只代表成文时状态，不作现行指令。当前入口见[架构文档导航](../../README.md)。

日期：2026-11-03。执行：GLM，只读（git log/show/diff 读已有引用；未切分支/未构建/未启停）。merge-base = `c34aabf`；feature = checkout `feature/single-motor-control @ 67a0a0c`，main = `origin/main @ 757293b`。diff 方向统一 `git diff HEAD origin/main`（`-`=feature，`+`=main）。
任务依据：[mos_s0_review_and_next_tasks.md](../reviews/mos_s0_review_and_next_tasks.md) §3.B。**分叉关系口径**（评审 2.1 修正）：feature 独有 8 / main 独有 75——两者是对同一 merge-base 的分叉，不是"新旧的线性落后"。

## 1. 双向提交行为分类

### 1.1 feature 独有 8 提交（主题=单电机配置线）

| SHA | 主题 | 分类 |
|---|---|---|
| a269323 | test | **单电机配置/群控 0x7A 根提交**：setArmMotorControlMode/motor_mode_/sendAndVerify/ArmControlMode::Reset（socket_node.h+31, socket_node.cpp+181） |
| a80c135 | sendandrecv→500000 | **超时**放宽 500ms + arm_single_motor 示例 |
| dda4254 | reset mode setting | Reset 语义升级（记录 kReset + 单独 0x01 帧） |
| 8280bef | unleash debug | **纯调试资产**（debug/ 2216 行：capture.txt、example_run_frames.md、假板三件、bsp_mot_cia402.c）——不碰 src |
| f4848ab | details | reset 帧 enable 位 0→1 + 增益标定 |
| acb7e00 | add:query | kQueryTimes=3 零化 Control 帧查询快照 + init_mode 原位保持（cur 值直拷） |
| a0dd540 | real test pass | init_mode(0x01) 生效 + PCL 增益标定 |
| 67a0a0c | example of py | 纯示例/文档 |

### 1.2 main 独有 75 提交（11 簇，标 ★ = 字节级/行为级）

| 簇 | 代表提交 | 行为变化 |
|---|---|---|
| A ★ ADRC 0x05→0x51 | 23974de / db58f4d / 15b00fe | 控制字改值 + ADRC 分支新增 tar_tor/kp(/100)/kd(/100) 下发 |
| B ★ 查询/模式策略重构 | 7430a76 / 6406939 / 86cde06 / 67dc26d 等 10+ | queryCurrentState API、模式切换不再查询、头部模式闭环检测（expect {0x70,0x51}/{0x72,0x04} 20 次，耗尽 **exit**） |
| C ★ 灵巧手协议 | 8ba6bf9 / a233669 / bde0c20 / 2a3a722 | HandControl 80B(id=0x12)/HandResponse 260B(尾随 2B)/指默认全开 0xFF |
| D ★ 收包健壮性 | 7de62e4 | sendAndReceiveMatching：2048B 缓冲+长度/id(buffer[1])校验+50ms 总预算循环收 |
| E 日志 | f564b32 / aca9178 | mos_log 接入（MOS_*_EVERY 限频） |
| F ★ 保护 | c3530e7 / 6862173 | setRobotCmd 臂位置跳变≥0.05rad 拒收；校验失败 exit |
| G ★ 主循环时序 | （并入 E/F 提交） | kMaxCatchUpLag=100ms 欠账重对时；关节/手帧交替；setJointCmd 失败不发布 |
| H 纯重构 | 99e726f 等 9 | include 路径往返迁移，净效果与 feature 一致 |
| I 示例清理 | 20ca6e5 等 13 | 无行为 |
| J ★ 配置（含伪装） | **7d4c4bf / f5fca24**（名为 config 实为行为） | PCL tar_vel 从指令速度改为 yaml limit_vel；删"头部仅前 2 电机"硬上限 |
| K 杂项 | 58cc8d1 等 | 无行为 |

## 2. 按控制模式的字节级对照（帧 id/尺寸/系数/确认流程）

**[已确认] 帧布局两分支完全一致**（`git diff HEAD origin/main -- include/mos_hal/protocol.h` 仅注释与手部新增）：Control/AdrcConfg/PCLConfg=278、Response=474（id@偏移1）、_BusCmd=65、_BusCmd_chassis=81、_MotorCmd=8、_MotorState=9/16。**解码系数 getState() 逐字符相同**（含底盘槽 0/3 反号、转向 /9、丝杆 +0.5m 偏置、temp−55）——**解码侧可直接采信任一分支**。

**编码/流程差异按模式**（重写主站逐条对齐）：

| 模式 | 下发值 | feature 行为 | main 行为 |
|---|---|---|---|
| **ADRC** | ctrl_word | **0x05** | **0x51**（最大不兼容点）；确认接受 {0x70 回显, 0x51 运行} 两值 |
| | 字段 | 只 enable/tar_pos/tar_vel | 加 tar_tor=`tor/0.2*16*dir>>4`、kp=`ADRC.k_p/100`、kd_ki=`ADRC.k_d/100`（**三套增益系数并存**：ADRC /100、PCL /0.5 与 /0.05、MIT 原值） |
| **PCL** | tar_vel | = 指令速度 `/0.001*2*dir>>1` | = **yaml PCL.limit_vel** 同系数（指令速度被忽略，7d4c4bf） |
| **MIT** | 确认 | sendAndVerify 校验 | **只下发不校验**（两分支均无 MIT 回验） |
| **群控** | bus ctrl_word | **0x7A feature 独有**（整帧内各电机按 motor_mode_ 各自编码） | main 无 0x7A/无 setArmMotorControlMode——按 bus 单一模式编码 |
| **Reset** | 前置 | setArmControlMode 先死循环 Reset 再下发 | **不再先 Reset**（注释"底层硬件无需复位"）；仅底盘保留 |
| **查询** | 帧 | kQueryTimes×3 零化 Control(**id=0x02**) 快照 + init 原位保持 | 构造器 1000 次 Control(**id=0**)；模式切换**不再查询**；⚠️ main 该处 `query.ts/id` 赋值后被 memset 清零（757293b 引入的疑点，对拍时注意实际发出的是全零帧） |
| **确认流程** | — | 10 次重试，耗尽 **throw** runtime_error（带电机明细） | 20 次循环，耗尽 MOS_ERROR("请关闭紧急停止再启动")+**std::exit**（不是异常） |
| **收包** | — | 单发单收 500ms，仅长度判据，失败污染 response_ | sendAndReceiveMatching：50ms 总预算循环+长度+id 双校验，通过才 memcpy |
| **头部** | — | 无独立概念（并入单电机配置 bus2 前 2） | HeadControlMode 独立 + 闭环校验；bus3 槽数按 yaml（**不再限 2**） |

**ADRC 0x05/0x51 证据分级**（指令 2.B 要求"不能把枚举当抓包证据"）：
- **源码定义**[已确认]：feature enum=0x05、main enum=0x51（commit 23974de 改值）。
- **真板抓包**[已确认·旧固件]：capture.txt 真板回包 status=0x05（该板=feature 时代固件）。
- **结论**：0x05/0x51 之别**映射固件代次**，仓内无 0x51 的抓包证据——**[待实机]** 目标板实际接受哪个值，是主站 ADRC 路径的前置确认项。

## 3. 转换公式总表（含单位与方向；两分支共识部分 + 差异标注）

### 3.1 编码（主机→板，socket_node.cpp setJointCmd；`d`=yaml direction±1；`×2…>>1`=15/12 位定点摆放必须复现）

| 通道 | 公式 | 单位 |
|---|---|---|
| 臂/头 pos | `int16(pos/0.0004*2*d)>>1` | rad |
| 臂/头 vel | `int16(vel/0.001*2*d)>>1` | rad/s |
| 臂/头 tor（MIT/ADRC@main） | `int16(tor/0.2*16*d)>>4` | N·m |
| MIT kp/kd | 原值 / 原值 | — |
| PCL kp / kd_ki | `k_p/0.5` / `k_d/0.05` | — |
| ADRC kp/kd（main） | `k_p/100` / `k_d/100` | — |
| 底盘轮 pos（槽 0-7） | `int16(pos/0.0002*2*d)>>1`（丝杆槽 8 用 /0.00004） | rad（丝杆 m） |
| 底盘轮 vel | `int16(vel/0.003*2*d)>>1`（丝杆 /0.0001） | rad/s |
| PCL tar_vel（main） | **PCL.limit_vel** `/0.001*2*d>>1`（feature 用指令速度） | rad/s |
| PP pos | `pos*65536*d>>1` | rad |

### 3.2 解码（板→主机，getState；两分支逐字符相同）

| 通道 | 公式 | 单位/方向 |
|---|---|---|
| 臂/头 pos/vel/tor | `(raw<<1)/2*0.0004*d`、`…*0.001*d`、`(raw<<4)/16*0.2*d` | rad, rad/s, N·m |
| 温度 | `raw−55` | ℃（capture 实证 82/83→27/28） |
| 底盘牵引（槽 0-3） | `pos*2π/(65536*10)*d`、`vel*2π/65536/10/512*1875/60*d`；**槽 0 与 3 额外整体取反** | rad, rad/s（减速比 **10** 硬编码） |
| 底盘转向（槽 4-7） | `/65536*9.0` | rad（减速比 **9** 硬编码） |
| 丝杆（槽 8） | `pos*10/1000/65536*(-1)+0.5`、`vel*10/1000/(4096*256)` | **m**（+0.5m 零位偏置硬编码） |
| wrench | 4 bus × 6 float 直取 | N/N·m |

### 3.3 状态/错误（两分支共识）

status 值域 0x00/0x01/0x03/0x04(PCL)/0x05 或 0x51(ADRC 代次)/0x06/0x08/0x70/0x72 回显/0x7A(仅 feature)/0x7E 灾难；error 值表 0/1/2 过压/4 欠压/8 过速/16 过温/32 过流/**255 掉线**（真板实证整字段 0xFF）。**底盘 error=uint32 位语义两分支均无定义 [待电控]**。HAL 侧另有连续编号 1..7（含 7=未标定）**口径不一致**，对拍以协议侧为准。

## 4. 配置对照（example vs main-P20）

**[已确认]** main `config/mos_p20.yaml` = 真名配置：bus1/2 = 左右臂 7+gripper 8 槽（direction 左 `[1,1,-1,-1,-1,-1,-1,1]` / 右 `[-1,1,-1,1,-1,-1,1,1]`）；bus3 = head 2 槽；**bus4 = 9 槽**（4 轮+4 舵+**body_joint 第 9 槽**——槽 8 丝杆绑定实锤，S0 反推得到确认）；frequency 1000Hz/bind_cpu 8/dest 192.168.0.3:10086。另有 `mos_p20_onlychassis.yaml`（臂/头全空、bus4 8 槽无 body_joint）与 `HOST_ID.yaml`（name: mos_p20）。

关键差异（feature example vs main example/p20）：**direction 数组两分支相反定义**（example vs example：bus1 `[1,-1,1,-1,…]` vs `[1,1,-1,-1,…]`——示例间漂移，**实机以实机 yaml 为准**）；ADRC k_p/k_d feature 全 0（未接）vs main 4000/3000/1500（已接）；bus4 feature 全 0 假名 vs main 全 1 真名。⚠️ main example.yaml bus2 PCL.k_p 有双逗号 YAML 瑕疵（解析风险）。

**对产品映射的含义**：main mos_p20.yaml 即 S0 反推的"槽位绑定真源"的**仓内版本**——但它是否=实机实际加载的那份，仍**[待实机]**（评审 2.3 口径）。

## 5. 黄金证据分级清单（指令 2.D 口径）

| 级别 | 资产 | 覆盖 | 缺口 |
|---|---|---|---|
| **真板抓包** | capture.txt（1 条，Response 474B；板回显 id=0x02；ADRC=0x05 时代固件；掉线电机全 0xFF；temp 编码实证） | Response 解码、error 掉线、id 回显 | **无任何下发帧真板实录**；无 0x51 固件、无手帧、无 0x7E 帧 |
| **源码定义** | protocol.h（两分支帧布局一致）+ socket_node.cpp 编解码 | 全部帧结构/系数/位偏 | 枚举≠板行为（0x51 等） |
| **合成往返/成文 golden** | example_run_frames.md（feature 分支板/实验实录：下发计数、单电机两步配置、群控帧）+ rtt_test.md | Control/AdrcConfg/PCLConfg/0x7A | 属 feature 代次；SpeedPI/PP 实发帧未录 |
| **假板（链路验证）** | fake_motor.py / fake_arm_single.py / frame_monitor.py | 回环链路、位偏自检 | **假板 id 硬编码 0x01 ≠ 真板 0x02**；frame_monitor 期望 262B 旧布局；test_loopback_arm.yaml 双逗号坏值 |

**结论**：解码侧证据充分（真板+源码双证）；**编码侧零真板实录**——S1 字节对拍若只做"我们编码→假板解码"自洽，证明不了与真板的兼容。**[待实机]** 至少一笔"真板下发帧实录"（Wireshark 抓我们的主站→板）或板端确认。

## 6. 待电控/现场确认清单（指令 2.E；不据仓内查无断言设备无此能力）

1. 目标板固件代次：ADRC 运行字 0x05 还是 0x51？是否支持手协议 0x12？（决定主站 ADRC/手路径形态）
2. 急停位真源：UDP 协议仓无定义（勘误 #1 关联 ODE 勘误）——板端 ctl_status/驱动器层（bsp_mot_cia402 报警位表）哪层持有？
3. `UDP_DLY_TIME` 数值、udp_dly 计数单位、超时后板端终止态（看门狗行为）。
4. 底盘 `_MotorState_chassis.error`(uint32)/status(uint16) 位语义。
5. 零化查询帧的 id（main 发 0x00、feature 0x02）板端是否校验；全零帧会被板当控制帧执行吗（安全相关）。
6. 群控 0x7A 与单电机配置（feature 线）是否在产固件中存在——**SDK 线配置 PCL 模式走的是 main 的 bus 级路径**，两线对固件能力要求不同。
7. PCL tar_vel 语义（指令速度 vs yaml limit_vel，7d4c4bf）对应哪代固件预期。

## 7. 对融合路线的直接输入（供收口）

- **可先复用**：解码侧全部公式（两分支共识+真板实证）；帧布局；main mos_p20.yaml 作槽位映射**候选真源**。
- **必须等实机**：ADRC 代次、编码侧真板对拍、急停位/看门狗语义、实机 yaml 是否= main 版。
- **重写主站的设计含义**：feature 的"单电机配置+0x7A 群控"与 main 的"bus 级模式+闭环校验"是**两种模式管理范式**——我们 UdpMaster 的模式面要选其一或兼容两态；main 的 sendAndReceiveMatching（长度+id 双校验 50ms 预算）与"setJointCmd 失败不发布"值得采纳进主站收包纪律；main 的臂位置跳变 0.05rad 保护与 mos 我们的 write 层 clamp 分层同构，登记为对照项。
