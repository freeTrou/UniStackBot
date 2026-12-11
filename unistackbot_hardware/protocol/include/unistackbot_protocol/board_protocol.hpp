#ifndef UNISTACKBOT_PROTOCOL__BOARD_PROTOCOL_HPP_
#define UNISTACKBOT_PROTOCOL__BOARD_PROTOCOL_HPP_
/*
 * Lumos UDP 电控板帧契约 (Phase 0B 2026-10-30 动工; 2026-11-02 协议轴归位——
 * 自 udp_board_master 包迁入 protocol 包, 总线骨架 (UdpMaster) 只留 IO 工程, serial 先例同款)
 *
 * golden 来源 (单一事实源, 按可信度排序):
 *   1. debug/example_run_frames.md 字节实录 (mos_hal2.0 @ origin/feature/single-motor-control)
 *      —— ODE 已警告 protocol.h 与实跑有漂移, 以实录为准;
 *   2. mos_hal2.0/include/mos_hal/protocol.h (vendored 位域结构照抄于此, 布局权威 = 编译器实测)
 *
 * 帧形态 (pack(1), 小端):
 *   Control  278B = ts(1)+id(1,0x02)+bus[3]×65(臂/头)+bus_chassis(81)   [主机→板]
 *   Response 474B = ts(1)+id(1,0x01)+bus[3]×96(臂/头)+bus_chassis(184)  [板→主机]
 *   Query      2B = ts+id(0x00) —— 注: HAL main tip 用零化 Control 帧当 Query (漂移在案)
 *
 * 数值语义: 本层只做 raw 计数 ↔ 字节的搬运, 不定标 (tar_vel raw ≈ rad/s×1000 见实录;
 * 逐关节 direction/增益定标住 HAL 标定 yaml → 装配层)。
 *
 * 位域前提声明: vendored 结构体布局依赖小端 + gcc 位域分配规则, 与板固件/原 HAL 同族
 * 编译目标 (x86/AArch64 gcc) 一致——static_assert 锁全族尺寸, 黄金测试字节级对拍。
 */
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "unistackbot_protocol/protocol_core.hpp"   // NodeCommand/NodeFeedback (中立词汇)

namespace unistackbot_protocol
{

// ---- 帧常量 (实测/golden) ----
inline constexpr size_t kControlFrameSize = 278;
inline constexpr size_t kResponseFrameSize = 474;
inline constexpr uint8_t kControlFrameId = 0x02;
inline constexpr uint8_t kResponseFrameId = 0x01;
inline constexpr uint8_t kQueryFrameId = 0x00;
inline constexpr size_t kArmBusCount = 3;          // 臂×2 + 头 (bus[0..2])
inline constexpr size_t kArmMotorsPerBus = 8;      // _BusCmd/_BusState 每总线 8 电机
inline constexpr size_t kChassisMotorCount = 10;   // 底盘 10 电机 (4 舵 + 4 驱 + 备)
inline constexpr size_t kChassisCmdOffset = 197;   // Control 内 bus_chassis 起始 (2 + 3×65)
inline constexpr size_t kChassisCmdMotorBase = 198;
inline constexpr size_t kChassisStateOffset = 290; // Response 内 bus_chassis 起始 (2 + 3×96)

// ---- 控制模式字 (ctrl_word / status 共用语义, protocol.h 原注释) ----
inline constexpr uint8_t kCtrlWordQuery = 0x0;     // 获取数据
inline constexpr uint8_t kCtrlWordReset = 0x1;     // 复位
inline constexpr uint8_t kCtrlWordPdMit = 0x3;     // PD/MIT 控制
inline constexpr uint8_t kCtrlWordPcl = 0x4;       // PCL (夹爪)
inline constexpr uint8_t kCtrlWordAdrc = 0x5;      // ADRC
inline constexpr uint8_t kCtrlWordSpeedPi = 0x6;   // 速度 PI (底盘)
inline constexpr uint8_t kCtrlWordCatastrophe = 0x7E; // 灾难性故障

#pragma pack(push, 1)
// ---- vendored 位域结构 (照抄 protocol.h 原声明; 布局权威) ----
struct MotorCmdBits
{
	uint8_t enable : 1;
	uint16_t kd_ki : 10;
	uint16_t kp : 11;
	int16_t tar_tor : 12;
	int16_t tar_vel : 15;
	int16_t tar_pos : 15;
};
static_assert(sizeof(MotorCmdBits) == 8, "MotorCmdBits size");

struct MotorStateBits
{
	uint8_t status : 8;      // 同 ctrl_word 语义 (0x3=PD/MIT ...)
	uint8_t res : 4;
	uint8_t heart_beat : 1;
	uint8_t enable : 1;
	uint8_t error : 8;       // 位掩码: 1 模式无效 2 过压 4 欠压 8 过速 16 过温 32 过流 255 掉线
	int8_t temp : 8;
	int16_t cur_tor : 12;
	int16_t cur_vel : 15;
	int16_t cur_pos : 15;
};
static_assert(sizeof(MotorStateBits) == 9, "MotorStateBits size");

struct WrenchBits
{
	float fx, fy, fz, mx, my, mz;
};
static_assert(sizeof(WrenchBits) == 24, "WrenchBits size");

struct MotorStateChassisBits
{
	int32_t cur_vel;
	int32_t cur_pos;
	int16_t cur_tor;
	uint16_t status;
	uint32_t error;
};
static_assert(sizeof(MotorStateChassisBits) == 16, "MotorStateChassisBits size");

struct BusCmdBits
{
	uint8_t ctrl_word;
	MotorCmdBits motor[kArmMotorsPerBus];
};
static_assert(sizeof(BusCmdBits) == 65, "BusCmdBits size");

struct BusCmdChassisBits
{
	uint8_t ctrl_word;
	MotorCmdBits motor[kChassisMotorCount];
};
static_assert(sizeof(BusCmdChassisBits) == 81, "BusCmdChassisBits size");

struct BusStateBits
{
	MotorStateBits motor[kArmMotorsPerBus];
	WrenchBits wrench;
};
static_assert(sizeof(BusStateBits) == 96, "BusStateBits size");

struct BusStateChassisBits
{
	MotorStateChassisBits motor[kChassisMotorCount];
	WrenchBits wrench;
};
static_assert(sizeof(BusStateChassisBits) == 184, "BusStateChassisBits size");

struct PclParamBits
{
	std::uint8_t enable : 1;
	std::uint16_t reserved1 : 8;
	std::uint16_t limit_tor : 12;
	std::uint16_t reserved2 : 11;
	std::uint16_t reserved3 : 16;
	std::uint16_t ki : 16;
};
static_assert(sizeof(PclParamBits) == 8, "PclParamBits size");

struct BusPclBits
{
	std::uint8_t ctrl_word;   // 0x72
	PclParamBits motor[kArmMotorsPerBus];
};
static_assert(sizeof(BusPclBits) == 65, "BusPclBits size");

struct ControlFrameBits
{
	uint8_t ts;
	uint8_t id;
	BusCmdBits bus[kArmBusCount];
	BusCmdChassisBits bus_chassis;
};
static_assert(sizeof(ControlFrameBits) == kControlFrameSize, "ControlFrameBits size");

struct ResponseFrameBits
{
	uint8_t ts;
	uint8_t id;
	BusStateBits bus[kArmBusCount];
	BusStateChassisBits bus_chassis;
};
static_assert(sizeof(ResponseFrameBits) == kResponseFrameSize, "ResponseFrameBits size");
#pragma pack(pop)

// ---- 中立词汇聚合编解码 (2026-11-02 总线/协议拆分: UdpMaster 消费; 整板帧族) ----
// 形态注: 本族为 **聚合帧协议** —— 一帧载全机节点, 与 per-node ProtocolCore
// (encode 单节点一帧) 并列的 codec 形状, 不入 per-node 工厂; EC domain 同款预告。
// ⚠ 下方 V1 (×1000 统一定标/连续槽序/固定 id) 已被 V2 取代 (2026-11-04 arm_lift 批,
// 见下)——仅存量为 golden 测试与过渡期保留, 新代码一律用 V2。
inline constexpr double kBoardScale = 1000.0;

// ---- V2: 槽位换算族 (2026-11-04; 证据 = mos_hal2.0@67a0a0c socket_node.cpp 逐行源码,
// TX :396-410 / RX :484-505 / PCL 参数 :292-293; S0B HAL 对账报告公式表) ----
// 纪律 (执行单 §11): TX 与 RX 换算**分别实现** (lift RX 固定 ×(−1)+0.5m 偏置, 非 TX 逆);
// 浮点→raw 前校验有限值与位宽 (越界拒收, 不靠位域截断); 方向住配置 (机型 yaml direction[],
// bus4 槽 0/3 的 RX 硬编码反号显式建为 rx_extra_sign, 不并入 direction 破坏 TX 对称)。
enum class SlotKind : std::uint8_t
{
	kUnused = 0,   // 空槽: 帧内占位零载荷 (物理 10 槽定长布局保留)
	kArmHead,      // bus[0..2]: rad / rad/s
	kWheelDrive,   // bus4 槽 0-3 (关节输出端): rad / rad/s
	kSteer,        // bus4 槽 4-7 (转向): rad / rad/s
	kLift,         // bus4 槽 8 (丝杆升降): m / m/s
};

struct SlotConv
{
	SlotKind kind{SlotKind::kUnused};
	double direction{1.0};     // ±1: HAL yaml direction[], TX/RX 共用
	double rx_extra_sign{1.0}; // 仅 RX 额外反号 (bus4 槽 0/3 = −1; 源码 :490-493 硬编码)
	double pcl_kp{0.0};        // PCL 位置刚度 [vendor 单位] (源码 :455 /0.5 落 11 位; 装配层注入)
	double pcl_kd{0.0};        // PCL 速度刚度 (源码 :456 /0.05 落 10 位)
	std::uint8_t bus{0};
	std::uint8_t motor{0};
};

// 槽位表 (装配层由机型 yaml 建: joint→bus/slot/kind/direction; 节点表序 = slots 序)
struct BoardLayout
{
	std::vector<SlotConv> slots;
};

// 装配期布局校验 (2026-11-04 评审 §12.1-3; 编解码入口内部同源调用, 不受信输入封闭):
//   ① 非空槽物理地址唯一 (两逻辑节点映射同一 bus/motor 拒——命令门控防不住 RX 别名)
//   ② bus/motor/kind 组合合法 (kArmHead: bus<3+motor<8; kWheelDrive: bus4 槽 0-3;
//      kSteer: bus4 槽 4-7; kLift: bus4 槽 8——kind 与物理通道错配 = 换算公式用错)
//   ③ direction/rx_extra_sign 有限且 ∈ {+1,−1} (HAL yaml 词表; 中间值无证据)
//   ④ pcl_kp/pcl_kd 有限且 ≥0
// why 非空时给出首个失败原因 (装配层 fail-fast 消息; 校验期非 RT, 分配可接受)。
[[nodiscard]] bool validateBoardLayout(const BoardLayout & layout, std::string * why = nullptr);

// TX 公式族 (物理→raw; 位摆放 int16(x×2)>>1 逐位复刻 HAL, 含越界截断语义)
// scale: kArmHead pos 0.0004/vel 0.001; 底盘 pos 0.0002/vel 0.003; kLift pos 0.00004/vel 0.0001
[[nodiscard]] bool slotEncodeCommand(const SlotConv & slot, double position, double speed,
	std::int16_t & raw_pos, std::int16_t & raw_vel);
// RX 公式族 (raw→物理; lift: pos=cur_pos×10/1000/65536×(−1)+0.5 [无 direction], vel=cur_vel×10/1000/(4096×256);
// tau: 臂=cur_tor×0.2×dir / 底盘=cur_tor×dir(×rx_extra_sign) / lift=cur_tor×dir —— 源码 :484-505 全族)
[[nodiscard]] bool slotDecodeFeedback(const SlotConv & slot, std::int32_t cur_pos, std::int32_t cur_vel,
	std::int16_t cur_tor, double & position, double & speed, double & tau);

// 运行帧 V2: cmds[节点序] + 槽位表 + **每总线 ctrl_word[4]** (按通道模式, 执行单 §11.3——
// 双臂 PCL 与 bus4 各自定值, 不统一)。禁用槽 (mode 非 kRun/kEnable 或 kind kUnused):
// enable=0 + 零载荷 (最终门控的帧面; 使能/锁存语义住总线层)。PCL 总线的 kp/kd/tar_tor 消费
// cmds[].kp/.kd/.tau (vendor 值, /0.5、/0.05、/0.2 定标源码 :451-457)。
// **查询字防线 (§12.1-5)**: 槽所在总线的 ctrl_word==kCtrlWordQuery(0x00) 时启用槽拒收
// ——零化帧 = 查询形态, 携带使能/载荷的查询帧无 HAL 佐证, 帧面拒绝 (运动门控主责在主站)。
// 布局须过 validateBoardLayout (入口内部强制, 失败整帧拒收——不信任调用方自律)。
// 事务性: 全部校验先行, 失败时 out 不写任何字节。
[[nodiscard]] bool encodeBoardControlV2(const NodeCommand * cmds, std::size_t n, const BoardLayout & layout,
	const std::uint8_t ctrl_word[4], std::uint8_t * out, std::size_t cap);

// 运行反馈 V2: **期望 id 参数化** (执行单 §11.4——运行反馈/查询/模式应答各自声明,
// 不统一 0x02 也不无条件放行未知 id; 运行路径用 kRunResponseId, 真板实录值)。
// 事务性 (§12.1-4): 先完整校验 (布局/长度/id/地址), 暂存解码, 成功才整帧发布——
// 任何失败不修改 fbs、不发布部分快照 (刷新反馈时刻的裁决归调用方/主站)。
// kUnused 空槽 (§12.1-2): 不读帧内任何字节, 输出**确定的未配置态** (全零 + kStop)
// ——不镜像默认地址 (0,0) 上真实电机的 status/error/enable。
inline constexpr std::uint8_t kRunResponseId = 0x02;   // capture.txt 真板回包 id (S0B 证据)
[[nodiscard]] bool decodeBoardResponseV2(const std::uint8_t * buf, std::size_t len, const BoardLayout & layout,
	std::uint8_t expected_id, NodeFeedback * fbs, std::size_t n);

// PCL 补充字帧 (PCLConfg 278B, 目标总线 ctrl_word=0x72): limit_tor/Ki ×10 定标 (源码 :292-293);
// 其余总线 ctrl_word=0x00 零载荷。确认条件: 回包该总线 motor.status==0x72 (状态机批次消费)。
struct PclParam
{
	bool enable{false};
	double limit_tor{0.0};   // N·m (vendor)
	double ki{0.0};          // vendor
};
[[nodiscard]] bool encodePclConfigFrame(std::uint8_t target_bus, const PclParam per_motor[kArmMotorsPerBus],
	std::uint8_t * out, std::size_t cap);

// 命令: n 个中立 NodeCommand (槽序 = 节点表序, n≤kArmBusCount×kArmMotorsPerBus)
// → 278B Control 帧。mode: kRun/kEnable→enable=1, 其余→0; 非有限值拒收。
// ctrl_word 覆盖 (默认 PD/MIT): 主站清故障拍发 kCtrlWordReset (0x1, M4 验证)。
[[nodiscard]] bool encodeBoardControl(const NodeCommand * cmds, std::size_t n,
	std::uint8_t * out, std::size_t cap, std::uint8_t ctrl_word = kCtrlWordPdMit);

// 反馈: 474B Response 帧 → n 个 NodeFeedback (node_id=槽序)。
// state_raw 打包 = (enable<<8)|status (BoardSafety 消费); error_raw = 错误位掩码原样。
[[nodiscard]] bool decodeBoardResponse(const std::uint8_t * buf, std::size_t len,
	NodeFeedback * fbs, std::size_t n);

// ---- 字节级纯函数 (对拍 fake_motor.py 的小端整帧解释; 失败不改 out, 显式错误流) ----
// 注: 本族只覆盖 Control/Response 两帧; Query (2B, id=0x00) 与 HAL main tip 的
// "零化 Control 当 Query" 漂移形态归主站批次处理 (届时加 encodeQuery/守门)。
// 位域字段值域: 15 位有符号 [-16384, 16383] / 12 位 [-2048, 2047] / kp 11 位 [0,2047] /
// kd_ki 10 位 [0,1023]——本层纯搬运不做范围检查 (越界赋值按 C++ 位域语义截断, 调用方自律)。

// 命令帧: 场景值 → 字节 (len 必须为 kControlFrameSize; id 写 kControlFrameId)
[[nodiscard]] bool encodeControl(const ControlFrameBits & in, uint8_t * out, size_t len);
// 命令帧字节 → 场景值 (长度/帧头 id 校验, 任一不符返回 false)
[[nodiscard]] bool decodeControl(const uint8_t * buf, size_t len, ControlFrameBits & out);
// 反馈帧同款
[[nodiscard]] bool encodeResponse(const ResponseFrameBits & in, uint8_t * out, size_t len);
[[nodiscard]] bool decodeResponse(const uint8_t * buf, size_t len, ResponseFrameBits & out);

// 便捷访问 (golden 实录的偏移口径, 供测试/FakeBoard 核对用; 越界由 len 校验前置保证)
[[nodiscard]] const MotorCmdBits * chassisCmdMotor(const ControlFrameBits & f, size_t i);
[[nodiscard]] const MotorStateChassisBits * chassisStateMotor(const ResponseFrameBits & f, size_t i);

}  // namespace unistackbot_protocol
#endif  // UNISTACKBOT_PROTOCOL__BOARD_PROTOCOL_HPP_
