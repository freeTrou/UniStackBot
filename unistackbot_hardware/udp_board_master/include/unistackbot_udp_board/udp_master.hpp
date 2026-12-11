#ifndef UNISTACKBOT_UDP_BOARD__UDP_MASTER_HPP_
#define UNISTACKBOT_UDP_BOARD__UDP_MASTER_HPP_
/*
 * UdpMaster —— MasterBase 第三实现 (2026-11-02 总线/协议拆分; serial/canfd 同款组织):
 * 总线骨架只留 IO 工程 (socket/总线循环/交换), 协议内芯住 unistackbot_protocol
 * (board_protocol V2 槽位换算族), 状态机住 unistackbot_statemachine (BoardSafety 臂 /
 * BoardChassisSafety bus4, A批 R4 分置)。
 *
 * **V2 (2026-11-04 评审 §12 批)**: encodeBoardControlV2/decodeBoardResponseV2, 槽位表
 * + 每总线模式字来自 MasterConfig (装配层建, validateBoardLayout 强制), 主站零机型知识。
 *
 * **A批 (2026-11-04 评审 §17.2, mos_design_review R1-R6/R9/R11)**:
 *   R11 收包   = 每个 UDP 数据报独立校验 (来源/精确 474B——1024B scratch 区分超长截断/
 *               id/布局解码) 后才提交; 拒绝包不覆盖已接受字节; 接收预算 8 报/拍。
 *   R6 单写者  = 外部 enable/disable/fault_clear/quick_stop 只投递原子意图 (位图邮箱);
 *               泵线程独占安全机 (消费意图/update/命令生成); state() 读泵发布的原子
 *               worst-of 快照。停止请求入邮箱不丢失。
 *   R3 三态    = 软停保持 (safety_stop=锚定实测位 kRun 零速, 不断能) / 驱动断能
 *               (disable, 显式操作员) / 通信失效 (失鲜冻结=最后锚定 pos+零速, 不重发
 *               非零速度旧目标)。quick_stop 锁存**不被任何 enable 清除**; 锁存时命令流
 *               作废——恢复=显式 fault_clear 事务 (复位拍+模式重握手+复位后合格帧) 完成
 *               时解锁并作废此前命令, 恢复后须新 publish_cmd, 旧目标不复活。
 *   R5 清故障  = 事务条件: 复位拍完成后到达的合格帧 + error==0 + status≠0x7E 才
 *               confirm; 旧回包/超时/0x7E 持续不解锁; 清故障与重新使能分走。
 *   R4 能力    = bus4 反馈无使能位: BoardChassisSafety (干净帧→kReady 永不 kEnabled);
 *               bus4 节点运动授权 = 模式确认证据 (bus confirmed && kReady), 臂节点 =
 *               enable 位证据 (kEnabled)。解码底盘 mode=kStop 不占位宣称。
 *   R2 新鲜度  = NodeSnapshot {valid, stamp_ns}: 仅合格新反馈推进; 失鲜发布 valid=false
 *               (历史值供诊断不冒充当前观测); take_state = 新帧判断 (重读同一快照 false)。
 *   R9 确认    = 0x72 参数在册时逐电机确认 (status==0x72 见于该总线**全部**在册 PCL
 *               电机才 pcl_done); 模式字确认须该总线全部在册槽 status==word。
 *
 * endpoint: "dest_ip:dest_port[:bind_port]" (bind 缺省 = dest_port)。
 */
#include <netinet/in.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "unistackbot_bus/master_base.hpp"
#include "unistackbot_statemachine/board_safety.hpp"
#include "unistackbot_statemachine/node_safety_factory.hpp"
#include "sp_latest/spsc_exchange_buffer.hpp"   // D1 FIX-4b: 槽所有权 CAS 交接 (无数据竞争; DynamicSpLatest 白名单不适用)

namespace unistackbot_udp_board
{

class UdpMaster final : public unistackbot_bus::MasterBase
{
public:
	UdpMaster() = default;
	~UdpMaster() override;

	[[nodiscard]] bool start(const unistackbot_bus::MasterConfig &cfg) override;
	void stop() override;

	void publish_cmd(const unistackbot_protocol::NodeCommand *cmds, std::size_t n) override;
	[[nodiscard]] bool take_state(std::vector<unistackbot_bus::NodeSnapshot> &out) override;

	// 意图接口 (A批 R6: 只投递原子邮箱, 泵下一拍消费; 跨线程可见不丢失)。
	// quick_stop 锁存的唯一出口 = fault_clear 复位事务完成 (R3)——单节点 enable 不清。
	void quick_stop() override { quick_stop_wanted_.store(true, std::memory_order_release); }
	void enable(std::uint8_t node_id) override;
	void disable(std::uint8_t node_id) override;
	void fault_clear() override;
	[[nodiscard]] unistackbot_statemachine::NeutralState state() const override;

	[[nodiscard]] unistackbot_bus::ParamStatus read_param(std::uint8_t, std::uint32_t,
		std::uint64_t &, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;   // 板协议无慢通道
	}
	[[nodiscard]] unistackbot_bus::ParamStatus write_param(std::uint8_t, std::uint32_t,
		std::uint64_t, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}

	// 组合根注册 ("udp" 进 createMaster 工厂; serial 同款显式调用)
	[[nodiscard]] static bool registerToMasterFactory();

	// 诊断面 (测试/E2E 证据; 快照读, 非契约接口)
	struct BoardDiag
	{
		std::uint8_t word[4] = {0, 0, 0, 0};       // 配置的每总线模式字
		bool pcl_done[4] = {false, false, false, false};
		bool confirmed[4] = {false, false, false, false};
		std::uint64_t rx_frames = 0;               // 合格反馈帧计数
		std::uint64_t last_rx_ns = 0;              // 最近合格反馈时刻 (0=从未)
		bool fresh = false;                        // 反馈是否在新鲜窗口内
		bool stop_latched = false;                 // quick_stop 锁存 (A批 R3)
	};
	[[nodiscard]] BoardDiag diag() const;

private:
	void pumpMain();
	[[nodiscard]] bool openSocket(const std::string &endpoint);

	// 装配态
	std::size_t n_{0};
	std::vector<std::unique_ptr<unistackbot_statemachine::NodeSafety>> safety_;
	unistackbot_protocol::BoardLayout layout_;
	std::chrono::nanoseconds period_{0};
	std::uint64_t fb_timeout_ns_{500000000};   // 反馈新鲜度上限 (cfg 覆写)
	int pump_prio_{85};
	int pump_cpu_{2};

	// 每总线模式握手状态 (pump 线程私有)
	std::uint8_t word_[4] = {0, 0, 0, 0};
	bool pcl_wanted_[4] = {false, false, false, false};
	bool pcl_pending_[4] = {false, false, false, false};
	bool pcl_done_[4] = {false, false, false, false};
	bool confirmed_[4] = {false, false, false, false};
	// R9: 每总线在册槽数 (确认须全部在册槽 status==word, 非任一)
	std::size_t bus_slots_[4] = {0, 0, 0, 0};
	std::size_t bus_pcl_slots_[4] = {0, 0, 0, 0};
	unistackbot_protocol::PclParam pcl_params_[unistackbot_protocol::kArmBusCount][unistackbot_protocol::kArmMotorsPerBus] = {};

	// IO
	int sock_{-1};
	struct sockaddr_in board_addr_
	{
	};
	std::uint16_t bind_port_{0};

	// 总线线程
	std::thread pump_;
	std::atomic<bool> running_{false};

	// ── 意图邮箱 (A批 R6: 外部线程只写此处; 泵消费后清零) ──
	std::atomic<std::uint64_t> enable_wanted_{0};     // 节点位图 (n_ ≤ 34 < 64)
	std::atomic<std::uint64_t> disable_wanted_{0};
	std::atomic<bool> fault_clear_wanted_{false};
	std::atomic<bool> quick_stop_wanted_{false};

	// ── 泵发布的观测快照 (外部只读) ──
	std::atomic<std::uint64_t> rx_count_{0};
	std::atomic<std::uint64_t> last_rx_ns_{0};
	std::atomic<std::uint8_t> worst_state_{0};        // NeutralState (泵 worst-of 聚合)
	std::atomic<std::uint8_t> pcl_done_bits_{0};
	std::atomic<std::uint8_t> confirmed_bits_{0};
	std::atomic<bool> stop_latched_a_{false};

	// 交换 (装配期定容, 元素=单节点, 容量=节点数; canfd 同款)
	unistackbot_common::SpscExchangeBuffer<unistackbot_protocol::NodeCommand> cmd_ch_;
	unistackbot_common::SpscExchangeBuffer<unistackbot_bus::NodeSnapshot> state_ch_;

	// 总线循环暂存 (pump 私有)
	std::vector<unistackbot_protocol::NodeCommand> cmd_rx_;
	std::vector<unistackbot_protocol::NodeFeedback> fb_buf_;
	std::vector<unistackbot_bus::NodeSnapshot> snap_;
	std::vector<unistackbot_protocol::NodeCommand> idle_;
	std::vector<unistackbot_protocol::NodeCommand> eff_;       // 门控后实际下发 (冻结锚来源)
	std::vector<std::uint8_t> node_bus_;                       // 节点→总线 (布局)
	std::vector<bool> node_chassis_;                           // R4: bus4 节点 (无使能位语义)
	std::uint64_t last_cmd_seq_{0};
	std::uint64_t invalidated_cmd_seq_{0};   // R3: 恢复完成时作废的命令流序号
	std::uint64_t last_state_seq_{0};        // R2: take_state 新帧判断
	bool prev_fresh_{false};
	bool stop_latched_{false};               // R3: 锁存 (出口=fault_clear 事务)
	bool recovery_pending_{false};           // R3: 复位事务进行中
	int reset_beats_left_{0};                // R5: 复位拍剩余 (完成后记录 beat)
	std::uint64_t reset_done_beat_{0};       // R5: 此 beat 之后的合格帧才可 confirm
	std::uint64_t beat_{0};
	std::uint8_t tx_[278];
	std::uint8_t rx_[474];
	std::uint8_t pcl_tx_[278];
	std::uint8_t scratch_[1024];             // R11: 大接收缓冲 (区分恰好 474 与超长截断)
};

}  // namespace unistackbot_udp_board
#endif  // UNISTACKBOT_UDP_BOARD__UDP_MASTER_HPP_
