#ifndef D1A_FIX__SPSC_EXCHANGE_BUFFER_HPP_
#define D1A_FIX__SPSC_EXCHANGE_BUFFER_HPP_
// FIX-2: SPSC 所有权交换快照 (确定性; d1a_fix_review §2 关闭口径)
//
// 所有权协议 (每槽原子状态 CAS 交接, 非观察推断):
//   槽状态 ∈ {kWriter, kPublished, kHeld}。不变量: 任一时刻 ≤1 个 kPublished
//   (当前发布) + ≤1 个 kHeld (读者持有) ⇒ ≥1 个 kWriter 供写者。
//   写者: 只写 kWriter 槽 → 载荷+帧序同槽写入 → release 发布 → 退役上一发布
//         (CAS kPublished→kWriter; 读者持有时失败, 留给读者退役)。
//   读者: CAS kPublished→kHeld 取得独占 → 拷贝载荷与帧序 (同槽绑定, 无错配窗口)
//         → **保持持有**; 见到更新帧时先退役旧持有 (store kWriter) 再取新。
//         重复读取 = 直接重拷自己持有的槽 (帧序不变, 不推进身份)。
//   读者声明前被抢占任意久: 其 CAS 命中的要么是同一槽的新完整帧 (元数据自洽),
//   要么失败有界重试——不可能读 kWriter 槽 (写者 memcpy 期间) = 无数据竞争。
//
// 语义: 首条真实帧 = kLive (seq 从 1); publish 恒成功 (void API 兼容, 无合帧跳过,
// 最后值不丢); read=false 时不触碰 dst; 重新 init 仅在读写停止后。
// SPSC 显式声明; init 后零分配零锁, 读者重试有界。
#include <atomic>
#include <thread>
#include "spsc_slot_exchange.hpp"
#include <cstdint>
#include <cstring>
#include <vector>

namespace unistackbot_common
{

enum class SlotOwner : std::uint8_t { kWriter = 0, kPublished, kHeld };
inline constexpr std::uint8_t kOwnerWriter = 0;
inline constexpr std::uint8_t kOwnerPublished = 1;
inline constexpr std::uint8_t kOwnerHeld = 2;

template <typename T>
class SpscExchangeBuffer
{
public:
	SpscExchangeBuffer() = default;
	SpscExchangeBuffer(const SpscExchangeBuffer &) = delete;
	SpscExchangeBuffer & operator=(const SpscExchangeBuffer &) = delete;

	void init(std::size_t n, const T & initial)
	{
		n_ = n;
		for (int s = 0; s < 3; ++s)
		{
			slots_[s].payload.assign(n, initial);
			slots_[s].frame_seq = 0;
			state_[s].store(kOwnerWriter, std::memory_order_relaxed);
		}
		published_.store(-1, std::memory_order_relaxed);
		seq_atomic_.store(0, std::memory_order_release);   // D1-R3 (Q4): 发布提示一并复位——
		                                                    // 重新 init 后未发布 seq=0/read=false
		reader_held_ = -1;
		reader_held_seq_ = 0;
		writer_free_ = 0;
		frame_counter_ = 0;
		protocol_violated_.store(false, std::memory_order_relaxed);   // 协议观察位同复位
	}

	[[nodiscard]] std::size_t size() const { return n_; }

	// 写者 (唯一)。恒成功: 不变量保证 ≥1 kWriter 槽。
	void publish(const T * data, std::size_t n)
	{
		if (data == nullptr || n != n_)
		{
			return;   // 尺寸契约 (调用方 bug; DynamicSpLatest 同形)
		}
		int s = writer_free_;
		if (state_[s].load(std::memory_order_acquire) != kOwnerWriter)
		{
			s = -1;
			for (int k = 1; k <= 2; ++k)   // 扫描其余槽 (acquire: 读者退役 store → 写者取得 HB)
			{
				const int cand = (writer_free_ + k) % 3;
				if (state_[cand].load(std::memory_order_acquire) == kOwnerWriter)
				{
					s = cand;
					break;
				}
			}
		}
		// 不变量下仍无 kWriter = 协议破坏 (多读者/多写者越界) —— 显式失败而非覆写他槽
		if (s < 0)
		{
			protocol_violated_.store(true, std::memory_order_relaxed);
			return;
		}
		Slot & slot = slots_[s];
		const std::uint64_t fseq = ++frame_counter_;
		std::memcpy(slot.payload.data(), data, n * sizeof(T));
		slot.frame_seq = fseq;                                          // 帧身份同槽绑定
		state_[s].store(kOwnerPublished, std::memory_order_release);    // 发布
		seq_atomic_.store(fseq, std::memory_order_release);   // 独立原子: 先发布计数再换索引
		const int prev = published_.exchange(s, std::memory_order_acq_rel);
		if (prev >= 0 && prev != s)
		{
			// 退役上一发布: CAS kPublished→kWriter (读者持有中则失败——读者退役时归还)
			std::uint8_t expect = kOwnerPublished;
			(void)state_[prev].compare_exchange_strong(expect, kOwnerWriter,
				std::memory_order_acq_rel, std::memory_order_relaxed);
		}
		writer_free_ = (s + 1) % 3;
	}

	void publish(const std::vector<T> & data) { publish(data.data(), data.size()); }

	// 读者 (唯一)。
	[[nodiscard]] bool read(T * dst, std::size_t cap, std::uint64_t & seq_out) const
	{
		if (dst == nullptr || cap < n_)
		{
			return false;
		}
		for (int attempt = 0; attempt < kReadRetries; ++attempt)
		{
			const int p = published_.load(std::memory_order_acquire);
			if (p < 0)
			{
				return false;   // 从未发布 (kNone)
			}
			// Q6 门闩: 停在交接窗口 (load 之后 CAS 之前) 直至测试放行
			if (auto * g = handoff_gate_.load(std::memory_order_relaxed))
			{
				while (!g->load(std::memory_order_acquire))
				{
					std::this_thread::yield();
				}
			}
			if (p == reader_held_)
			{
				// 当前发布仍是我持有的帧: 重复读取——重拷持有槽 (帧序不变)
				std::memcpy(dst, slots_[p].payload.data(), n_ * sizeof(T));
				seq_out = reader_held_seq_;
				return true;
			}
			// 有更新帧: 先退役旧持有 (≤1 Held 不变量), 再取新
			if (reader_held_ >= 0)
			{
				mutable_state(reader_held_)->store(kOwnerWriter, std::memory_order_release);
				reader_held_ = -1;
			}
			std::uint8_t expect = kOwnerPublished;
			mutable_state(p)->compare_exchange_strong(expect, kOwnerHeld,
				std::memory_order_acq_rel, std::memory_order_acquire);
			if (expect != kOwnerPublished)
			{
				continue;   // 该槽正被写/已退役——有界重试取最新
			}
			std::memcpy(dst, slots_[p].payload.data(), n_ * sizeof(T));   // 独占槽
			reader_held_seq_ = slots_[p].frame_seq;                        // 元数据同槽
			reader_held_ = p;                                              // 保持持有
			seq_out = reader_held_seq_;
			return true;
		}
		return false;   // 有界重试后未取得 (调用方保持旧值)
	}

	// D1-R2 修: seq() 改读**独立原子计数**——原实现无所有权读槽内普通 frame_seq
	// (写者可同时复用该槽 = 数据竞争, 无抑制 TSan exit=66 实证)。
	// 语义: 最近已完成发布的帧序 (与 read 返回的槽内帧序可能相差一拍——seq() 仅供
	// 轮询"有无新发布", 帧身份权威仍在 read 的同槽绑定)。
	[[nodiscard]] std::uint64_t seq() const
	{
		return seq_atomic_.load(std::memory_order_acquire);
	}

	// 协议破坏观察位 (多读者/多写者越界时置位——测试断言用)
	[[nodiscard]] bool protocolViolated() const { return protocol_violated_.load(std::memory_order_relaxed); }

	// 帧种类: 首条真实帧 = kLive (旧版 frameKind(1)=kInit 误判已修)
	enum class FrameKind { kNone = 0, kInit, kLive };
	static FrameKind frameKind(std::uint64_t seq)
	{
		return seq == 0 ? FrameKind::kNone : FrameKind::kLive;
	}

	// ── D1-R3 (Q6): 交接窗口测试门闩 (仅测试设置; 生产默认空 = 零开销) ──
	// read() 在 load(published_) 之后、CAS 之前: 若挂了 gate 则**自旋等 gate=true**
	// ——测试先把 gate 置 false, 读者确定性停在内部窗口正中, 写者趁隙多轮发布,
	// 再放行——精确复刻 codex 反例调度且驱动正式组件实际代码路径。
	void set_read_handoff_gate(const std::atomic<bool> * gate) const
	{
		handoff_gate_.store(gate, std::memory_order_relaxed);
	}

private:
	mutable std::atomic<const std::atomic<bool> *> handoff_gate_{nullptr};

private:
	struct Slot
	{
		std::vector<T> payload;
		std::uint64_t frame_seq = 0;
	};
	static constexpr int kReadRetries = 64;

	std::atomic<std::uint8_t> * mutable_state(int i) const
	{
		return const_cast<std::atomic<std::uint8_t> *>(&state_[i]);
	}

	std::size_t n_{0};
	Slot slots_[3];
	mutable std::atomic<std::uint8_t> state_[3] = {{kOwnerWriter}, {kOwnerWriter}, {kOwnerWriter}};
	mutable std::atomic<int> published_{-1};
	mutable std::atomic<std::uint64_t> seq_atomic_{0};   // D1-R2: seq() 独立原子 (零槽访问)
	mutable int reader_held_{-1};             // 读者私有 (const read 内改)
	mutable std::uint64_t reader_held_seq_{0};
	mutable std::atomic<bool> protocol_violated_{false};
	int writer_free_ = 0;                     // 写者私有
	std::uint64_t frame_counter_ = 0;         // 写者私有
};

}  // namespace unistackbot_common
#endif  // D1A_FIX__SPSC_EXCHANGE_BUFFER_HPP_
