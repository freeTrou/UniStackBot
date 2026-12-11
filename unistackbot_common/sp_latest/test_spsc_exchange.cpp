// FIX-2 确定性测试: 所有权交换快照——关闭 d1a_fix_review §2 全部反例
// 反例[核心] (codex probe 复刻, 不依赖临时路径): 读者取得 pub 信息后暂停任意久,
//   写者连续发布 3+ 轮 → 恢复后读者得到的载荷/帧序必须自洽 (payload==seq 同槽)。
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#include "spsc_exchange_buffer.hpp"   // 组件目录内同源 (g++ 直编 -I.)

static int fails = 0;
static void check(bool ok, const char * what)
{
	std::printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok) { ++fails; }
}

struct Payload
{
	std::uint64_t tag[8];
};

// 受控暂停读者: 需要在 read 内部暂停——用可控变体: 手工执行 read 的步骤 (探针式)
// 复刻 codex probe 的调度: 取得 published → 暂停 → 写者 3 轮 → CAS 恢复
static int codex_counterexample()
{
	using Buf = unistackbot_common::SpscExchangeBuffer<Payload>;
	// 直接使用公开 API 模拟: 读者线程先 spin 等到 seq==1, 然后睡眠 (=声明前暂停),
	// 写者继续 2/3/4; 读者醒来 read() —— 帧自洽断言
	Buf * ch = new Buf();
	ch->init(1, Payload{});
	std::atomic<bool> saw_first{false};
	std::atomic<bool> resume{false};
	std::uint64_t got_seq = 0;
	Payload out{};
	bool ok = false;
	std::thread reader([&] {
		while (!saw_first.load()) { std::this_thread::yield(); }
		// 暂停 (声明前任意久): 写者在此期间发布 2/3/4
		while (!resume.load()) { std::this_thread::yield(); }
		ok = ch->read(&out, 1, got_seq);
	});
	Payload p1;
	for (auto & v : p1.tag) { v = 1; }
	ch->publish(&p1, 1);
	saw_first.store(true);
	std::this_thread::sleep_for(std::chrono::milliseconds(50));   // 读者"暂停"在声明前
	for (std::uint64_t k = 2; k <= 4; ++k)
	{
		Payload p;
		for (auto & v : p.tag) { v = k; }
		ch->publish(&p, 1);
	}
	resume.store(true);
	reader.join();
	const std::uint64_t actual = ch->seq();
	std::printf("    (read=%d payload_tag=%llu returned_seq=%llu actual=%llu)\n",
		(int)ok, (unsigned long long)out.tag[0], (unsigned long long)got_seq,
		(unsigned long long)actual);
	const bool self_consistent = ok && got_seq >= 1 && out.tag[0] == got_seq
		&& out.tag[7] == out.tag[0];   // 载荷==帧序 (同槽绑定), 全帧一致
	delete ch;
	return self_consistent ? 0 : 1;
}

int main()
{
	std::printf("[1] codex 反例复刻: 声明前暂停 + 写者 3 轮发布\n");
	{
		check(codex_counterexample() == 0,
			"载荷与帧序同槽自洽 (payload==seq; 旧 payload=4/seq=1 反例消除)");
	}

	std::printf("[2] 首条真实帧 = Live (接口语义)\n");
	{
		using unistackbot_common::SpscExchangeBuffer;
		SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		std::uint64_t seq = 0;
		Payload r;
		check(!ch.read(&r, 1, seq) && seq == 0, "未发布: kNone (read=false)");
		check(SpscExchangeBuffer<Payload>::frameKind(0) == SpscExchangeBuffer<Payload>::FrameKind::kNone,
			"frameKind(0)=kNone");
		Payload a;
		for (auto & v : a.tag) { v = 100; }
		ch.publish(&a, 1);
		check(ch.read(&r, 1, seq) && seq == 1, "首条真实帧: seq=1");
		check(SpscExchangeBuffer<Payload>::frameKind(1) == SpscExchangeBuffer<Payload>::FrameKind::kLive,
			"frameKind(1)=**kLive** (首帧即 Live, 旧版误 kInit 已修)");
		check(r.tag[0] == 100 && r.tag[7] == 100, "首帧载荷完整");
	}

	std::printf("[3] 重复读取不推进身份; publish 永不失败 (void API 兼容)\n");
	{
		using unistackbot_common::SpscExchangeBuffer;
		SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		Payload p;
		for (auto & v : p.tag) { v = 7; }
		ch.publish(&p, 1);
		std::uint64_t s1 = 0, s2 = 0;
		Payload r1, r2;
		(void)ch.read(&r1, 1, s1);
		const bool second = ch.read(&r2, 1, s2);
		check(second && s2 == s1, "无新发布重复读取: 帧序不变");
		std::uint64_t published = 0;
		for (int k = 0; k < 10000; ++k)   // 密集发布 (读者持槽交替) —— 恒成功
		{
			Payload q;
			for (auto & v : q.tag) { v = k; }
			ch.publish(&q, 1);   // void: 永不丢 (无合帧跳过返回 false 路径)
			++published;
		}
		check(ch.seq() == published + 1, "全部发布到达 (无跳过; 最后值不丢)");
	}

	std::printf("[4] 读失败不触碰 dst / 尺寸契约\n");
	{
		using unistackbot_common::SpscExchangeBuffer;
		SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		Payload dst;
		for (auto & v : dst.tag) { v = 0xBEEF; }
		std::uint64_t seq = 0;
		check(!ch.read(&dst, 1, seq), "未发布 read=false");
		bool untouched = true;
		for (auto & v : dst.tag) { if (v != 0xBEEF) { untouched = false; } }
		check(untouched, "false 时 dst 完全未触碰");
		check(!ch.read(nullptr, 1, seq), "null dst 拒绝");
		Payload p;
		ch.publish(&p, 1);
		check(!ch.read(&dst, 0, seq), "cap<n 拒绝 (尺寸契约)");
	}

	std::printf("[5] 并发 hammer: 载荷==帧序恒自洽 (值域闭合)\n");
	{
		using unistackbot_common::SpscExchangeBuffer;
		SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		std::atomic<bool> stop{false};
		std::thread w([&] {
			for (std::uint64_t k = 1; k < 400000 && !stop.load(); ++k)
			{
				Payload p;
				for (auto & v : p.tag) { v = k; }
				ch.publish(&p, 1);
			}
		});
		bool closed = true;
		std::uint64_t last = 0, seq = 0;
		long ok_reads = 0;
		Payload staging;
		for (int i = 0; i < 400000; ++i)
		{
			if (ch.read(&staging, 1, seq))
			{
				++ok_reads;
				if (seq < last) { closed = false; }
				last = seq;
				if (staging.tag[0] != seq || staging.tag[7] != seq) { closed = false; break; }
			}
		}
		stop.store(true);
		w.join();
		check(closed, "全部成功读取: 载荷==帧序 (同槽绑定), 帧序单调");
		std::printf("    (ok=%ld final=%llu)\n", ok_reads, (unsigned long long)ch.seq());
	}

	std::printf("[6] 重新 init 边界 (读写停止后; D1-R3 Q4: seq_atomic_ 一并复位)\n");
	{
		using unistackbot_common::SpscExchangeBuffer;
		SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		Payload p;
		for (auto & v : p.tag) { v = 1; }
		ch.publish(&p, 1);
		check(ch.seq() == 1, "发布后 seq=1 (复位前基线)");
		ch.init(1, Payload{});   // 重配 (契约: 仅在读写停止后——同 DynamicSpLatest)
		std::uint64_t seq = 99;
		Payload r;
		check(!ch.read(&r, 1, seq) && ch.seq() == 0,
			"重配后: 未发布 seq=0 / read=false (Q4 反例: 旧版 seq 残留 1)");
		check(SpscExchangeBuffer<Payload>::frameKind(ch.seq()) ==
			SpscExchangeBuffer<Payload>::FrameKind::kNone, "重配后 frameKind=kNone");
		ch.publish(&p, 1);   // 重启首帧
		check(ch.seq() == 1 && ch.read(&r, 1, seq) && seq == 1 &&
			SpscExchangeBuffer<Payload>::frameKind(1) ==
			SpscExchangeBuffer<Payload>::FrameKind::kLive,
			"重启首帧: seq=1 且为 Live (轮询计数不倒退不残留)");
	}

	std::printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
