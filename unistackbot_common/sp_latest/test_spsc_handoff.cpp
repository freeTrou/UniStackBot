// D1-R3 (Q6): 正式组件交接窗口测试——read() 内部门闩触发 codex 反例调度
// 确定性调度: gate=false → 读者线程进入 read (load published 后停在门闩) →
// 主线程连续发布 2/3/4 (写者趁隙复用槽) → gate=true 放行读者 CAS。
// 断言: 返回载荷与帧序同槽自洽; 无 codex payload=旧/seq=错配; 协议不变量。
#include <atomic>
#include <cstdio>
#include <thread>

#include "spsc_exchange_buffer.hpp"

static int fails = 0;
static void check(bool ok, const char * what)
{
	printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
	if (!ok) { ++fails; }
}

struct Payload
{
	std::uint64_t tag[8];
};

int main()
{
	printf("[正式组件交接窗口·确定性门闩] 读者停在 load→CAS 之间, 写者 3 轮发布\n");
	{
		unistackbot_common::SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		std::atomic<bool> gate{false};
		ch.set_read_handoff_gate(&gate);

		Payload p1;
		for (auto & v : p1.tag) { v = 1; }
		ch.publish(&p1, 1);   // 首帧 (读者将 load 的)

		std::atomic<bool> reader_started{false};
		Payload out{};
		std::uint64_t seq_out = 0;
		bool ok = false;
		std::thread reader([&] {
			reader_started.store(true);
			ok = ch.read(&out, 1, seq_out);   // 内部停在门闩, 直至放行
		});
		while (!reader_started.load()) { std::this_thread::yield(); }
		// 读者已在 read 内 (门闩前必过 load)。写者趁隙连续发布 2/3/4:
		for (std::uint64_t k = 2; k <= 4; ++k)
		{
			Payload p;
			for (auto & v : p.tag) { v = k; }
			ch.publish(&p, 1);
		}
		const std::uint64_t actual_before_release = ch.seq();
		check(actual_before_release == 4, "读者停在窗口时写者已完成 4 帧发布 (确定性复现)");

		gate.store(true);   // 放行
		reader.join();

		printf("    (read=%d payload=%llu returned_seq=%llu actual=%llu)\n",
			(int)ok, (unsigned long long)out.tag[0],
			(unsigned long long)seq_out, (unsigned long long)actual_before_release);
		// codex 反例断言: 返回载荷与**同槽帧序**自洽 (无论 CAS 命中新帧还是重试取最新,
		// payload==seq 恒成立; 旧排除集方案此调度下 payload=1/seq=1 但槽内容已是 frame4)
		check(ok && seq_out >= 1 && out.tag[0] == seq_out && out.tag[7] == seq_out,
			"正式组件: 载荷与帧序同槽自洽 (无 payload/seq 错配)");
		check(seq_out == 4, "窗口后 CAS 取得最新完整帧 (seq=4)");
		check(!ch.protocolViolated(), "协议不变量未破坏");
	}

	// 无门闩常态回归 (钩子空 = 零开销路径不受影响)
	printf("[常态回归] 无门闩并发 hammer\n");
	{
		unistackbot_common::SpscExchangeBuffer<Payload> ch;
		ch.init(1, Payload{});
		std::atomic<bool> stop{false};
		std::thread w([&] {
			for (std::uint64_t k = 1; k < 200000 && !stop.load(); ++k)
			{
				Payload p;
				for (auto & v : p.tag) { v = k; }
				ch.publish(&p, 1);
			}
		});
		bool closed = true;
		std::uint64_t seq = 0;
		Payload staging;
		for (int i = 0; i < 200000; ++i)
		{
			if (ch.read(&staging, 1, seq))
			{
				if (staging.tag[0] != seq || staging.tag[7] != seq) { closed = false; break; }
			}
		}
		stop.store(true);
		w.join();
		check(closed, "常态: 载荷==帧序 (门闩空路径零影响)");
	}

	printf("\n%d 项 FAIL\n", fails);
	return fails == 0 ? 0 : 1;
}
