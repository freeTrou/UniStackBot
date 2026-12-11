/*
 * fake_board_daemon —— 虚拟电机板 UDP 守护进程 (Phase 3)
 * 绑定 10086, 收 278B Control → FakeBoard::process → 回 474B Response。
 * 用法: ros2 run unistackbot_udp_board fake_board_daemon [port] (默认 10086)
 *   init_nonzero —— R1 反例初值: 臂电机 cur 起始 raw=1000+10*i (≈0.4+0.004i rad),
 *                   lift 起始 cur=−327680... 无偏公式解 0.45m; **仅当 enable=0 时保持**
 *                   (enable=1 照常回声跟随——模拟"未使能即保持原位"的真机行为)。
 */
#include <arpa/inet.h>
#include <csignal>
#include <cstdio>
#include <string>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstring>
#include <vector>

#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_protocol/fake_board.hpp"

using namespace unistackbot_protocol;

static std::atomic<bool> g_run{true};
static void on_sig(int) { g_run.store(false); }

int main(int argc, char ** argv)
{
	uint16_t port = 10086;   // 默认
	bool catastrophe = false;   // 注入模式: 全部 status=0x7E (板灾难仿真)
	bool init_nonzero = false;  // R1 反例: 非零初始位
	for (int i = 1; i < argc; ++i)   // 首个纯数字参数 (ros2 launch 注入 --ros-args 族不可作 port)
	{
		bool numeric = argv[i][0] != '\0';
		for (const char * q = argv[i]; *q != '\0'; ++q)
		{
			if (*q < '0' || *q > '9') { numeric = false; break; }
		}
		if (numeric) { port = static_cast<uint16_t>(std::atoi(argv[i])); continue; }
		if (std::string(argv[i]) == "catastrophe") { catastrophe = true; }
		if (std::string(argv[i]) == "init_nonzero") { init_nonzero = true; }
	}
	std::signal(SIGINT, on_sig);
	std::signal(SIGTERM, on_sig);

	const int s = socket(AF_INET, SOCK_DGRAM, 0);
	sockaddr_in addr{};
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = inet_addr("127.0.0.1");
	addr.sin_port = htons(port);
	if (bind(s, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0)
	{
		std::fprintf(stderr, "fake_board: bind 端口 %u 失败\n", port);
		return 1;
	}
	std::printf("fake_board: 监听 127.0.0.1:%u%s (Ctrl+C 退出)\n", port, catastrophe ? " [灾难注入]" : "");
	std::fflush(stdout);

	FakeBoard board;
	board.setCatastrophe(catastrophe);
	// R1 反例态: 各电机持久 cur (init_nonzero 初值非零; enable=0 保持, =1 跟随 tar)
	std::vector<int32_t> cur_pos(24 + 10, 0);
	if (init_nonzero)
	{
		for (int b = 0; b < 3; ++b)
		{
			for (int m = 0; m < 8; ++m) { cur_pos[b * 8 + m] = 1000 + 10 * m; }
		}
		// 臂初值 = 已知安全姿态 (反馈 rad = raw/2500 × direction; 2026-11-05 实锤:
		// 解码乘 direction——注入 raw 须按方向折算)。
		// 期望反馈: 左 [−0.2,0.55,0,−0.75,0.1,0,0.1] 右镜像 (右 j4 上限 0.01, −0.5 在内)。
		// 三重约束平衡 (实测踩坑链): 屈肘 −0.2 前臂贴胸 3.7cm 触碰撞保护; 直肘 −0.2
		// 腕径 0.881>0.840 超安全域; roll 0.55 外展 + 屈肘 −0.75: 腕径 0.856(−0.5) 仍超 0.840, 再屈。
		const int32_t kSafeLeft[7] = {-500, 1375, 0, 1875, -250, 0, -250};
		const int32_t kSafeRight[7] = {-500, -1375, 0, -1875, -250, 0, 250};
		for (int m = 0; m < 7; ++m)
		{
			cur_pos[0 * 8 + m] = kSafeLeft[m];    // bus1 左臂
			cur_pos[1 * 8 + m] = kSafeRight[m];   // bus2 右臂
		}
		cur_pos[24 + 8] = 327680;   // lift: 0.45m 无偏公式解 (0.5−cur×10/1000/65536)
	}
	uint8_t rxBuf[kControlFrameSize];
	uint8_t txBuf[kResponseFrameSize];
	uint64_t total = 0;
	while (g_run.load())
	{
		sockaddr_in from{};
		socklen_t flen = sizeof(from);
		const ssize_t n = recvfrom(s, rxBuf, sizeof(rxBuf), 0,
			reinterpret_cast<sockaddr *>(&from), &flen);
		if (n != static_cast<ssize_t>(kControlFrameSize))
			continue;
		ControlFrameBits cmd{};
		if (!decodeControl(rxBuf, static_cast<size_t>(n), cmd))
			continue;
		ResponseFrameBits rsp = board.process(cmd);
		if (init_nonzero)
		{
			// 状态化: enable=0 电机保持持久 cur (非零初值/停机保持); =1 跟随回声
			for (int b = 0; b < 3; ++b)
			{
				for (int m = 0; m < 8; ++m)
				{
					const std::size_t idx = b * 8 + m;
					if (cmd.bus[b].motor[m].enable) { cur_pos[idx] = cmd.bus[b].motor[m].tar_pos; }
					rsp.bus[b].motor[m].cur_pos = static_cast<int16_t>(cur_pos[idx]);
					rsp.bus[b].motor[m].cur_vel = 0;
					rsp.bus[b].motor[m].enable = 0;   // 未使能如实回 0
				}
			}
			if (cmd.bus_chassis.motor[8].enable) { cur_pos[24 + 8] = cmd.bus_chassis.motor[8].tar_pos; }
			rsp.bus_chassis.motor[8].cur_pos = cur_pos[24 + 8];
		}
		// V2: 原样字节回 (rsp.id=0x02 由 process 落章; encodeResponse 会强制 0x01=V1 落章)
		std::memcpy(txBuf, &rsp, sizeof(rsp));
		sendto(s, txBuf, sizeof(txBuf), 0,
			reinterpret_cast<const sockaddr *>(&from), flen);
		++total;
		if (total % 1000 == 0)
		{
			std::printf("fake_board: %llu 帧已处理\n", static_cast<unsigned long long>(total));
			std::fflush(stdout);
		}
	}
	close(s);
	std::printf("fake_board: 退出 (%llu 帧总计)\n", static_cast<unsigned long long>(total));
	return 0;
}
