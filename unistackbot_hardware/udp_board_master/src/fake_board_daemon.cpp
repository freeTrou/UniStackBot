/*
 * fake_board_daemon —— 虚拟电机板 UDP 守护进程 (Phase 3)
 * 绑定 10086, 收 278B Control → FakeBoard::process → 回 474B Response。
 * 用法: ros2 run unistackbot_udp_board fake_board_daemon [port] (默认 10086)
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

#include "unistackbot_protocol/board_protocol.hpp"
#include "unistackbot_protocol/fake_board.hpp"

using namespace unistackbot_protocol;

static std::atomic<bool> g_run{true};
static void on_sig(int) { g_run.store(false); }

int main(int argc, char ** argv)
{
	uint16_t port = 10086;   // 默认
	bool catastrophe = false;   // 注入模式: 全部 status=0x7E (板灾难仿真)
	for (int i = 1; i < argc; ++i)   // 首个纯数字参数 (ros2 launch 注入 --ros-args 族不可作 port)
	{
		bool numeric = argv[i][0] != '\0';
		for (const char * q = argv[i]; *q != '\0'; ++q)
		{
			if (*q < '0' || *q > '9') { numeric = false; break; }
		}
		if (numeric) { port = static_cast<uint16_t>(std::atoi(argv[i])); continue; }
		if (std::string(argv[i]) == "catastrophe") { catastrophe = true; }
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
		if (encodeResponse(rsp, txBuf, sizeof(txBuf)))
		{
			sendto(s, txBuf, sizeof(txBuf), 0,
				reinterpret_cast<const sockaddr *>(&from), flen);
		}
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
