#include "unistackbot_protocol/board_protocol.hpp"
#include <arpa/inet.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sys/socket.h>

using namespace unistackbot_protocol;

int main()
{
	const int fd = socket(AF_INET, SOCK_DGRAM, 0);
	sockaddr_in addr{};
	addr.sin_family = AF_INET;
	addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	socklen_t len = sizeof(addr);
	if (bind(fd, reinterpret_cast<sockaddr *>(&addr), len) ||
		getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len)) return 1;
	std::printf("%u\n", ntohs(addr.sin_port));
	std::fflush(stdout);
	int position[6]{};
	for (;;) {
		uint8_t rx[kControlFrameSize + 1], tx[kResponseFrameSize];
		sockaddr_in peer{};
		const auto size = recvfrom(fd, rx, sizeof(rx), 0, reinterpret_cast<sockaddr *>(&peer), &len);
		ControlFrameBits cmd{};
		if (size < 0 || !decodeControl(rx, size, cmd)) return 2;
		const auto stamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::steady_clock::now().time_since_epoch()).count();
		ResponseFrameBits response{};
		response.ts = cmd.ts;
		response.id = kRunResponseId;
		std::printf("%lld", static_cast<long long>(stamp));
		for (int i = 0; i < 6; ++i) {
			const auto & motor = cmd.bus[0].motor[i];
			auto & feedback = response.bus[0].motor[i];
			feedback.status = cmd.bus[0].ctrl_word;
			feedback.enable = motor.enable;
			const int delta = motor.tar_pos - position[i];
			if (motor.enable && delta) position[i] += std::copysign(std::ceil(std::abs(delta) * .2), delta);
			feedback.cur_pos = position[i];
			std::printf(" %d %d %d", motor.enable, motor.tar_pos, position[i]);
		}
		std::puts("");
		std::fflush(stdout);
		std::memcpy(tx, &response, sizeof(tx));  // V2 run replies use id 0x02.
		if (sendto(fd, tx, sizeof(tx), 0, reinterpret_cast<sockaddr *>(&peer), len) != sizeof(tx)) return 3;
	}
}
