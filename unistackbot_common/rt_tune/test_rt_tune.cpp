#include "rt_tune/rt_tune.hpp"
#include <initializer_list>
#include <cassert>
#include <cstdlib>
#include <sys/stat.h>
#include <sys/wait.h>

int main()
{
	using namespace unistackbot_common::rt_tune;
	std::int64_t runtime, period, old;
	assert(read_rt_throttle(runtime, period) == 0 && period > 0);
	std::printf("read-only kernel %lld/%lld us\n", (long long)runtime, (long long)period);
	char r[] = "/tmp/rt-runtime-XXXXXX", p[] = "/tmp/rt-period-XXXXXX";
	int fd = mkstemp(r);
	assert(fd >= 0 && write(fd, "950000\n", 7) == 7);
	close(fd);
	fd = mkstemp(p);
	assert(fd >= 0 && write(fd, "1000000\n", 8) == 8);
	close(fd);
	assert(disable_rt_throttle(&old, r) == 0 && old == 950000);
	assert(read_rt_throttle(runtime, period, r, p) == 0 && runtime == -1 && period == 1000000);
	assert(restore_rt_throttle(old, r) == 0);
	for (int invalid : {0, -2}) assert(restore_rt_throttle(invalid, r) == EINVAL);
	assert(read_rt_throttle(runtime, period, r, p) == 0 && runtime == old);
	assert(chmod(r, 0444) == 0);
	const auto pid = fork();
	assert(pid >= 0);
	if (!pid) {
		if (!geteuid()) assert(setuid(65534) == 0);
		_exit(disable_rt_throttle(nullptr, r) == EACCES ? 0 : 1);
	}
	int status;
	assert(waitpid(pid, &status, 0) == pid && status == 0);
	unlink(r);
	unlink(p);
	puts("PASS read, disable, restore, EINVAL, EACCES");
}
