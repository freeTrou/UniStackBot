#ifndef UNISTACKBOT_COMMON__RT_TUNE_HPP_
#define UNISTACKBOT_COMMON__RT_TUNE_HPP_

#include <unistd.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>

#include <cerrno>
#include <cstdint>
#include <charconv>
#include <fcntl.h>
#include <cstdio>
#include <cstring>
#include <pthread.h>

namespace unistackbot_common
{

/*
 * RtTune —— RT 线程调优的参数化应用 (2026-09-20, 阶段0 配套)。
 *
 * 供控制器在**自己的 RT 线程内**调用 (update() 首拍或线程入口)——
 * 亲和性与调度策略只能作用于调用线程自身 (pthread_self), 不能跨线程设置。
 *
 * 参数语义:
 *   cpu        -1 = 不绑定 (跟随调度器); 0..N-1 = 绑定指定核
 *   fifo_prio   0 = 不动调度策略 (SCHED_OTHER);
 *              >0 = SCHED_FIFO 该优先级 (需 root/CAP_SYS_NICE, 失败降级 SCHED_OTHER 并 WARN)
 *   nice_val    SCHED_OTHER 下的 nice 值 (仅 fifo_prio=0 时应用; FIFO 忽略 nice)
 *   name        线程名 (prctl, top/gdb 可见; nullptr = 不设)
 *
 * 返回值: 0 = 全部成功; 否则按位或的错误码 (见 enum)。失败不抛不崩 ——
 * 调优是性能优化, 不是正确性前提。
 */
namespace rt_tune
{

inline constexpr const char * kDefaultRtRuntimePath = "/proc/sys/kernel/sched_rt_runtime_us";
inline constexpr const char * kDefaultRtPeriodPath = "/proc/sys/kernel/sched_rt_period_us";

namespace detail
{
inline int read_us(const char * path, std::int64_t & value) noexcept
{
	const int fd = ::open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0) return errno;
	char buf[64];
	const auto n = ::read(fd, buf, sizeof(buf));
	const int rc = n < 0 ? errno : 0;
	::close(fd);
	if (rc) return rc;
	const auto result = std::from_chars(buf, buf + n, value);
	const auto * end = result.ptr;
	while (end < buf + n && (*end == '\n' || *end == ' ' || *end == '\t')) ++end;
	return result.ec == std::errc{} && end == buf + n && n < 64 ? 0 : EINVAL;
}
}  // namespace detail

[[nodiscard]] inline int read_rt_throttle(
	std::int64_t & runtime_us, std::int64_t & period_us,
	const char * runtime_path = kDefaultRtRuntimePath,
	const char * period_path = kDefaultRtPeriodPath) noexcept
{
	const int rc = detail::read_us(runtime_path, runtime_us);
	return rc ? rc : detail::read_us(period_path, period_us);
}

[[nodiscard]] inline int restore_rt_throttle(
	std::int64_t runtime_us = 950000, const char * runtime_path = kDefaultRtRuntimePath) noexcept
{
	if (runtime_us != -1 && runtime_us <= 0) return EINVAL;
	char buf[32];
	auto * end = std::to_chars(buf, buf + sizeof(buf) - 1, runtime_us).ptr;
	*end++ = '\n';
	const int fd = ::open(runtime_path, O_WRONLY | O_TRUNC | O_CLOEXEC);
	if (fd < 0) return errno;
	const auto n = ::write(fd, buf, end - buf);
	const int rc = n < 0 ? errno : (n == end - buf ? 0 : EIO);
	return ::close(fd) == 0 || rc ? rc : errno;
}

// Explicit operator action only. A runaway FIFO thread can starve the whole machine.
[[nodiscard]] inline int disable_rt_throttle(
	std::int64_t * prev_runtime_us = nullptr, const char * runtime_path = kDefaultRtRuntimePath) noexcept
{
	if (prev_runtime_us) {
		const int rc = detail::read_us(runtime_path, *prev_runtime_us);
		if (rc) return rc;
	}
	return restore_rt_throttle(-1, runtime_path);
}

enum Errors : int
{
	kOk = 0,
	kAffinityFailed = 1,    // 绑核失败 (核号越界/权限)
	kFifoFailed = 2,        // SCHED_FIFO 失败 (EPERM 为主, 降级 SCHED_OTHER)
	kNiceFailed = 4,        // nice 设置失败 (非特权加不高, 只能加低)
};

// Process-wide opt-in; call before starting realtime threads.
[[nodiscard]] inline int lock_memory() noexcept
{
	return ::mlockall(MCL_CURRENT | MCL_FUTURE) == 0 ? 0 : errno;
}

inline int apply(int cpu, int fifo_prio, int nice_val, const char * name)
{
	int rc = rt_tune::kOk;
	const long tid = ::syscall(SYS_gettid);

	if (name != nullptr)
	{
		prctl(PR_SET_NAME, name, 0, 0, 0);
	}

	// ---- 绑核 ----
	if (cpu >= 0)
	{
		cpu_set_t set;
		CPU_ZERO(&set);
		CPU_SET(cpu, &set);
		const int aff_rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
		if (aff_rc != 0)
		{
			rc |= rt_tune::kAffinityFailed;
			std::fprintf(stderr, "rt_tune[%s]: 绑核 %d 失败 (%s) — 继续未绑定\n", name ? name : "?", cpu, std::strerror(aff_rc));
		}
	}

	// ---- 调度策略 ----
	if (fifo_prio > 0)
	{
		sched_param sp{};
		sp.sched_priority = fifo_prio;
		if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
		{
			rc |= rt_tune::kFifoFailed;
			// 降级: SCHED_OTHER + 可配 nice (开发机无 root 的常态路径)
			std::fprintf(stderr, "rt_tune[%s]: SCHED_FIFO(%d) 失败 (%s) — 降级 SCHED_OTHER (生产需 root/cap_sys_nice)\n", name ? name : "?", fifo_prio, std::strerror(errno));
			if (nice_val != 0)
			{
				if (setpriority(PRIO_PROCESS, static_cast<id_t>(tid), nice_val) != 0)
				{
					rc |= rt_tune::kNiceFailed;
				}
			}
		}
		else if (nice_val != 0)
		{
			// FIFO 成功时 nice 无意义但设置无害; 保持语义干净: 忽略
		}
	}
	else if (nice_val != 0)
	{
		if (setpriority(PRIO_PROCESS, static_cast<id_t>(tid), nice_val) != 0)
		{
			rc |= rt_tune::kNiceFailed;
		}
	}

	// ---- 应用结果回显 (一次性, 验证面: top -H / taskset -pc) ----
	int policy = sched_getscheduler(0);
	sched_param cur{};
	sched_getparam(0, &cur);
	cpu_set_t got{};
	pthread_getaffinity_np(pthread_self(), sizeof(got), &got);
	char cores[256]{};
	std::size_t used = 0;
	for (int c = 0; c < CPU_SETSIZE; ++c)
	{
		if (CPU_ISSET(c, &got))
		{
			const auto remaining = sizeof(cores) - used;
			const int n = std::snprintf(cores + used, remaining, "%s%d", used ? "," : "", c);
			if (n < 0 || static_cast<std::size_t>(n) >= remaining) {
				cores[used] = '\0';
				break;
			}
			used += static_cast<std::size_t>(n);
		}
	}
	std::fprintf(stderr, "rt_tune[%s]: tid=%ld policy=%s prio=%d cores=[%s]\n", name ? name : "?", tid, (policy == SCHED_FIFO) ? "FIFO" : (policy == SCHED_RR ? "RR" : "OTHER"),
		cur.sched_priority, cores);
	return rc;
}

}  // namespace rt_tune
}  // namespace unistackbot_common
#endif  // UNISTACKBOT_COMMON__RT_TUNE_HPP_
