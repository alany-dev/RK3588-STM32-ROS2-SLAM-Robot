#pragma once

#include <cerrno>
#include <sched.h>
#include <sys/mman.h>

namespace robot_can_gateway
{

// Returns 0 on success, otherwise the captured errno from sched_setscheduler.
// Memory locking is best effort. Never read errno after unrelated calls.
inline int set_realtime_priority(int priority)
{
	struct sched_param param = {};
	param.sched_priority = priority;
	if (sched_setscheduler(0, SCHED_FIFO, &param) != 0) return errno;
	(void)mlockall(MCL_CURRENT | MCL_FUTURE);
	return 0;
}

} // namespace robot_can_gateway
