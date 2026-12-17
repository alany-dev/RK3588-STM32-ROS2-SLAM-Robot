#include "robot_can_gateway/motion_test_lease.hpp"

#include <cstdint>

using robot_can_gateway::MotionTestLease;

int main()
{
	constexpr double wheelbase = 0.218;
	constexpr double steer_min = -25.0 * 0.01745329251994329577;
	constexpr double steer_max = 25.0 * 0.01745329251994329577;
	MotionTestLease lease(100);
	uint64_t token = 0;
	if (!lease.acquire(1'000'000'000ULL, MotionTestLease::MAX_DURATION_NS,
		0.05, 0.0, wheelbase, steer_min, steer_max, token) || token != 100) return 1;
	if (lease.state() != MotionTestLease::State::ACTIVE) return 2;
	if (lease.command(1'100'000'000ULL, token, 0.01, 0.01, wheelbase, steer_min, steer_max)) return 3;
	if (lease.state() != MotionTestLease::State::LOCKED || lease.vx() != 0.0) return 4;
	if (lease.reset(1'200'000'000ULL, 1'200'000'000ULL, true)) return 5;
	if (!lease.reset(2'200'000'000ULL, lease.last_terminal_ns(), true)) return 19;
	if (lease.acquire(2'200'000'000ULL, 3'000'000'000ULL, 0.05, 0.0,
		wheelbase, steer_min, steer_max, token)) return 6;
	if (lease.acquire(2'200'000'000ULL, MotionTestLease::MAX_DURATION_NS,
		0.051, 0.0, wheelbase, steer_min, steer_max, token)) return 7;
	if (!lease.acquire(2'300'000'000ULL, MotionTestLease::MAX_DURATION_NS,
		0.05, 0.0, wheelbase, steer_min, steer_max, token) || token != 101) return 8;
	if (lease.command(2'400'000'000ULL, token - 1, 0.05, 0.0, wheelbase, steer_min, steer_max)) return 9;
	if (!lease.command(2'500'000'000ULL, token, 0.05, 0.0, wheelbase, steer_min, steer_max)) return 10;
	if (!lease.tick(2'750'000'000ULL, true) || lease.state() != MotionTestLease::State::LOCKED) return 11;
	if (lease.reset(2'800'000'000ULL, lease.last_terminal_ns(), true)) return 12;
	if (!lease.reset(3'760'000'000ULL, lease.last_terminal_ns(), true)) return 20;
	if (!lease.acquire(3'800'000'000ULL, MotionTestLease::MAX_DURATION_NS,
		0.05, 0.0, wheelbase, steer_min, steer_max, token)) return 13;
	if (!lease.tick(5'800'000'000ULL, true) || lease.state() != MotionTestLease::State::LOCKED) return 14;
	if (lease.reset(6'100'000'000ULL, lease.last_terminal_ns(), true)) return 15;
	if (!lease.reset(6'810'000'000ULL, lease.last_terminal_ns(), true)) return 21;
	if (!lease.acquire(6'900'000'000ULL, MotionTestLease::MAX_DURATION_NS,
		0.05, 0.0, wheelbase, steer_min, steer_max, token)) return 16;
	if (!lease.tick(6'910'000'000ULL, false) || lease.state() != MotionTestLease::State::LOCKED) return 17;
	if (lease.reset(7'500'000'000ULL, 7'500'000'000ULL, true)) return 22;
	if (!lease.reset(8'510'000'000ULL, 7'500'000'000ULL, true)) return 23;
	if (!MotionTestLease::valid_command(0.05, 0.1, wheelbase, steer_min, steer_max) ||
		MotionTestLease::valid_command(0.05, 0.2, wheelbase, steer_min, steer_max) ||
		MotionTestLease::valid_command(0.01, 0.01, wheelbase, steer_min, steer_max)) return 18;
	if (!MotionTestLease::valid_command(0.05, -0.1, wheelbase,
		-30.0 * 0.01745329251994329577, 10.0 * 0.01745329251994329577) ||
		MotionTestLease::valid_command(0.05, 0.1, wheelbase,
		-30.0 * 0.01745329251994329577, 10.0 * 0.01745329251994329577)) return 24;
	return 0;
}
