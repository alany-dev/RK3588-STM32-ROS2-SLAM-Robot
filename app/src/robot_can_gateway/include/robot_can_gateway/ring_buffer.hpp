#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <linux/can.h>

namespace robot_can_gateway
{

struct ReceivedCanFrame {
	struct can_frame frame;
	int64_t steady_ns;  // CLOCK_MONOTONIC-like, used for integration and liveness
	int64_t ros_ns;     // ROS clock sampled immediately after read, used in headers
	int64_t realtime_rx_ns;  // Kernel receive timestamp used to reject queued stale status frames
};

// SPSC lock-free queue. Overflow is visible to the consumer; odometry must reset
// its dt baseline rather than integrate across a gap as if it were one 8 ms tick.
class CanRingBuffer
{
public:
	static constexpr size_t CAPACITY = 256;
	static_assert((CAPACITY & (CAPACITY - 1)) == 0, "CAPACITY must be power of 2");

	bool push(const ReceivedCanFrame &frame)
	{
		const size_t h = head_.load(std::memory_order_relaxed);
		const size_t next = (h + 1) & (CAPACITY - 1);
		if (next == tail_.load(std::memory_order_acquire)) return false;
		buf_[h] = frame;
		head_.store(next, std::memory_order_release);
		return true;
	}

	size_t pop_all(ReceivedCanFrame *out, size_t max)
	{
		size_t t = tail_.load(std::memory_order_relaxed);
		const size_t h = head_.load(std::memory_order_acquire);
		size_t count = 0;
		while (t != h && count < max) {
			out[count++] = buf_[t];
			t = (t + 1) & (CAPACITY - 1);
		}
		if (count > 0) tail_.store(t, std::memory_order_release);
		return count;
	}

private:
	ReceivedCanFrame buf_[CAPACITY];
	std::atomic<size_t> head_{0};
	std::atomic<size_t> tail_{0};
};

} // namespace robot_can_gateway
