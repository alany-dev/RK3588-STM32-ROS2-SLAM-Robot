#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <linux/can.h>

namespace robot_can_gateway
{

struct CanFrameSample
{
	struct can_frame frame{};
	uint64_t received_monotonic_ns{0};
	int64_t received_ros_ns{0};
};

// SPSC lock-free ring buffer. The reader timestamps frames before enqueue so
// telemetry without a sequence number can still be rejected when stale.
class CanRingBuffer
{
public:
	static constexpr size_t CAPACITY = 256;
	static_assert((CAPACITY & (CAPACITY - 1)) == 0,
		"CAPACITY must be power of 2 for fast modulo");

	CanRingBuffer() : head_(0), tail_(0) {}

	bool push(const struct can_frame &frame, uint64_t received_monotonic_ns,
		int64_t received_ros_ns)
	{
		size_t h = head_.load(std::memory_order_relaxed);
		size_t next = (h + 1) & (CAPACITY - 1);
		if (next == tail_.load(std::memory_order_acquire)) {
			return false;
		}
		buf_[h].frame = frame;
		buf_[h].received_monotonic_ns = received_monotonic_ns;
		buf_[h].received_ros_ns = received_ros_ns;
		head_.store(next, std::memory_order_release);
		return true;
	}

	size_t pop_all(CanFrameSample *out, size_t max)
	{
		size_t t = tail_.load(std::memory_order_relaxed);
		size_t h = head_.load(std::memory_order_acquire);
		size_t count = 0;
		while (t != h && count < max) {
			out[count++] = buf_[t];
			t = (t + 1) & (CAPACITY - 1);
		}
		if (count > 0) {
			tail_.store(t, std::memory_order_release);
		}
		return count;
	}

	size_t size() const
	{
		size_t h = head_.load(std::memory_order_acquire);
		size_t t = tail_.load(std::memory_order_acquire);
		return (h >= t) ? (h - t) : (CAPACITY - t + h);
	}

private:
	CanFrameSample buf_[CAPACITY];
	std::atomic<size_t> head_;
	std::atomic<size_t> tail_;
};

} // namespace robot_can_gateway
