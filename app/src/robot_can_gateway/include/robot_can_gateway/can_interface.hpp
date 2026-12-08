#pragma once

#include <atomic>
#include <chrono>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <mutex>
#include <string>

namespace robot_can_gateway
{

class CanInterface
{
public:
	CanInterface();
	~CanInterface();

	CanInterface(const CanInterface &) = delete;
	CanInterface &operator=(const CanInterface &) = delete;

	// All socket operations are non-blocking. Open failures are fatal to the node.
	bool open(const std::string &ifname);

	// EINTR is retried; kNoData means the non-blocking socket has no frame.
	enum class ReadResult { kFrame, kNoData, kError };
	ReadResult read(struct can_frame *frame, int64_t *realtime_rx_ns = nullptr);

	// Retry EINTR and wait at most write_timeout for a busy socket.
	bool write(const struct can_frame *frame,
		std::chrono::milliseconds write_timeout = std::chrono::milliseconds(20));

	// shutdown() wakes pending I/O before close(). Safe from another thread.
	void close();

	bool is_open() const;
	std::string get_last_error() const;

private:
	void set_last_error(const std::string &error);

	std::atomic<int> sockfd_;
	std::atomic<bool> is_open_;
	mutable std::mutex error_mutex_;
	std::string last_error_;
};

} // namespace robot_can_gateway
