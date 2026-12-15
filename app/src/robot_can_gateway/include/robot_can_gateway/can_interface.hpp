#pragma once

#include <atomic>
#include <mutex>
#include <linux/can.h>
#include <linux/can/raw.h>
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

	// Open a classic CAN socket and restrict reception to the v4 telemetry IDs.
	bool open(const std::string &ifname);

	// Blocking read with a short receive timeout so shutdown is interruptible.
	bool read(struct can_frame *frame);
	bool timed_out() const;

	bool write(const struct can_frame *frame);
	void close();
	bool is_open() const;
	std::string get_last_error() const;

private:
	void set_last_error(const std::string &message);
	std::mutex socket_mutex_;
	std::atomic<int> sockfd_;
	std::atomic<bool> is_open_;
	std::atomic<bool> last_read_timed_out_;
	mutable std::mutex error_mutex_;
	std::string last_error_;
};

} // namespace robot_can_gateway
