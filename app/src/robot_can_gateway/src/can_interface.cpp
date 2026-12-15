#include "robot_can_gateway/can_interface.hpp"

#include "robot_can_gateway/can_protocol.hpp"

#include <cerrno>
#include <cstring>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <net/if.h>
#include <sys/time.h>
#include <unistd.h>

namespace robot_can_gateway
{

CanInterface::CanInterface()
	: sockfd_(-1), is_open_(false), last_read_timed_out_(false)
{
}

CanInterface::~CanInterface()
{
	close();
}

void CanInterface::set_last_error(const std::string &message)
{
	std::lock_guard<std::mutex> lock(error_mutex_);
	last_error_ = message;
}

std::string CanInterface::get_last_error() const
{
	std::lock_guard<std::mutex> lock(error_mutex_);
	return last_error_;
}

bool CanInterface::open(const std::string &ifname)
{
	if (is_open_.load(std::memory_order_acquire)) close();

	const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
	if (fd < 0) {
		set_last_error(std::string("socket() failed: ") + strerror(errno));
		return false;
	}

	struct ifreq ifr = {};
	strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
	if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
		set_last_error(std::string("ioctl(SIOCGIFINDEX) for ") + ifname +
			" failed: " + strerror(errno));
		::close(fd);
		return false;
	}

	struct sockaddr_can addr = {};
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	if (bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
		set_last_error(std::string("bind() failed: ") + strerror(errno));
		::close(fd);
		return false;
	}

	// Accept only standard-ID telemetry and reject extended/RTR frames.
	const canid_t telemetry_mask = CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG;
	const struct can_filter filters[] = {
		{protocol::CAN_ID_MOTOR_SPEED, telemetry_mask},
		{protocol::CAN_ID_MOTOR_PWM, telemetry_mask},
		{protocol::CAN_ID_IMU_ACCEL, telemetry_mask},
		{protocol::CAN_ID_IMU_GYRO_TEMP, telemetry_mask},
		{protocol::CAN_ID_SYS_STATUS, telemetry_mask},
		{protocol::CAN_ID_CALIB_REPLY, telemetry_mask}};
	if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters)) < 0) {
		set_last_error(std::string("setsockopt(CAN_RAW_FILTER) failed: ") + strerror(errno));
		::close(fd);
		return false;
	}

	// Wake reader every 100 ms so it can observe shutdown without fd races.
	const struct timeval receive_timeout{0, 100000};
	if (setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &receive_timeout,
		sizeof(receive_timeout)) < 0) {
		set_last_error(std::string("setsockopt(SO_RCVTIMEO) failed: ") + strerror(errno));
		::close(fd);
		return false;
	}

	int loopback = 0;
	(void)setsockopt(fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &loopback, sizeof(loopback));

	sockfd_.store(fd, std::memory_order_release);
	is_open_.store(true, std::memory_order_release);
	last_read_timed_out_.store(false, std::memory_order_relaxed);
	set_last_error("");
	return true;
}

bool CanInterface::read(struct can_frame *frame)
{
	last_read_timed_out_.store(false, std::memory_order_relaxed);
	const int fd = sockfd_.load(std::memory_order_acquire);
	if (!is_open_.load(std::memory_order_acquire) || fd < 0) {
		set_last_error("socket not open");
		return false;
	}

	const ssize_t n = ::read(fd, frame, sizeof(*frame));
	if (n < 0) {
		if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
			last_read_timed_out_.store(true, std::memory_order_relaxed);
			return false;
		}
		set_last_error(std::string("read() failed: ") + strerror(errno));
		return false;
	}
	if (n != static_cast<ssize_t>(sizeof(*frame))) {
		set_last_error("read() returned incomplete frame");
		return false;
	}
	return true;
}

bool CanInterface::timed_out() const
{
	return last_read_timed_out_.load(std::memory_order_relaxed);
}

bool CanInterface::write(const struct can_frame *frame)
{
	std::lock_guard<std::mutex> lock(socket_mutex_);
	const int fd = sockfd_.load(std::memory_order_acquire);
	if (!is_open_.load(std::memory_order_acquire) || fd < 0) {
		set_last_error("socket not open");
		return false;
	}
	const ssize_t n = ::write(fd, frame, sizeof(*frame));
	if (n < 0) {
		set_last_error(std::string("write() failed: ") + strerror(errno));
		return false;
	}
	if (n != static_cast<ssize_t>(sizeof(*frame))) {
		set_last_error("write() incomplete frame");
		return false;
	}
	return true;
}

void CanInterface::close()
{
	std::lock_guard<std::mutex> lock(socket_mutex_);
	is_open_.store(false, std::memory_order_release);
	const int fd = sockfd_.exchange(-1, std::memory_order_acq_rel);
	if (fd >= 0) ::close(fd);
}

bool CanInterface::is_open() const
{
	return is_open_.load(std::memory_order_acquire);
}

} // namespace robot_can_gateway
