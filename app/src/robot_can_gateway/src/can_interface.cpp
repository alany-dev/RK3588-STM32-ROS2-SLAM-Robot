#include "robot_can_gateway/can_interface.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <poll.h>
#include <net/if.h>
#include <time.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

namespace robot_can_gateway
{

CanInterface::CanInterface() : sockfd_(-1), is_open_(false) {}

CanInterface::~CanInterface()
{
	close();
}

bool CanInterface::open(const std::string &ifname)
{
	close();
	const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
	if (fd < 0) {
		set_last_error(std::string("socket() failed: ") + std::strerror(errno));
		return false;
	}
	sockfd_.store(fd, std::memory_order_release);

	struct ifreq ifr = {};
	if (ifname.empty() || ifname.size() >= IFNAMSIZ) {
		set_last_error("CAN interface name is empty or too long");
		close();
		return false;
	}
	std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
	if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
		set_last_error(std::string("ioctl(SIOCGIFINDEX) for ") + ifname +
			" failed: " + std::strerror(errno));
		close();
		return false;
	}

	struct sockaddr_can addr = {};
	addr.can_family = AF_CAN;
	addr.can_ifindex = ifr.ifr_ifindex;
	if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
		set_last_error(std::string("bind() failed: ") + std::strerror(errno));
		close();
		return false;
	}

	int loopback = 0;
	if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_RECV_OWN_MSGS, &loopback,
		sizeof(loopback)) < 0) {
		set_last_error(std::string("setsockopt(CAN_RAW_RECV_OWN_MSGS) failed: ") +
			std::strerror(errno));
		close();
		return false;
	}
	const int timestamps = 1;
	if (::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &timestamps, sizeof(timestamps)) < 0) {
		set_last_error(std::string("setsockopt(SO_TIMESTAMPNS) failed: ") +
			std::strerror(errno));
		close();
		return false;
	}
	set_last_error("");
	is_open_.store(true, std::memory_order_release);
	return true;
}

CanInterface::ReadResult CanInterface::read(struct can_frame *frame, int64_t *realtime_rx_ns)
{
	if (frame == nullptr || !is_open_.load(std::memory_order_acquire)) {
		set_last_error("socket not open");
		return ReadResult::kError;
	}
	for (;;) {
		const int fd = sockfd_.load(std::memory_order_acquire);
		if (fd < 0) return ReadResult::kError;
		char control[CMSG_SPACE(sizeof(struct timespec))] = {};
		struct iovec iov = {frame, sizeof(struct can_frame)};
		struct msghdr msg = {};
		msg.msg_iov = &iov;
		msg.msg_iovlen = 1;
		msg.msg_control = control;
		msg.msg_controllen = sizeof(control);
		const ssize_t n = ::recvmsg(fd, &msg, 0);
		if (n == static_cast<ssize_t>(sizeof(struct can_frame))) {
			if (realtime_rx_ns != nullptr) {
				*realtime_rx_ns = 0;
				for (struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr;
					cmsg = CMSG_NXTHDR(&msg, cmsg)) {
					if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_TIMESTAMPNS &&
						cmsg->cmsg_len >= CMSG_LEN(sizeof(struct timespec))) {
						const auto *timestamp = reinterpret_cast<const struct timespec *>(
							CMSG_DATA(cmsg));
						*realtime_rx_ns = static_cast<int64_t>(timestamp->tv_sec) * 1'000'000'000LL +
							timestamp->tv_nsec;
						break;
					}
				}
			}
			return ReadResult::kFrame;
		}
		if (n < 0 && errno == EINTR) continue;
		if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return ReadResult::kNoData;
		if (n < 0) {
			set_last_error(std::string("recvmsg() failed: ") + std::strerror(errno));
		} else {
			set_last_error("recvmsg() returned incomplete frame");
		}
		return ReadResult::kError;
	}
}

bool CanInterface::write(const struct can_frame *frame,
	std::chrono::milliseconds write_timeout)
{
	if (frame == nullptr || !is_open_.load(std::memory_order_acquire)) {
		set_last_error("socket not open");
		return false;
	}
	const auto deadline = std::chrono::steady_clock::now() + write_timeout;
	for (;;) {
		const int fd = sockfd_.load(std::memory_order_acquire);
		if (fd < 0 || !is_open_.load(std::memory_order_acquire)) return false;
		const ssize_t n = ::write(fd, frame, sizeof(struct can_frame));
		if (n == static_cast<ssize_t>(sizeof(struct can_frame))) return true;
		if (n < 0 && errno == EINTR) continue;
		if (n >= 0) {
			set_last_error("write() incomplete frame");
			return false;
		}
		if (errno != EAGAIN && errno != EWOULDBLOCK) {
			set_last_error(std::string("write() failed: ") + std::strerror(errno));
			return false;
		}

		const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
			deadline - std::chrono::steady_clock::now()).count();
		if (remaining <= 0) {
			set_last_error("write() timed out: CAN socket transmit queue full");
			return false;
		}
		struct pollfd pfd = {fd, POLLOUT, 0};
		const int rc = ::poll(&pfd, 1, static_cast<int>(remaining));
		if (rc < 0 && errno == EINTR) continue;
		if (rc < 0) {
			set_last_error(std::string("poll() failed: ") + std::strerror(errno));
			return false;
		}
		if (rc == 0) {
			set_last_error("write() timed out: CAN socket transmit queue full");
			return false;
		}
	}
}

void CanInterface::close()
{
	is_open_.store(false, std::memory_order_release);
	const int fd = sockfd_.exchange(-1, std::memory_order_acq_rel);
	if (fd >= 0) {
		(void)::shutdown(fd, SHUT_RDWR);
		(void)::close(fd);
	}
}

bool CanInterface::is_open() const
{
	return is_open_.load(std::memory_order_acquire);
}

std::string CanInterface::get_last_error() const
{
	std::lock_guard<std::mutex> lock(error_mutex_);
	return last_error_;
}

void CanInterface::set_last_error(const std::string &error)
{
	std::lock_guard<std::mutex> lock(error_mutex_);
	last_error_ = error;
}

} // namespace robot_can_gateway
