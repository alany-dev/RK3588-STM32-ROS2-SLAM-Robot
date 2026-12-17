#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace robot_can_gateway
{

// Gateway-process-local, best-effort interlock for a short supervised motion
// test. This is intentionally not a safety-rated or persistent lease.
class MotionTestLease
{
public:
	static constexpr uint64_t MAX_DURATION_NS = 2'000'000'000ULL;
	static constexpr uint64_t HEARTBEAT_TIMEOUT_NS = 250'000'000ULL;
	static constexpr double MAX_SPEED_M_S = 0.05;
	static constexpr double MIN_ACKERMANN_SPEED_M_S = 0.02;
	static constexpr uint64_t MIN_RESET_QUIET_NS = 1'000'000'000ULL;

	enum class State { READY, ACTIVE, LOCKED };

	explicit MotionTestLease(uint64_t token_seed = 1) : next_token_(token_seed ? token_seed : 1) {}

	void seed_tokens(uint64_t token_seed)
	{
		if (state_ == State::READY && next_token_ == 1 && token_seed != 0)
			next_token_ = token_seed;
	}

	bool acquire(uint64_t now_ns, uint64_t duration_ns, double vx, double wz,
		double wheelbase_m, double steer_min_rad, double steer_max_rad, uint64_t &token)
	{
		if (state_ != State::READY || !valid_command(vx, wz, wheelbase_m, steer_min_rad, steer_max_rad) ||
			duration_ns == 0 || duration_ns > MAX_DURATION_NS || now_ns == 0 ||
			duration_ns > UINT64_MAX - now_ns) return false;
		state_ = State::ACTIVE;
		last_terminal_ns_ = 0;
		last_command_ns_ = now_ns;
		token_ = next_token_++;
		if (token_ == 0) token_ = next_token_++;
		if (next_token_ == 0) ++next_token_;
		deadline_ns_ = now_ns + duration_ns;
		heartbeat_deadline_ns_ = next_heartbeat_deadline(now_ns, deadline_ns_);
		vx_ = vx;
		wz_ = wz;
		token = token_;
		return true;
	}

	bool command(uint64_t now_ns, uint64_t token, double vx, double wz,
		double wheelbase_m, double steer_min_rad, double steer_max_rad)
	{
		if (state_ != State::ACTIVE || token == 0 || token != token_) return false;
		if (now_ns >= deadline_ns_ || now_ns >= heartbeat_deadline_ns_ ||
			!valid_command(vx, wz, wheelbase_m, steer_min_rad, steer_max_rad)) {
			lock(now_ns);
			return false;
		}
		vx_ = vx;
		wz_ = wz;
		last_command_ns_ = now_ns;
		heartbeat_deadline_ns_ = next_heartbeat_deadline(now_ns, deadline_ns_);
		return true;
	}

	bool release(uint64_t now_ns, uint64_t token)
	{
		if (state_ != State::ACTIVE || token == 0 || token != token_) return false;
		lock(now_ns);
		return true;
	}

	// Return true if this call ended an active lease due to timeout or a failed
	// safety precondition.
	bool tick(uint64_t now_ns, bool safety_ok)
	{
		if (state_ != State::ACTIVE) return false;
		if (!safety_ok || now_ns >= deadline_ns_ || now_ns >= heartbeat_deadline_ns_) {
			lock(now_ns);
			return true;
		}
		return false;
	}

	bool reset(uint64_t now_ns, uint64_t last_command_ns, bool safe)
	{
		const uint64_t last_activity_ns = std::max(last_terminal_ns_,
			std::max(this->last_command_ns_, last_command_ns));
		if (state_ != State::LOCKED || !safe || now_ns < last_activity_ns ||
			now_ns - last_activity_ns < MIN_RESET_QUIET_NS) return false;
		state_ = State::READY;
		return true;
	}

	void lock(uint64_t now_ns = 0)
	{
		state_ = State::LOCKED;
		last_terminal_ns_ = now_ns;
		token_ = 0;
		deadline_ns_ = 0;
		heartbeat_deadline_ns_ = 0;
		vx_ = 0.0;
		wz_ = 0.0;
	}

	State state() const { return state_; }
	uint64_t token() const { return token_; }
	uint64_t deadline_ns() const { return deadline_ns_; }
	uint64_t last_terminal_ns() const { return last_terminal_ns_; }
	uint64_t last_command_ns() const { return last_command_ns_; }
	double vx() const { return vx_; }
	double wz() const { return wz_; }

	static bool valid_command(double vx, double wz, double wheelbase_m,
		double steer_min_rad, double steer_max_rad)
	{
		if (!std::isfinite(vx) || !std::isfinite(wz) || !std::isfinite(wheelbase_m) ||
			!std::isfinite(steer_min_rad) || !std::isfinite(steer_max_rad) ||
			std::abs(vx) > MAX_SPEED_M_S || wheelbase_m <= 0.0 ||
			steer_min_rad >= 0.0 || steer_max_rad <= 0.0) return false;
		if (wz == 0.0) return true;
		if (std::abs(vx) < MIN_ACKERMANN_SPEED_M_S) return false;
		const double steer_limit = wz / vx > 0.0 ? steer_max_rad : -steer_min_rad;
		const double max_wz = std::abs(vx) * std::tan(steer_limit) / wheelbase_m;
		return std::abs(wz) <= max_wz;
	}

private:
	static uint64_t next_heartbeat_deadline(uint64_t now_ns, uint64_t deadline_ns)
	{
		return now_ns > UINT64_MAX - HEARTBEAT_TIMEOUT_NS ? deadline_ns :
			std::min(deadline_ns, now_ns + HEARTBEAT_TIMEOUT_NS);
	}

	State state_{State::READY};
	uint64_t next_token_;
	uint64_t token_{0};
	uint64_t deadline_ns_{0};
	uint64_t heartbeat_deadline_ns_{0};
	uint64_t last_terminal_ns_{0};
	uint64_t last_command_ns_{0};
	double vx_{0.0};
	double wz_{0.0};
};

} // namespace robot_can_gateway
