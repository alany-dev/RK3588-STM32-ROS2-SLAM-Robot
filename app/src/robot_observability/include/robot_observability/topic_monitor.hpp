// 话题健康监控的数据结构。
//
// 设计要点：回调线程只做原子累加，diagnostic 任务在定时器线程结算窗口，
// 两边不共享可变状态、也不加锁——监控本身不能成为被监控系统的负担。
#ifndef ROBOT_OBSERVABILITY__TOPIC_MONITOR_HPP_
#define ROBOT_OBSERVABILITY__TOPIC_MONITOR_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

namespace robot_observability
{

/// 单调时钟秒数。用 steady_clock 而非系统时间，避免校时/时区变化影响频率计算。
inline double steady_now_s()
{
  return std::chrono::duration<double>(
           std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// 单个话题的健康指标与阈值。
struct TopicMonitor
{
  std::string topic;
  std::string type;
  double min_hz{0.0};
  double max_hz{std::numeric_limits<double>::max()};
  double timeout_s{1.0};

  // ---- 回调线程写 ----
  std::atomic<std::uint64_t> total{0};
  std::atomic<std::uint64_t> window{0};
  std::atomic<bool> ever_received{false};
  std::atomic<double> last_recv_s{0.0};

  // ---- 结算时写入，供汇总任务读取 ----
  std::uint64_t last_total{0};
  double rate_hz{0.0};
  double age_s{std::numeric_limits<double>::infinity()};
  unsigned char level{0};
};

using TopicMonitorPtr = std::shared_ptr<TopicMonitor>;

/// 回调里调用：只做原子累加。
inline void touchMonitor(TopicMonitor & mon)
{
  mon.total.fetch_add(1, std::memory_order_relaxed);
  mon.window.fetch_add(1, std::memory_order_relaxed);
  mon.last_recv_s.store(steady_now_s(), std::memory_order_relaxed);
  mon.ever_received.store(true, std::memory_order_relaxed);
}

/// 仿真时钟监控：用 /clock 的推进量与墙钟推进量之比估算实时因子 (RTF)。
struct ClockMonitor
{
  std::atomic<std::uint64_t> samples{0};
  std::atomic<double> sim_s{0.0};
  std::atomic<double> wall_s{0.0};
};

}  // namespace robot_observability

#endif  // ROBOT_OBSERVABILITY__TOPIC_MONITOR_HPP_
