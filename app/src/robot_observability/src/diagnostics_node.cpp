// robot_observability / diagnostics_node
//
// 把「话题到底有没有在发、频率对不对、数据有多旧」变成标准
// diagnostic_msgs/DiagnosticArray，直接喂给 rqt_runtime_monitor、
// ros2 doctor、以及任何订阅 /diagnostics 的上层看板。
//
// 之所以自己写而不直接用 diagnostic_updater::TopicDiagnostic：
//   TopicDiagnostic 要求每种消息类型各建一个诊断对象，且只能算频率、
//   不管「从未收到」和「数据年龄」。这里用统一的 TopicMonitor 记录到达
//   时间戳，频率与新鲜度一起算，还能给汇总任务提供统一视图。
//
// 另外启用了 Jazzy 新增的 TopicStatisticsOptions::qos——统计量可以拥有
// 独立于订阅本身的 QoS，避免统计消息因订阅是 best-effort 而丢失。

#include "robot_observability/topic_monitor.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot_observability
{

using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{

/// 解析 "topic;type;min_hz;max_hz;timeout_s" 规格串。
/// 允许省略尾部字段："/scan;sensor_msgs/msg/LaserScan" 用默认阈值。
bool parseSpec(const std::string & spec, TopicMonitor & out, std::string & error)
{
  std::vector<std::string> parts;
  std::stringstream ss(spec);
  std::string item;
  while (std::getline(ss, item, ';')) {
    parts.push_back(item);
  }
  if (parts.size() < 2) {
    error = "至少需要 topic;type 两段: " + spec;
    return false;
  }
  out.topic = parts[0];
  out.type = parts[1];
  try {
    if (parts.size() > 2 && !parts[2].empty()) {out.min_hz = std::stod(parts[2]);}
    if (parts.size() > 3 && !parts[3].empty()) {out.max_hz = std::stod(parts[3]);}
    if (parts.size() > 4 && !parts[4].empty()) {out.timeout_s = std::stod(parts[4]);}
  } catch (const std::exception & e) {
    error = "阈值字段不是数字: " + spec + " (" + e.what() + ")";
    return false;
  }
  return true;
}

/// 读取 /proc/self/status 里的某个字段（kB / 计数），读不到返回 -1。
long readProcStatus(const std::string & key)
{
  std::ifstream f("/proc/self/status");
  if (!f) {return -1;}
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind(key, 0) == 0) {
      std::stringstream ss(line.substr(key.size()));
      long value = -1;
      ss >> value;
      return value;
    }
  }
  return -1;
}

}  // namespace

/// 单个话题的健康检查任务，一个话题对应一条 DiagnosticStatus。
class TopicHealthTask : public diagnostic_updater::DiagnosticTask
{
public:
  TopicHealthTask(TopicMonitorPtr mon, double period)
  : DiagnosticTask(mon->topic),
    mon_(std::move(mon)),
    nominal_period_(period) {}

  void run(diagnostic_updater::DiagnosticStatusWrapper & stat) override
  {
    const double now = steady_now_s();
    // 用实际间隔结算，不受诊断周期被参数改动的影响
    const double elapsed = last_run_s_ > 0.0 ? (now - last_run_s_) : nominal_period_;
    last_run_s_ = now;

    const std::uint64_t total = mon_->total.load(std::memory_order_relaxed);
    const std::uint64_t window = mon_->window.exchange(0, std::memory_order_relaxed);
    const bool ever = mon_->ever_received.load(std::memory_order_relaxed);
    const double last = mon_->last_recv_s.load(std::memory_order_relaxed);

    const double rate = elapsed > 1e-6 ? static_cast<double>(window) / elapsed : 0.0;
    const double age = ever ? (now - last) : std::numeric_limits<double>::infinity();

    stat.add("topic", mon_->topic);
    stat.add("type", mon_->type);
    stat.addf("rate", "%.2f Hz", rate);
    if (mon_->max_hz >= 1e8) {
      stat.addf("expected", ">= %.2f Hz", mon_->min_hz);
    } else {
      stat.addf("expected", "%.2f - %.2f Hz", mon_->min_hz, mon_->max_hz);
    }
    if (ever) {
      stat.addf("age", "%.3f s", age);
    } else {
      stat.add("age", "n/a");
    }
    stat.add("messages", total);

    unsigned char level = DiagnosticStatus::OK;
    std::string msg = "ok";
    if (!ever) {
      level = DiagnosticStatus::ERROR;
      msg = "从未收到消息";
    } else if (age > mon_->timeout_s * 2.0) {
      level = DiagnosticStatus::ERROR;
      msg = "数据超时";
    } else if (age > mon_->timeout_s) {
      level = DiagnosticStatus::WARN;
      msg = "数据延迟";
    } else if (rate < mon_->min_hz) {
      level = DiagnosticStatus::WARN;
      msg = "频率偏低";
    } else if (rate > mon_->max_hz) {
      level = DiagnosticStatus::WARN;
      msg = "频率偏高";
    }
    stat.summary(level, msg);

    mon_->last_total = total;
    mon_->rate_hz = rate;
    mon_->age_s = age;
    mon_->level = level;
  }

private:
  TopicMonitorPtr mon_;
  double nominal_period_;
  double last_run_s_{0.0};
};

/// 进程自身资源占用——仿真里最常见的故障是渲染把内存吃光。
class ProcessTask : public diagnostic_updater::DiagnosticTask
{
public:
  ProcessTask() : DiagnosticTask("diagnostics_process") {}

  void run(diagnostic_updater::DiagnosticStatusWrapper & stat) override
  {
    const long rss_kb = readProcStatus("VmRSS:");
    const long threads = readProcStatus("Threads:");

    if (rss_kb >= 0) {
      stat.addf("rss", "%.1f MiB", static_cast<double>(rss_kb) / 1024.0);
    }
    if (threads >= 0) {
      stat.add("threads", threads);
    }

    unsigned char level = DiagnosticStatus::OK;
    std::string msg = "ok";
    if (rss_kb > 2L * 1024 * 1024) {          // 2 GiB
      level = DiagnosticStatus::WARN;
      msg = "内存占用偏高";
    }
    if (threads > 200) {
      level = DiagnosticStatus::WARN;
      msg = msg == "ok" ? "线程数偏高" : msg + ", 线程数偏高";
    }
    stat.summary(level, msg);
  }
};

/// 仿真实时因子：模拟时间推进 / 墙钟推进。
/// 只监控 /clock 的推进速度，不依赖 gz 内部状态，因此对任何仿真源都成立。
class SimTimeTask : public diagnostic_updater::DiagnosticTask
{
public:
  SimTimeTask(
    ClockMonitor & clock, double period, double warn_low, double warn_high)
  : DiagnosticTask("sim_time"),
    clock_(clock),
    nominal_period_(period),
    warn_low_(warn_low),
    warn_high_(warn_high) {}

  void run(diagnostic_updater::DiagnosticStatusWrapper & stat) override
  {
    const double now = steady_now_s();
    const double elapsed = last_run_wall_ > 0.0 ? (now - last_run_wall_) : nominal_period_;
    last_run_wall_ = now;

    const std::uint64_t samples = clock_.samples.load(std::memory_order_relaxed);
    const double sim_now = clock_.sim_s.load(std::memory_order_relaxed);

    stat.add("clock_samples", samples);

    if (samples == 0) {
      stat.summary(DiagnosticStatus::STALE, "/clock 无数据（可能未启用 use_sim_time）");
      return;
    }

    // 第一次只建立基线；没有上一仿真时刻时不能报告 RTF=0。
    if (!has_last_sim_) {
      last_sim_ = sim_now;
      has_last_sim_ = true;
      stat.add("realtime_factor", "n/a (baseline)");
      stat.summary(DiagnosticStatus::STALE, "等待下一个 /clock 样本以计算 RTF");
      return;
    }

    const double d_sim = sim_now - last_sim_;
    last_sim_ = sim_now;
    if (d_sim < 0.0) {
      // 仿真重置/时钟回退不是 RTF 过低，重置基线后下一周期恢复计算。
      stat.add("realtime_factor", "n/a (clock reset)");
      stat.summary(DiagnosticStatus::WARN, "仿真时钟回退，已重置 RTF 基线");
      return;
    }

    // 诊断周期内没有新样本 → 时钟停摆
    const bool advanced = d_sim > 0.0;
    const double rtf = (advanced && elapsed > 1e-6) ? d_sim / elapsed : 0.0;

    stat.addf("realtime_factor", "%.3f", rtf);

    unsigned char level = DiagnosticStatus::OK;
    std::string msg = "ok";
    if (!advanced) {
      level = DiagnosticStatus::ERROR;
      msg = "仿真时钟停止推进";
    } else if (rtf < warn_low_) {
      level = DiagnosticStatus::WARN;
      msg = "实时因子偏低（渲染或 CPU 受限）";
    } else if (rtf > warn_high_) {
      level = DiagnosticStatus::WARN;
      msg = "实时因子偏高（仿真未按实时节流）";
    }
    stat.summary(level, msg);
  }

private:
  ClockMonitor & clock_;
  double nominal_period_;
  double warn_low_;
  double warn_high_;
  double last_run_wall_{0.0};
  double last_sim_{0.0};
  bool has_last_sim_{false};
};

/// 全局汇总：一眼看出有几个话题不正常。
class SummaryTask : public diagnostic_updater::DiagnosticTask
{
public:
  explicit SummaryTask(std::vector<TopicMonitorPtr> monitors)
  : DiagnosticTask("summary"), monitors_(std::move(monitors)) {}

  void run(diagnostic_updater::DiagnosticStatusWrapper & stat) override
  {
    std::size_t ok = 0, warn = 0, err = 0, stale = 0;
    for (const auto & mon : monitors_) {
      switch (mon->level) {
        case DiagnosticStatus::OK: ++ok; break;
        case DiagnosticStatus::WARN: ++warn; break;
        case DiagnosticStatus::ERROR: ++err; break;
        default: ++stale; break;
      }
    }
    stat.add("monitored", monitors_.size());
    stat.add("ok", ok);
    stat.add("warn", warn);
    stat.add("error", err);

    unsigned char level = DiagnosticStatus::OK;
    std::string msg = "全部正常";
    if (err > 0) {
      level = DiagnosticStatus::ERROR;
      msg = "有话题不可用";
    } else if (warn > 0) {
      level = DiagnosticStatus::WARN;
      msg = "有话题降级";
    }
    stat.summary(level, msg);
  }

private:
  std::vector<TopicMonitorPtr> monitors_;
};

class DiagnosticsNode : public rclcpp::Node
{
public:
  explicit DiagnosticsNode(const rclcpp::NodeOptions & options)
  : rclcpp::Node("diagnostics_node", options)
  {
    hardware_id_ = declareSafe<std::string>("hardware_id", "robot");
    const double period = declareSafe<double>("diagnostic_period", 1.0);
    enable_topic_statistics_ = declareSafe<bool>("enable_topic_statistics", false);
    const std::string stats_topic = declareSafe<std::string>("statistics_topic", "/statistics");
    const int stats_period_ms = declareSafe<int>("statistics_period_ms", 1000);
    monitor_sim_time_ = declareSafe<bool>("monitor_sim_time", false);
    rtf_warn_low_ = declareSafe<double>("rtf_warn_low", 0.3);
    rtf_warn_high_ = declareSafe<double>("rtf_warn_high", 2.5);
    // 注意不能写 `{}`：那会匹配到 (name, ParameterDescriptor) 重载
    const auto specs = declareSafe<std::vector<std::string>>(
      "topic_specs", std::vector<std::string>{});

    if (enable_topic_statistics_) {
      stats_topic_ = stats_topic;
      stats_period_ms_ = static_cast<std::uint64_t>(std::max(1, stats_period_ms));
    }

    if (specs.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "topic_specs 为空：没有加载任何话题监控，请检查 YAML 节点全名与参数层级");
    }
    for (const auto & spec : specs) {
      auto mon = std::make_shared<TopicMonitor>();
      std::string error;
      if (!parseSpec(spec, *mon, error)) {
        RCLCPP_ERROR(get_logger(), "跳过无效规格: %s", error.c_str());
        continue;
      }
      if (!bindMonitor(mon)) {
        RCLCPP_ERROR(
          get_logger(), "不支持的消息类型 %s（话题 %s）",
          mon->type.c_str(), mon->topic.c_str());
        continue;
      }
      monitors_.push_back(mon);
    }
    if (monitors_.empty()) {
      RCLCPP_ERROR(get_logger(), "参数加载结果为 0 个有效话题监控");
    }

    if (monitor_sim_time_) {
      clock_sub_ = create_subscription<rosgraph_msgs::msg::Clock>(
        "/clock", rclcpp::ClockQoS(),
        [this](const rosgraph_msgs::msg::Clock::SharedPtr msg) {
          clock_.sim_s.store(
            static_cast<double>(msg->clock.sec) + static_cast<double>(msg->clock.nanosec) * 1e-9,
            std::memory_order_relaxed);
          clock_.wall_s.store(steady_now_s(), std::memory_order_relaxed);
          clock_.samples.fetch_add(1, std::memory_order_relaxed);
        });
    }

    updater_ = std::make_unique<diagnostic_updater::Updater>(this, period);
    updater_->setHardwareID(hardware_id_);

    for (const auto & mon : monitors_) {
      tasks_.push_back(std::make_unique<TopicHealthTask>(mon, period));
      updater_->add(*tasks_.back());
    }
    process_task_ = std::make_unique<ProcessTask>();
    updater_->add(*process_task_);

    if (monitor_sim_time_) {
      sim_task_ = std::make_unique<SimTimeTask>(
        clock_, period, rtf_warn_low_, rtf_warn_high_);
      updater_->add(*sim_task_);
    }
    if (!monitors_.empty()) {
      summary_task_ = std::make_unique<SummaryTask>(monitors_);
      updater_->add(*summary_task_);
    }

    RCLCPP_INFO(
      get_logger(), "监控 %zu 个话题，诊断周期 %.2fs，硬件 ID=%s",
      monitors_.size(), period, hardware_id_.c_str());
  }

private:
  /// 读参数：类型不符或取值非法（例如 CLI 传了空列表 `[]`）时退回默认值。
  /// 诊断节点是被观测对象之外的东西，绝不能因为一个参数写错就让主链路起不来。
  template<typename T>
  T declareSafe(const std::string & name, const T & fallback)
  {
    try {
      return declare_parameter<T>(name, fallback);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(
        get_logger(), "参数 %s 无效（%s），已退回默认值", name.c_str(), e.what());
      return fallback;
    }
  }

  /// 按声明的类型建立订阅，回调只做原子累加。
  bool bindMonitor(const TopicMonitorPtr & mon)
  {
    const std::string & t = mon->type;
    if (t == "sensor_msgs/msg/LaserScan") {
      subscribeAs<sensor_msgs::msg::LaserScan>(mon);
    } else if (t == "sensor_msgs/msg/Imu") {
      subscribeAs<sensor_msgs::msg::Imu>(mon);
    } else if (t == "sensor_msgs/msg/Image") {
      subscribeAs<sensor_msgs::msg::Image>(mon);
    } else if (t == "sensor_msgs/msg/CameraInfo") {
      subscribeAs<sensor_msgs::msg::CameraInfo>(mon);
    } else if (t == "sensor_msgs/msg/JointState") {
      subscribeAs<sensor_msgs::msg::JointState>(mon);
    } else if (t == "nav_msgs/msg/Odometry") {
      subscribeAs<nav_msgs::msg::Odometry>(mon);
    } else if (t == "nav_msgs/msg/OccupancyGrid") {
      subscribeAs<nav_msgs::msg::OccupancyGrid>(mon);
    } else if (t == "geometry_msgs/msg/Twist") {
      subscribeAs<geometry_msgs::msg::Twist>(mon);
    } else if (t == "rosgraph_msgs/msg/Clock") {
      subscribeAs<rosgraph_msgs::msg::Clock>(mon);
    } else {
      return false;
    }
    return true;
  }

  template<typename MsgT>
  void subscribeAs(const TopicMonitorPtr & mon)
  {
    rclcpp::SubscriptionOptions opts;
    if (enable_topic_statistics_) {
      // Jazzy: 统计量可以拥有独立于订阅本身的 QoS
      opts.topic_stats_options.state = rclcpp::TopicStatisticsState::Enable;
      opts.topic_stats_options.publish_topic = stats_topic_;
      opts.topic_stats_options.publish_period = std::chrono::milliseconds(stats_period_ms_);
      opts.topic_stats_options.qos = rclcpp::QoS(10).reliable();
    }
    // SensorDataQoS 既能收 best-effort 也能收 reliable 的发布者
    subs_.push_back(
      create_subscription<MsgT>(
        mon->topic, rclcpp::SensorDataQoS(),
        [mon](typename MsgT::ConstSharedPtr) {touchMonitor(*mon);},
        opts));
  }

  std::string hardware_id_;
  bool enable_topic_statistics_{false};
  bool monitor_sim_time_{false};
  double rtf_warn_low_{0.3};
  double rtf_warn_high_{2.5};
  std::string stats_topic_{"/statistics"};
  std::uint64_t stats_period_ms_{1000};

  std::vector<TopicMonitorPtr> monitors_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;

  ClockMonitor clock_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr clock_sub_;

  std::unique_ptr<diagnostic_updater::Updater> updater_;
  std::vector<std::unique_ptr<TopicHealthTask>> tasks_;
  std::unique_ptr<ProcessTask> process_task_;
  std::unique_ptr<SimTimeTask> sim_task_;
  std::unique_ptr<SummaryTask> summary_task_;
};

}  // namespace robot_observability

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  auto node = std::make_shared<robot_observability::DiagnosticsNode>(options);
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
