// Copyright 2026 alany-dev
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#include "robot_webrtc/av/perception/perception_stage.hpp"

#include <pthread.h>
#include <sched.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "robot_webrtc/av/frame/frame_pool.hpp"
#include "robot_webrtc/av/perception/frame_ring.hpp"
#include "robot_webrtc/common/metrics/latency_stats.hpp"

namespace robot_webrtc::av
{
namespace
{
using common::LatencyStats;

bool is_32_aligned(uint32_t value)
{
  return value != 0 && (value % 32u) == 0;
}

void update_max(std::atomic<uint64_t> & target, uint64_t value)
{
  uint64_t current = target.load();
  while (value > current &&
    !target.compare_exchange_weak(current, value))
  {
  }
}

double ns_to_ms(int64_t value)
{
  return static_cast<double>(value) / 1'000'000.0;
}

void apply_affinity(const std::vector<uint32_t> & cpus, size_t index)
{
#if defined(__linux__)
  if (cpus.empty()) {
    return;
  }
  const uint32_t cpu = cpus[index % cpus.size()];
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
#else
  (void)cpus;
  (void)index;
#endif
}

struct Job
{
  std::shared_ptr<const SharedFrame> sample;
  std::shared_ptr<struct PendingFrame> pending;
};

// Bounded FIFO job queue.  The stage keeps the total number of queued jobs
// below in_flight_window + workers; a closed queue wakes all workers on stop.
class JobQueue
{
public:
  explicit JobQueue(size_t capacity)
  : capacity_(capacity == 0 ? 1 : capacity) {}

  bool try_push(Job job)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_ || queue_.size() >= capacity_) {
      return false;
    }
    queue_.push_back(std::move(job));
    cv_.notify_one();
    return true;
  }

  bool pop(Job & out)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this]() {return closed_ || !queue_.empty();});
    if (queue_.empty()) {
      return false;
    }
    out = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  void close()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    cv_.notify_all();
  }

  size_t size() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return queue_.size();
  }

private:
  const size_t capacity_;
  bool closed_ = false;
  std::deque<Job> queue_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
};

struct PendingFrame
{
  uint64_t frame_id = 0;
  FrameMeta meta;
  std::shared_ptr<const SharedFrame> sample;
  int64_t submit_ts_mono_ns = 0;
  int64_t join_deadline_ns = 0;
  bool need_depth = false;
  bool seg_done = false;
  bool depth_done = false;
  bool seg_ok = false;
  bool depth_ok = false;
  bool active = true;
  std::string seg_error;
  std::string depth_error;
  RawModelOutput seg;
  RawModelOutput depth;
  int64_t seg_done_ts_mono_ns = 0;
  int64_t depth_done_ts_mono_ns = 0;
  int64_t seg_prepare_ns = 0;
  int64_t seg_run_ns = 0;
  int64_t depth_prepare_ns = 0;
  int64_t depth_run_ns = 0;
  uint32_t degrade_level = 0;
  InputTransform seg_transform;
  InputTransform depth_transform;
};

struct StatsCounters
{
  std::atomic<uint64_t> frames_offered{0};
  std::atomic<uint64_t> inbox_replaced{0};
  std::atomic<uint64_t> retain_failed{0};
  std::atomic<uint64_t> stride_skipped{0};
  std::atomic<uint64_t> ring_full_drops{0};
  std::atomic<uint64_t> window_full_drops{0};
  std::atomic<uint64_t> stopped_drops{0};
  std::atomic<uint64_t> frames_dispatched{0};
  std::atomic<uint64_t> frames_joined{0};
  std::atomic<uint64_t> frames_published{0};
  std::atomic<uint64_t> seg_completed{0};
  std::atomic<uint64_t> seg_failed{0};
  std::atomic<uint64_t> depth_completed{0};
  std::atomic<uint64_t> depth_failed{0};
  std::atomic<uint64_t> seg_timeouts{0};
  std::atomic<uint64_t> depth_timeouts{0};
  std::atomic<uint64_t> join_timeouts{0};
  std::atomic<uint64_t> late_results{0};
  std::atomic<uint64_t> stale_results{0};
  std::atomic<uint64_t> dropped_on_stop{0};
  std::atomic<uint64_t> worker_errors{0};
  std::atomic<uint64_t> depth_disabled_frames{0};
  std::atomic<uint64_t> degrade_escalations{0};
  std::atomic<uint64_t> degrade_recoveries{0};
  std::atomic<uint64_t> ring_peak_in_use{0};
  std::atomic<uint64_t> in_flight_peak{0};
  std::atomic<int64_t> last_frame_id{0};
  std::atomic<int64_t> last_submit_ts_mono_ns{0};
  std::atomic<int64_t> last_join_done_ts_mono_ns{0};
  std::atomic<int64_t> last_publish_ts_mono_ns{0};
};

struct LatencyStore
{
  std::mutex mutex;
  LatencyStats model_max{512};
  LatencyStats join{512};
  LatencyStats system{512};
  LatencyStats seg_prepare{512};
  LatencyStats seg_run{512};
  LatencyStats depth_prepare{512};
  LatencyStats depth_run{512};
};

}  // namespace

bool validate_perception_stage_config(
  PerceptionStageConfig & config, std::string & error)
{
  if (!is_32_aligned(config.seg_input_width) || !is_32_aligned(config.seg_input_height)) {
    error = "seg input size must be positive multiples of 32";
    return false;
  }
  if (!is_32_aligned(config.depth_input_width) ||
    !is_32_aligned(config.depth_input_height))
  {
    error = "depth input size must be positive multiples of 32";
    return false;
  }
  if (!validate_degradation_config(config.ladder, error)) {
    return false;
  }
  if (config.seg_workers < 1 || config.seg_workers > 4) {
    error = "seg_workers must be in [1, 4]";
    return false;
  }
  if (config.depth_workers < 1 || config.depth_workers > 4) {
    error = "depth_workers must be in [1, 4]";
    return false;
  }
  if (config.ring_capacity < 1 || config.ring_capacity > 32) {
    error = "ring_capacity must be in [1, 32]";
    return false;
  }
  if (config.in_flight_window < 1 || config.in_flight_window > 32) {
    error = "in_flight_window must be in [1, 32]";
    return false;
  }
  if (config.join_timeout_ns < 1'000'000 ||
    config.join_timeout_ns > 10'000'000'000LL)
  {
    error = "join_timeout_ns must be in [1 ms, 10 s]";
    return false;
  }
  if (config.result_ttl_ns < 1'000'000 ||
    config.result_ttl_ns > 10'000'000'000LL)
  {
    error = "result_ttl_ns must be in [1 ms, 10 s]";
    return false;
  }
  if (config.max_rga_concurrency > 8) {
    error = "max_rga_concurrency must be in [0, 8]";
    return false;
  }
  if (config.enabled) {
    if (config.seg_model_path.empty()) {
      error = "seg_model_path must not be empty when perception is enabled";
      return false;
    }
    if (config.depth_enabled && config.depth_model_path.empty()) {
      error = "depth_model_path must not be empty when depth is enabled";
      return false;
    }
  }
  std::string mask_error;
  if (parse_core_mask_list(config.seg_cores, config.seg_workers, mask_error).empty()) {
    error = "seg_cores: " + mask_error;
    return false;
  }
  if (config.depth_enabled &&
    parse_core_mask_list(config.depth_cores, config.depth_workers, mask_error).empty())
  {
    error = "depth_cores: " + mask_error;
    return false;
  }
  for (const uint32_t cpu : config.worker_cpus) {
    if (cpu > 1023) {
      error = "worker_cpus contains an invalid cpu id";
      return false;
    }
  }
  for (const uint32_t cpu : config.control_cpus) {
    if (cpu > 1023) {
      error = "control_cpus contains an invalid cpu id";
      return false;
    }
  }
  for (const auto & dims : config.seg_expected_output_dims) {
    if (dims.empty()) {
      error = "seg_expected_output_dims contains an empty shape";
      return false;
    }
  }
  for (const auto & dims : config.depth_expected_output_dims) {
    if (dims.empty()) {
      error = "depth_expected_output_dims contains an empty shape";
      return false;
    }
  }
  return true;
}

std::string format_cpu_list(const std::vector<uint32_t> & cpus)
{
  std::string text;
  for (size_t i = 0; i < cpus.size(); ++i) {
    if (i > 0) {
      text += ",";
    }
    text += std::to_string(cpus[i]);
  }
  return text;
}

bool parse_cpu_list(
  const std::string & text, std::vector<uint32_t> & out, std::string & error)
{
  out.clear();
  if (text.empty()) {
    return true;
  }
  size_t pos = 0;
  while (pos <= text.size()) {
    const size_t comma = text.find(',', pos);
    const std::string raw = text.substr(
      pos, comma == std::string::npos ? std::string::npos : comma - pos);
    const size_t begin = raw.find_first_not_of(" \t");
    if (begin != std::string::npos) {
      const size_t end = raw.find_last_not_of(" \t");
      const std::string token = raw.substr(begin, end - begin + 1);
      try {
        size_t consumed = 0;
        const int64_t value = std::stoll(token, &consumed);
        if (consumed != token.size() || value < 0 || value > 1023) {
          error = "invalid cpu id '" + token + "'";
          return false;
        }
        out.push_back(static_cast<uint32_t>(value));
      } catch (...) {
        error = "invalid cpu id '" + token + "'";
        return false;
      }
    }
    if (comma == std::string::npos) {
      break;
    }
    pos = comma + 1;
  }
  return true;
}

struct PerceptionStage::Impl
{
  struct InboxFrame
  {
    FrameLease lease;
    FrameMeta meta;
  };

  struct WorkerGroup
  {
    ModelKind kind = ModelKind::kSeg;
    size_t workers = 0;
    std::vector<std::unique_ptr<ModelExecutor>> executors;
    std::unique_ptr<JobQueue> queue;
    std::vector<std::thread> threads;
  };

  Impl(PerceptionStageConfig cfg, common::NowFn fn)
  : config(std::move(cfg)), now_fn(std::move(fn)) {}

  int64_t now() const
  {
    return now_fn ? now_fn() : 0;
  }

  bool configure(std::string & error);
  bool start(std::string & error);
  void stop();
  void offer(const FrameLease & lease, int64_t now_ns);
  PerceptionStageStats stats();
  PerceptionStageStatus status(int64_t now_ns);
  bool apply_manual_action(const std::string & action, std::string & error);

  void dispatcher_loop();
  void process_candidate(InboxFrame & frame, int64_t now_ns);
  void worker_loop(size_t group_index, size_t worker_index);
  void joiner_loop();
  void finalize(
    const std::shared_ptr<PendingFrame> & pending_frame, bool timed_out,
    int64_t now_ns);
  void complete(
    ModelKind kind, const std::shared_ptr<PendingFrame> & pending_frame, bool ok,
    RawModelOutput && output, const std::string & error, int64_t prepare_ns,
    int64_t run_ns, int64_t done_ts_ns);
  double sample_utilisation();
  bool acquire_rga();
  void release_rga(bool engaged);
  ModelSpec seg_spec(size_t worker) const;
  ModelSpec depth_spec(size_t worker) const;

  PerceptionStageConfig config;
  common::NowFn now_fn;
  ModelExecutorFactory executor_factory;
  bool configured = false;
  bool available = false;
  std::string error;
  std::string seg_backend;
  std::string depth_backend;
  std::vector<int32_t> seg_masks;
  std::vector<int32_t> depth_masks;

  std::shared_ptr<SharedFrameRing> ring;
  std::mutex ladder_mutex;
  std::unique_ptr<DegradationLadder> ladder;
  std::atomic<bool> running{false};
  std::atomic<bool> manual_hold{false};
  std::atomic<uint32_t> consecutive_errors{0};
  std::mutex worker_error_mutex;
  std::string last_worker_error;

  std::mutex inbox_mutex;
  std::condition_variable inbox_cv;
  bool has_inbox = false;
  InboxFrame inbox;
  std::atomic<bool> overload{false};

  WorkerGroup seg_group;
  WorkerGroup depth_group;

  std::mutex pending_mutex;
  std::condition_variable pending_cv;
  std::deque<std::shared_ptr<PendingFrame>> pending;
  bool have_last_dispatched = false;
  uint64_t last_dispatched_frame_id = 0;

  std::mutex rga_mutex;
  std::condition_variable rga_cv;
  size_t rga_active = 0;
  bool rga_gate_disabled = true;

  StatsCounters counters;
  LatencyStore latencies;

  std::mutex sink_mutex;
  PerceptionStage::ResultSink sink;

  std::thread dispatcher_thread;
  std::thread joiner_thread;
};

ModelSpec PerceptionStage::Impl::seg_spec(size_t worker) const
{
  ModelSpec spec;
  spec.kind = ModelKind::kSeg;
  spec.model_path = config.seg_model_path;
  spec.input_width = config.seg_input_width;
  spec.input_height = config.seg_input_height;
  spec.input_mode = config.seg_input_mode;
  spec.letterbox_value = config.letterbox_value;
  spec.core_mask = worker < seg_masks.size() ? seg_masks[worker] : 0;
  spec.dup_context = config.dup_context;
  spec.expected_output_dims = config.seg_expected_output_dims;
  return spec;
}

ModelSpec PerceptionStage::Impl::depth_spec(size_t worker) const
{
  ModelSpec spec;
  spec.kind = ModelKind::kDepth;
  spec.model_path = config.depth_model_path;
  spec.input_width = config.depth_input_width;
  spec.input_height = config.depth_input_height;
  spec.input_mode = config.depth_input_mode;
  spec.letterbox_value = config.letterbox_value;
  spec.core_mask = worker < depth_masks.size() ? depth_masks[worker] : 0;
  spec.dup_context = config.dup_context;
  spec.expected_output_dims = config.depth_expected_output_dims;
  return spec;
}

bool PerceptionStage::Impl::configure(std::string & err)
{
  std::string validation;
  if (!validate_perception_stage_config(config, validation)) {
    error = validation;
    err = validation;
    return false;
  }
  configured = true;
  return true;
}

bool PerceptionStage::Impl::start(std::string & err)
{
  if (!configured) {
    if (!configure(err)) {
      return false;
    }
  }
  if (!config.enabled) {
    err.clear();
    return true;
  }
  if (running.load()) {
    return true;
  }
  error.clear();
  available = false;
  std::string mask_error;
  seg_masks = parse_core_mask_list(config.seg_cores, config.seg_workers, mask_error);
  if (seg_masks.empty()) {
    error = "seg core masks: " + mask_error;
    err = error;
    return false;
  }
  depth_masks.clear();
  if (config.depth_enabled) {
    depth_masks = parse_core_mask_list(
      config.depth_cores, config.depth_workers, mask_error);
    if (depth_masks.empty()) {
      error = "depth core masks: " + mask_error;
      err = error;
      return false;
    }
  }

  ring = std::make_shared<SharedFrameRing>(config.ring_capacity);
  {
    std::lock_guard<std::mutex> lock(ladder_mutex);
    ladder = std::make_unique<DegradationLadder>(config.ladder);
  }
  rga_gate_disabled = config.max_rga_concurrency == 0 ||
    config.max_rga_concurrency >= config.seg_workers +
    (config.depth_enabled ? config.depth_workers : 0);
  rga_active = 0;

  ModelExecutorFactory factory = executor_factory;
  if (!factory) {
    factory = make_default_model_executor_factory();
  }
  auto setup_group = [&](
    ModelKind kind, size_t workers, const std::vector<int32_t> & masks,
    const std::function<ModelSpec(size_t)> & spec_for, WorkerGroup & group,
    std::string & backend) -> bool {
      group = WorkerGroup{};
      group.kind = kind;
      group.workers = workers;
      for (size_t i = 0; i < workers; ++i) {
        const ModelSpec spec = spec_for(i);
        std::string load_error;
        std::unique_ptr<ModelExecutor> executor;
        if (i > 0 && config.dup_context && !group.executors.empty()) {
          executor = group.executors[0]->duplicate(
            i < masks.size() ? masks[i] : 0, load_error);
          if (executor) {
            load_error.clear();
          }
        }
        if (!executor) {
          executor = factory(spec, load_error);
          if (!executor) {
            error = std::string(model_kind_name(kind)) +
              " executor unavailable: " + load_error;
            return false;
          }
          if (!executor->load(spec, load_error)) {
            error = std::string(model_kind_name(kind)) +
              " model load failed: " + load_error;
            return false;
          }
        }
        if (backend.empty()) {
          backend = executor->backend();
        }
        group.executors.push_back(std::move(executor));
      }
      return true;
    };
  WorkerGroup new_seg;
  WorkerGroup new_depth;
  std::string new_seg_backend;
  std::string new_depth_backend;
  if (!setup_group(
      ModelKind::kSeg, config.seg_workers, seg_masks,
      [this](size_t i) {return seg_spec(i);}, new_seg, new_seg_backend))
  {
    err = error;
    return false;
  }
  if (config.depth_enabled && !setup_group(
      ModelKind::kDepth, config.depth_workers, depth_masks,
      [this](size_t i) {return depth_spec(i);}, new_depth, new_depth_backend))
  {
    err = error;
    return false;
  }
  seg_group = std::move(new_seg);
  depth_group = std::move(new_depth);
  seg_backend = new_seg_backend;
  depth_backend = new_depth_backend;

  seg_group.queue = std::make_unique<JobQueue>(
    config.in_flight_window + config.seg_workers);
  if (config.depth_enabled) {
    depth_group.queue = std::make_unique<JobQueue>(
      config.in_flight_window + config.depth_workers);
  }
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    pending.clear();
  }
  have_last_dispatched = false;
  last_dispatched_frame_id = 0;
  overload.store(false);
  running.store(true);
  for (size_t i = 0; i < seg_group.workers; ++i) {
    seg_group.threads.emplace_back([this, i]() {worker_loop(0, i);});
  }
  for (size_t i = 0; i < depth_group.workers; ++i) {
    depth_group.threads.emplace_back([this, i]() {worker_loop(1, i);});
  }
  joiner_thread = std::thread([this]() {joiner_loop();});
  dispatcher_thread = std::thread([this]() {dispatcher_loop();});
  available = true;
  err.clear();
  return true;
}

void PerceptionStage::Impl::stop()
{
  running.store(false);
  inbox_cv.notify_all();
  pending_cv.notify_all();
  rga_cv.notify_all();
  if (seg_group.queue) {
    seg_group.queue->close();
  }
  if (depth_group.queue) {
    depth_group.queue->close();
  }
  if (dispatcher_thread.joinable()) {
    dispatcher_thread.join();
  }
  if (joiner_thread.joinable()) {
    joiner_thread.join();
  }
  for (auto & thread : seg_group.threads) {
    if (thread.joinable()) {
      thread.join();
    }
  }
  for (auto & thread : depth_group.threads) {
    if (thread.joinable()) {
      thread.join();
    }
  }
  seg_group.threads.clear();
  depth_group.threads.clear();
  seg_group.queue.reset();
  depth_group.queue.reset();
  {
    FrameLease old_lease;
    std::lock_guard<std::mutex> lock(inbox_mutex);
    old_lease = std::move(inbox.lease);
    inbox.meta = FrameMeta{};
    has_inbox = false;
  }
  std::deque<std::shared_ptr<PendingFrame>> dropped;
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    dropped.swap(pending);
    for (auto & item : dropped) {
      item->active = false;
      item->sample.reset();
    }
  }
  counters.dropped_on_stop += dropped.size();
  dropped.clear();
  seg_group.executors.clear();
  depth_group.executors.clear();
  seg_group.workers = 0;
  depth_group.workers = 0;
  seg_backend.clear();
  depth_backend.clear();
  available = false;
}

void PerceptionStage::Impl::offer(const FrameLease & lease, int64_t now_ns)
{
  if (!running.load() || !lease.valid()) {
    return;
  }
  counters.frames_offered++;
  {
    std::lock_guard<std::mutex> lock(ladder_mutex);
    if (ladder && !ladder->ai_allowed()) {
      counters.stopped_drops++;
      return;
    }
  }
  FrameLease hold = lease.retain("perception", now_ns);
  if (!hold.valid()) {
    counters.retain_failed++;
    return;
  }
  InboxFrame replaced;
  {
    std::lock_guard<std::mutex> lock(inbox_mutex);
    if (!running.load()) {
      return;
    }
    if (has_inbox) {
      replaced.lease = std::move(inbox.lease);
      counters.inbox_replaced++;
    }
    inbox.lease = std::move(hold);
    inbox.meta = lease.meta();
    has_inbox = true;
  }
  inbox_cv.notify_one();
}

double PerceptionStage::Impl::sample_utilisation()
{
  double window_util = 0.0;
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    if (config.in_flight_window > 0) {
      window_util = static_cast<double>(pending.size()) /
        static_cast<double>(config.in_flight_window);
    }
  }
  double ring_util = 0.0;
  if (ring && ring->capacity() > 0) {
    ring_util = static_cast<double>(ring->in_use()) /
      static_cast<double>(ring->capacity());
  }
  return std::min(1.0, std::max(window_util, ring_util));
}

void PerceptionStage::Impl::dispatcher_loop()
{
  apply_affinity(config.control_cpus, 0);
  while (running.load()) {
    InboxFrame frame;
    bool have_frame = false;
    {
      std::unique_lock<std::mutex> lock(inbox_mutex);
      inbox_cv.wait_for(
        lock, std::chrono::milliseconds(20),
        [this]() {return !running.load() || has_inbox;});
      if (!running.load()) {
        break;
      }
      if (has_inbox) {
        frame = std::move(inbox);
        inbox = InboxFrame{};
        has_inbox = false;
        have_frame = true;
      }
    }
    const int64_t now_ns = now();
    if (have_frame) {
      process_candidate(frame, now_ns);
    }
    const bool overloaded = overload.exchange(false);
    const double utilisation = sample_utilisation();
    if (config.adaptive_enabled && !manual_hold.load()) {
      std::lock_guard<std::mutex> lock(ladder_mutex);
      if (ladder) {
        const PerceptionDegradeLevel before = ladder->level();
        if (ladder->observe(now_ns, overloaded, utilisation)) {
          if (ladder->level() > before) {
            counters.degrade_escalations++;
          } else if (ladder->level() < before) {
            counters.degrade_recoveries++;
          }
        }
      }
    }
  }
}

void PerceptionStage::Impl::process_candidate(InboxFrame & frame, int64_t now_ns)
{
  PerceptionDegradeLevel level = PerceptionDegradeLevel::kNormal;
  uint32_t stride = 1;
  {
    std::lock_guard<std::mutex> lock(ladder_mutex);
    if (!ladder) {
      return;
    }
    level = ladder->level();
    stride = ladder->stride();
  }
  if (level >= PerceptionDegradeLevel::kStopped) {
    counters.stopped_drops++;
    return;
  }
  const FrameMeta & meta = frame.meta;
  if (meta.frame_id == 0) {
    return;
  }
  if (have_last_dispatched &&
    meta.frame_id < last_dispatched_frame_id + stride)
  {
    counters.stride_skipped++;
    return;
  }
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    if (pending.size() >= config.in_flight_window) {
      counters.window_full_drops++;
      overload.store(true);
      return;
    }
  }
  std::string copy_error;
  std::shared_ptr<const SharedFrame> sample = ring->copy_from(frame.lease, copy_error);
  if (!sample) {
    counters.ring_full_drops++;
    overload.store(true);
    return;
  }
  update_max(counters.ring_peak_in_use, ring->in_use());
  auto pending_frame = std::make_shared<PendingFrame>();
  pending_frame->frame_id = meta.frame_id;
  pending_frame->meta = meta;
  pending_frame->sample = sample;
  pending_frame->submit_ts_mono_ns = now_ns;
  // A missing model must not keep the frame past its result TTL: otherwise a
  // stalled depth model would block the head of the join queue until the
  // long join timeout and every later frame would expire as stale instead of
  // publishing seg-only.  Cap the join deadline by the TTL budget.
  const int64_t origin_ns = meta.capture_ts_mono_ns > 0 ?
    meta.capture_ts_mono_ns : now_ns;
  const int64_t ttl_margin_ns =
    std::min<int64_t>(20'000'000LL, config.result_ttl_ns / 5);
  const int64_t ttl_deadline_ns =
    origin_ns + config.result_ttl_ns - ttl_margin_ns;
  pending_frame->join_deadline_ns = std::min(
    now_ns + config.join_timeout_ns, ttl_deadline_ns);
  pending_frame->need_depth = level < PerceptionDegradeLevel::kDepthOff &&
    config.depth_enabled && depth_group.workers > 0;
  pending_frame->depth_done = !pending_frame->need_depth;
  pending_frame->degrade_level = static_cast<uint32_t>(level);
  pending_frame->seg_transform = compute_input_transform(
    seg_spec(0), meta.width, meta.height);
  pending_frame->depth_transform = compute_input_transform(
    depth_spec(0), meta.width, meta.height);
  if (!pending_frame->need_depth) {
    counters.depth_disabled_frames++;
  }
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    if (pending.size() >= config.in_flight_window) {
      counters.window_full_drops++;
      overload.store(true);
      return;
    }
    pending.push_back(pending_frame);
    update_max(counters.in_flight_peak, pending.size());
  }
  pending_cv.notify_all();
  have_last_dispatched = true;
  last_dispatched_frame_id = meta.frame_id;
  counters.frames_dispatched++;
  counters.last_frame_id.store(static_cast<int64_t>(meta.frame_id));
  counters.last_submit_ts_mono_ns.store(now_ns);
  Job seg_job{sample, pending_frame};
  if (!seg_group.queue || !seg_group.queue->try_push(seg_job)) {
    complete(
      ModelKind::kSeg, pending_frame, false, RawModelOutput{},
      "seg job queue unavailable", 0, 0, now());
  }
  if (pending_frame->need_depth) {
    Job depth_job{sample, pending_frame};
    if (!depth_group.queue || !depth_group.queue->try_push(depth_job)) {
      complete(
        ModelKind::kDepth, pending_frame, false, RawModelOutput{},
        "depth job queue unavailable", 0, 0, now());
    }
  }
}

bool PerceptionStage::Impl::acquire_rga()
{
  if (rga_gate_disabled) {
    return false;
  }
  std::unique_lock<std::mutex> lock(rga_mutex);
  rga_cv.wait(
    lock, [this]() {
      return !running.load() || rga_active < config.max_rga_concurrency;
    });
  if (!running.load()) {
    return false;
  }
  rga_active++;
  return true;
}

void PerceptionStage::Impl::release_rga(bool engaged)
{
  if (!engaged) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(rga_mutex);
    if (rga_active > 0) {
      rga_active--;
    }
  }
  rga_cv.notify_one();
}

void PerceptionStage::Impl::worker_loop(size_t group_index, size_t worker_index)
{
  WorkerGroup & group = group_index == 0 ? seg_group : depth_group;
  if (worker_index >= group.executors.size()) {
    return;
  }
  ModelExecutor * executor = group.executors[worker_index].get();
  if (!executor || !group.queue) {
    return;
  }
  const size_t affinity_index = (group_index == 0 ? 0 : config.seg_workers) + worker_index;
  apply_affinity(config.worker_cpus, affinity_index);
  while (running.load()) {
    Job job;
    if (!group.queue->pop(job)) {
      break;
    }
    if (!running.load()) {
      break;
    }
    const int64_t prepare_start_ns = now();
    std::string error_text;
    bool prepared = false;
    if (job.sample) {
      const SharedFrame & shared = *job.sample;
      FrameView view;
      view.data = shared.nv12.data();
      view.size = shared.nv12.size();
      view.width = shared.meta.width;
      view.height = shared.meta.height;
      view.stride = shared.meta.stride;
      view.aligned_height = shared.meta.aligned_height;
      view.uv_offset = shared.meta.uv_offset;
      view.frame_id = shared.meta.frame_id;
      view.capture_ts_mono_ns = shared.meta.capture_ts_mono_ns;
      const bool engaged = acquire_rga();
      if (running.load()) {
        prepared = executor->prepareInput(view, error_text);
      }
      release_rga(engaged);
    } else {
      error_text = "missing frame sample";
    }
    const int64_t prepare_done_ns = now();
    RawModelOutput output;
    bool ok = prepared;
    if (ok) {
      ok = executor->run(output, error_text);
    }
    const int64_t run_done_ns = now();
    job.sample.reset();
    complete(
      group.kind, job.pending, ok, std::move(output), error_text,
      prepare_done_ns - prepare_start_ns, run_done_ns - prepare_done_ns,
      run_done_ns);
  }
}

void PerceptionStage::Impl::complete(
  ModelKind kind, const std::shared_ptr<PendingFrame> & pending_frame, bool ok,
  RawModelOutput && output, const std::string & error, int64_t prepare_ns,
  int64_t run_ns, int64_t done_ts_ns)
{
  bool notify = false;
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    if (!pending_frame || !pending_frame->active) {
      counters.late_results++;
      return;
    }
    if (kind == ModelKind::kSeg) {
      pending_frame->seg_done = true;
      pending_frame->seg_ok = ok;
      pending_frame->seg = std::move(output);
      pending_frame->seg_error = error;
      pending_frame->seg_prepare_ns = prepare_ns;
      pending_frame->seg_run_ns = run_ns;
      pending_frame->seg_done_ts_mono_ns = done_ts_ns;
    } else {
      pending_frame->depth_done = true;
      pending_frame->depth_ok = ok;
      pending_frame->depth = std::move(output);
      pending_frame->depth_error = error;
      pending_frame->depth_prepare_ns = prepare_ns;
      pending_frame->depth_run_ns = run_ns;
      pending_frame->depth_done_ts_mono_ns = done_ts_ns;
    }
    notify = true;
  }
  if (!ok) {
    counters.worker_errors++;
  }
  const bool failed_or_slow = !ok || run_ns >= 2'000'000'000LL;
  if (failed_or_slow) {
    if (!error.empty()) {
      std::lock_guard<std::mutex> lock(worker_error_mutex);
      last_worker_error = error;
    }
    const uint32_t streak = consecutive_errors.fetch_add(1) + 1;
    if (streak >= 3 && !manual_hold.load()) {
      consecutive_errors.store(0);
      bool escalated = false;
      {
        std::lock_guard<std::mutex> lock(ladder_mutex);
        if (ladder) {
          const PerceptionDegradeLevel before = ladder->level();
          if (ladder->escalate_now() && ladder->level() > before) {
            counters.degrade_escalations++;
            escalated = true;
          }
        }
      }
      (void)escalated;
    }
  } else {
    consecutive_errors.store(0);
  }
  if (notify) {
    pending_cv.notify_all();
  }
}

void PerceptionStage::Impl::joiner_loop()
{
  apply_affinity(config.control_cpus, 1);
  while (true) {
    std::shared_ptr<PendingFrame> done;
    bool timed_out = false;
    int64_t now_ns = now();
    {
      std::unique_lock<std::mutex> lock(pending_mutex);
      while (running.load()) {
        now_ns = now();
        if (!pending.empty()) {
          const std::shared_ptr<PendingFrame> & front = pending.front();
          if (front->seg_done && front->depth_done) {
            done = front;
            pending.pop_front();
            break;
          }
          if (now_ns >= front->join_deadline_ns) {
            done = front;
            pending.pop_front();
            timed_out = true;
            break;
          }
          const int64_t remaining_ns = front->join_deadline_ns - now_ns;
          const int64_t wait_ns = std::min<int64_t>(remaining_ns, 20'000'000LL);
          pending_cv.wait_for(
            lock, std::chrono::nanoseconds(std::max<int64_t>(1, wait_ns)));
        } else {
          pending_cv.wait_for(lock, std::chrono::milliseconds(20));
        }
      }
      if (!running.load() && !done) {
        break;
      }
    }
    if (!done) {
      continue;
    }
    finalize(done, timed_out, now());
  }
}

void PerceptionStage::Impl::finalize(
  const std::shared_ptr<PendingFrame> & pending_frame, bool timed_out,
  int64_t now_ns)
{
  PerceptionFrameResult result;
  bool seg_done = false;
  bool depth_done = false;
  bool seg_ok = false;
  bool depth_ok = false;
  bool need_depth = false;
  std::string seg_error;
  std::string depth_error;
  int64_t seg_done_ts_ns = 0;
  int64_t depth_done_ts_ns = 0;
  int64_t seg_prepare_ns = 0;
  int64_t seg_run_ns = 0;
  int64_t depth_prepare_ns = 0;
  int64_t depth_run_ns = 0;
  uint64_t frame_id = 0;
  int64_t submit_ts_ns = 0;
  int64_t capture_ts_ns = 0;
  uint32_t degrade_level = 0;
  FrameMeta meta;
  InputTransform seg_transform;
  InputTransform depth_transform;
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    pending_frame->active = false;
    need_depth = pending_frame->need_depth;
    seg_done = pending_frame->seg_done;
    depth_done = pending_frame->depth_done;
    seg_ok = seg_done && pending_frame->seg_ok;
    depth_ok = depth_done && pending_frame->depth_ok;
    seg_error = pending_frame->seg_error;
    depth_error = pending_frame->depth_error;
    seg_done_ts_ns = pending_frame->seg_done_ts_mono_ns;
    depth_done_ts_ns = pending_frame->depth_done_ts_mono_ns;
    seg_prepare_ns = pending_frame->seg_prepare_ns;
    seg_run_ns = pending_frame->seg_run_ns;
    depth_prepare_ns = pending_frame->depth_prepare_ns;
    depth_run_ns = pending_frame->depth_run_ns;
    frame_id = pending_frame->frame_id;
    submit_ts_ns = pending_frame->submit_ts_mono_ns;
    capture_ts_ns = pending_frame->meta.capture_ts_mono_ns;
    meta = pending_frame->meta;
    degrade_level = pending_frame->degrade_level;
    seg_transform = pending_frame->seg_transform;
    depth_transform = pending_frame->depth_transform;
    result.seg = std::move(pending_frame->seg);
    result.depth = std::move(pending_frame->depth);
    pending_frame->sample.reset();
  }
  if (timed_out) {
    counters.join_timeouts++;
    if (!seg_done) {
      counters.seg_timeouts++;
      if (seg_error.empty()) {
        seg_error = "join timeout";
      }
    }
    if (need_depth && !depth_done) {
      counters.depth_timeouts++;
      if (depth_error.empty()) {
        depth_error = "join timeout";
      }
    }
  }
  if (seg_done) {
    if (seg_ok) {
      counters.seg_completed++;
    } else {
      counters.seg_failed++;
    }
  }
  if (need_depth && depth_done) {
    if (depth_ok) {
      counters.depth_completed++;
    } else {
      counters.depth_failed++;
    }
  }
  {
    std::lock_guard<std::mutex> lock(latencies.mutex);
    if (seg_done) {
      latencies.seg_prepare.add(ns_to_ms(seg_prepare_ns));
      latencies.seg_run.add(ns_to_ms(seg_run_ns));
    }
    if (need_depth && depth_done) {
      latencies.depth_prepare.add(ns_to_ms(depth_prepare_ns));
      latencies.depth_run.add(ns_to_ms(depth_run_ns));
    }
    int64_t model_max_ns = 0;
    if (seg_done) {
      model_max_ns = std::max(model_max_ns, seg_done_ts_ns - submit_ts_ns);
    }
    if (need_depth && depth_done) {
      model_max_ns = std::max(model_max_ns, depth_done_ts_ns - submit_ts_ns);
    }
    if (model_max_ns > 0) {
      latencies.model_max.add(ns_to_ms(model_max_ns));
    }
    latencies.join.add(ns_to_ms(now_ns - submit_ts_ns));
    const int64_t origin_ns = capture_ts_ns > 0 ? capture_ts_ns : submit_ts_ns;
    if (now_ns > origin_ns) {
      latencies.system.add(ns_to_ms(now_ns - origin_ns));
    }
  }
  counters.frames_joined++;
  counters.last_join_done_ts_mono_ns.store(now_ns);

  const int64_t origin_ns = capture_ts_ns > 0 ? capture_ts_ns : submit_ts_ns;
  const int64_t age_ns = now_ns > origin_ns ? now_ns - origin_ns : 0;
  if (age_ns > config.result_ttl_ns) {
    counters.stale_results++;
    return;
  }
  result.meta = std::move(meta);
  result.frame_id = frame_id;
  result.capture_ts_mono_ns = capture_ts_ns;
  result.submit_ts_mono_ns = submit_ts_ns;
  result.join_done_ts_mono_ns = now_ns;
  result.depth_requested = need_depth;
  result.seg_ok = seg_ok;
  result.depth_ok = depth_ok;
  result.depth_valid = need_depth && depth_ok;
  result.seg_error = seg_error;
  result.depth_error = depth_error;
  result.seg_transform = seg_transform;
  result.depth_transform = depth_transform;
  result.degrade_level = degrade_level;
  result.meta.ai_submit_ts_mono_ns = submit_ts_ns;
  result.meta.ai_done_ts_mono_ns = now_ns;
  PerceptionStage::ResultSink sink_copy;
  {
    std::lock_guard<std::mutex> lock(sink_mutex);
    sink_copy = sink;
  }
  if (sink_copy) {
    sink_copy(std::move(result), now_ns);
  }
  counters.frames_published++;
  counters.last_publish_ts_mono_ns.store(now_ns);
}

PerceptionStageStats PerceptionStage::Impl::stats()
{
  PerceptionStageStats snapshot;
  snapshot.frames_offered = counters.frames_offered.load();
  snapshot.inbox_replaced = counters.inbox_replaced.load();
  snapshot.retain_failed = counters.retain_failed.load();
  snapshot.stride_skipped = counters.stride_skipped.load();
  snapshot.ring_full_drops = counters.ring_full_drops.load();
  snapshot.window_full_drops = counters.window_full_drops.load();
  snapshot.stopped_drops = counters.stopped_drops.load();
  snapshot.frames_dispatched = counters.frames_dispatched.load();
  snapshot.frames_joined = counters.frames_joined.load();
  snapshot.frames_published = counters.frames_published.load();
  snapshot.seg_completed = counters.seg_completed.load();
  snapshot.seg_failed = counters.seg_failed.load();
  snapshot.depth_completed = counters.depth_completed.load();
  snapshot.depth_failed = counters.depth_failed.load();
  snapshot.seg_timeouts = counters.seg_timeouts.load();
  snapshot.depth_timeouts = counters.depth_timeouts.load();
  snapshot.join_timeouts = counters.join_timeouts.load();
  snapshot.late_results = counters.late_results.load();
  snapshot.stale_results = counters.stale_results.load();
  snapshot.dropped_on_stop = counters.dropped_on_stop.load();
  snapshot.worker_errors = counters.worker_errors.load();
  snapshot.depth_disabled_frames = counters.depth_disabled_frames.load();
  snapshot.degrade_escalations = counters.degrade_escalations.load();
  snapshot.degrade_recoveries = counters.degrade_recoveries.load();
  snapshot.ring_capacity = static_cast<uint32_t>(ring ? ring->capacity() : 0);
  snapshot.ring_in_use = static_cast<uint32_t>(ring ? ring->in_use() : 0);
  snapshot.ring_peak_in_use = static_cast<uint32_t>(counters.ring_peak_in_use.load());
  {
    std::lock_guard<std::mutex> lock(pending_mutex);
    snapshot.in_flight = static_cast<uint32_t>(pending.size());
  }
  snapshot.in_flight_peak = static_cast<uint32_t>(counters.in_flight_peak.load());
  {
    std::lock_guard<std::mutex> lock(ladder_mutex);
    if (ladder) {
      snapshot.degrade_level = static_cast<uint64_t>(ladder->level());
      snapshot.active_stride = ladder->stride();
      snapshot.current_fps = ladder->current_fps();
    }
  }
  snapshot.last_frame_id = counters.last_frame_id.load();
  snapshot.last_submit_ts_mono_ns = counters.last_submit_ts_mono_ns.load();
  snapshot.last_join_done_ts_mono_ns = counters.last_join_done_ts_mono_ns.load();
  snapshot.last_publish_ts_mono_ns = counters.last_publish_ts_mono_ns.load();
  {
    std::lock_guard<std::mutex> lock(latencies.mutex);
    snapshot.model_max_ms_p50 = latencies.model_max.percentile(0.50);
    snapshot.model_max_ms_p95 = latencies.model_max.percentile(0.95);
    snapshot.model_max_ms_p99 = latencies.model_max.percentile(0.99);
    snapshot.model_max_ms_max = latencies.model_max.max();
    snapshot.join_ms_p50 = latencies.join.percentile(0.50);
    snapshot.join_ms_p95 = latencies.join.percentile(0.95);
    snapshot.join_ms_p99 = latencies.join.percentile(0.99);
    snapshot.join_ms_max = latencies.join.max();
    snapshot.system_ms_p50 = latencies.system.percentile(0.50);
    snapshot.system_ms_p95 = latencies.system.percentile(0.95);
    snapshot.system_ms_p99 = latencies.system.percentile(0.99);
    snapshot.system_ms_max = latencies.system.max();
    snapshot.seg_prepare_ms_p50 = latencies.seg_prepare.percentile(0.50);
    snapshot.seg_prepare_ms_p95 = latencies.seg_prepare.percentile(0.95);
    snapshot.seg_prepare_ms_p99 = latencies.seg_prepare.percentile(0.99);
    snapshot.seg_run_ms_p50 = latencies.seg_run.percentile(0.50);
    snapshot.seg_run_ms_p95 = latencies.seg_run.percentile(0.95);
    snapshot.seg_run_ms_p99 = latencies.seg_run.percentile(0.99);
    snapshot.seg_run_ms_max = latencies.seg_run.max();
    snapshot.depth_prepare_ms_p50 = latencies.depth_prepare.percentile(0.50);
    snapshot.depth_prepare_ms_p95 = latencies.depth_prepare.percentile(0.95);
    snapshot.depth_prepare_ms_p99 = latencies.depth_prepare.percentile(0.99);
    snapshot.depth_run_ms_p50 = latencies.depth_run.percentile(0.50);
    snapshot.depth_run_ms_p95 = latencies.depth_run.percentile(0.95);
    snapshot.depth_run_ms_p99 = latencies.depth_run.percentile(0.99);
    snapshot.depth_run_ms_max = latencies.depth_run.max();
    snapshot.model_max_ms_count = latencies.model_max.count();
    snapshot.join_ms_count = latencies.join.count();
    snapshot.system_ms_count = latencies.system.count();
    snapshot.seg_prepare_ms_count = latencies.seg_prepare.count();
    snapshot.seg_run_ms_count = latencies.seg_run.count();
    snapshot.depth_prepare_ms_count = latencies.depth_prepare.count();
    snapshot.depth_run_ms_count = latencies.depth_run.count();
  }
  return snapshot;
}

PerceptionStageStatus PerceptionStage::Impl::status(int64_t now_ns)
{
  (void)now_ns;
  PerceptionStageStatus out;
  out.enabled = config.enabled;
  out.running = running.load();
  out.available = available;
  out.error = error;
  out.seg_backend = seg_backend;
  out.depth_backend = depth_backend;
  out.seg_model_path = config.seg_model_path;
  out.depth_model_path = config.depth_model_path;
  out.seg_workers = static_cast<uint32_t>(config.seg_workers);
  out.depth_workers = static_cast<uint32_t>(
    config.depth_enabled ? config.depth_workers : 0);
  out.stats = stats();
  out.manual_hold = manual_hold.load();
  return out;
}

bool PerceptionStage::Impl::apply_manual_action(
  const std::string & action, std::string & error)
{
  error.clear();
  if (action == "auto") {
    manual_hold.store(false);
    return true;
  }
  if (action != "hold" && action != "retry") {
    error = "unknown action " + action;
    return false;
  }
  if (!config.enabled || !running.load()) {
    error = "rknn is not running";
    return false;
  }
  uint64_t degrade_level = 0;
  {
    std::lock_guard<std::mutex> lock(ladder_mutex);
    if (ladder) {
      degrade_level = static_cast<uint64_t>(ladder->level());
    }
  }
  if (!available || degrade_level > 0 || manual_hold.load()) {
    // Degraded or manually held: actions are valid.
  } else {
    error = "rknn is not degraded";
    return false;
  }
  if (action == "hold") {
    manual_hold.store(true);
    return true;
  }
  manual_hold.store(false);
  consecutive_errors.store(0);
  {
    std::lock_guard<std::mutex> lock(ladder_mutex);
    if (ladder) {
      const PerceptionDegradeLevel before = ladder->level();
      ladder->reset();
      if (before != ladder->level()) {
        counters.degrade_recoveries++;
      }
    }
  }
  return true;
}

PerceptionStage::PerceptionStage(
  PerceptionStageConfig config, common::NowFn now_fn)
: impl_(std::make_unique<Impl>(std::move(config), std::move(now_fn)))
{}

PerceptionStage::~PerceptionStage()
{
  if (impl_) {
    impl_->stop();
  }
}

void PerceptionStage::set_executor_factory(ModelExecutorFactory factory)
{
  impl_->executor_factory = std::move(factory);
}

void PerceptionStage::set_result_sink(ResultSink sink)
{
  std::lock_guard<std::mutex> lock(impl_->sink_mutex);
  impl_->sink = std::move(sink);
}

bool PerceptionStage::configure(std::string & error)
{
  return impl_->configure(error);
}

bool PerceptionStage::start(std::string & error)
{
  return impl_->start(error);
}

void PerceptionStage::stop()
{
  impl_->stop();
}

bool PerceptionStage::running() const
{
  return impl_->running.load();
}

void PerceptionStage::offer(const FrameLease & lease, int64_t now_ns)
{
  impl_->offer(lease, now_ns);
}

PerceptionStageStats PerceptionStage::stats() const
{
  return impl_->stats();
}

PerceptionStageStatus PerceptionStage::status(int64_t now_ns) const
{
  return impl_->status(now_ns);
}

bool PerceptionStage::apply_manual_action(
  const std::string & action, std::string & error)
{
  return impl_->apply_manual_action(action, error);
}
}  // namespace robot_webrtc::av
