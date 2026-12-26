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
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace robot_webrtc::av
{
// Lightweight ByteTrack-style two-stage association (high/low score split,
// Kalman + IoU, class-aware, actual timestamp dt, 0.5 s lost buffer).  It is
// deterministic (greedy IoU matching with stable tie-breaking) and tuned for
// <= ~64 detections per 10 Hz frame.
struct TrackerConfig
{
  double high_score_thresh = 0.25;
  double low_score_thresh = 0.1;
  double new_track_thresh = 0.25;
  double match_iou_thresh = 0.2;
  double lost_buffer_s = 0.5;
};

struct TrackerInput
{
  double box[4] = {0.0, 0.0, 0.0, 0.0};
  float score = 0.0f;
  int cls = -1;
  int source_index = -1;
};

enum class TrackState
{
  kActive,
  kLost,
};

struct TrackerOutput
{
  int track_id = 0;
  TrackState state = TrackState::kActive;
  double box[4] = {0.0, 0.0, 0.0, 0.0};
  float score = 0.0f;
  int cls = -1;
  int detection_index = -1;
  double age_s = 0.0;
  double time_since_update_s = 0.0;
  int hits = 0;
};

class ByteTracker
{
public:
  explicit ByteTracker(TrackerConfig config = TrackerConfig{});
  void reset();
  std::vector<TrackerOutput> update(const std::vector<TrackerInput> & detections, double now_s);
  size_t track_count() const {return tracks_.size();}

private:
  struct Track
  {
    int id = 0;
    double state[8] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double covariance[8][8] = {{0.0}};
    double box[4] = {0.0, 0.0, 0.0, 0.0};
    float score = 0.0f;
    int cls = -1;
    int hits = 0;
    double first_seen_s = 0.0;
    double last_update_s = 0.0;
    int detection_index = -1;
    bool matched = false;
  };

  void predict(Track & track, double dt);
  void update_measurement(Track & track, const TrackerInput & det, double now_s);
  void init_track(Track & track, const TrackerInput & det, double now_s);
  static void box_to_measurement(const double box[4], double out[4]);
  static void state_to_box(const double state[8], double out[4]);
  static double iou(const double a[4], const double b[4]);

  TrackerConfig config_;
  std::vector<Track> tracks_;
  int next_id_ = 1;
};
}  // namespace robot_webrtc::av
