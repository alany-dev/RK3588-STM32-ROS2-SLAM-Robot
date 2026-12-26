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
#include "robot_webrtc/av/perception/byte_track.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace robot_webrtc::av
{
namespace
{
constexpr int kN = 8;
constexpr int kM = 4;

void mat_mul(const double a[kN][kN], const double b[kN][kN], double out[kN][kN])
{
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kN; ++j) {
      double sum = 0.0;
      for (int k = 0; k < kN; ++k) {
        sum += a[i][k] * b[k][j];
      }
      out[i][j] = sum;
    }
  }
}

void mat_mul_rect(
  const double a[kN][kN], const double b[kN][kM], double out[kN][kM])
{
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kM; ++j) {
      double sum = 0.0;
      for (int k = 0; k < kN; ++k) {
        sum += a[i][k] * b[k][j];
      }
      out[i][j] = sum;
    }
  }
}

bool invert4(const double m[kM][kM], double out[kM][kM])
{
  double a[kM][2 * kM] = {{0.0}};
  for (int i = 0; i < kM; ++i) {
    for (int j = 0; j < kM; ++j) {
      a[i][j] = m[i][j];
      a[i][kM + j] = (i == j) ? 1.0 : 0.0;
    }
  }
  for (int col = 0; col < kM; ++col) {
    int pivot = col;
    for (int r = col + 1; r < kM; ++r) {
      if (std::abs(a[r][col]) > std::abs(a[pivot][col])) {
        pivot = r;
      }
    }
    if (std::abs(a[pivot][col]) < 1e-12) {
      return false;
    }
    if (pivot != col) {
      for (int j = 0; j < 2 * kM; ++j) {
        std::swap(a[col][j], a[pivot][j]);
      }
    }
    const double inv = 1.0 / a[col][col];
    for (int j = 0; j < 2 * kM; ++j) {
      a[col][j] *= inv;
    }
    for (int r = 0; r < kM; ++r) {
      if (r == col) {
        continue;
      }
      const double f = a[r][col];
      if (f == 0.0) {
        continue;
      }
      for (int j = 0; j < 2 * kM; ++j) {
        a[r][j] -= f * a[col][j];
      }
    }
  }
  for (int i = 0; i < kM; ++i) {
    for (int j = 0; j < kM; ++j) {
      out[i][j] = a[i][kM + j];
    }
  }
  return true;
}
}  // namespace

ByteTracker::ByteTracker(TrackerConfig config)
: config_(config)
{
  if (config_.low_score_thresh > config_.high_score_thresh) {
    config_.low_score_thresh = config_.high_score_thresh;
  }
  if (config_.new_track_thresh < config_.high_score_thresh) {
    config_.new_track_thresh = config_.high_score_thresh;
  }
  if (config_.match_iou_thresh < 0.0) {
    config_.match_iou_thresh = 0.0;
  }
  if (config_.lost_buffer_s < 0.0) {
    config_.lost_buffer_s = 0.0;
  }
}

void ByteTracker::reset()
{
  tracks_.clear();
  next_id_ = 1;
}

double ByteTracker::iou(const double a[4], const double b[4])
{
  const double x0 = std::max(a[0], b[0]);
  const double y0 = std::max(a[1], b[1]);
  const double x1 = std::min(a[2], b[2]);
  const double y1 = std::min(a[3], b[3]);
  const double iw = std::max(0.0, x1 - x0);
  const double ih = std::max(0.0, y1 - y0);
  const double inter = iw * ih;
  const double area_a = std::max(0.0, a[2] - a[0]) * std::max(0.0, a[3] - a[1]);
  const double area_b = std::max(0.0, b[2] - b[0]) * std::max(0.0, b[3] - b[1]);
  const double denom = area_a + area_b - inter;
  return denom > 1e-9 ? inter / denom : 0.0;
}

void ByteTracker::box_to_measurement(const double box[4], double out[4])
{
  const double w = std::max(1.0, box[2] - box[0]);
  const double h = std::max(1.0, box[3] - box[1]);
  out[0] = box[0] + w * 0.5;
  out[1] = box[1] + h * 0.5;
  out[2] = w;
  out[3] = h;
}

void ByteTracker::state_to_box(const double state[8], double out[4])
{
  const double w = std::max(1.0, state[2]);
  const double h = std::max(1.0, state[3]);
  out[0] = state[0] - w * 0.5;
  out[1] = state[1] - h * 0.5;
  out[2] = state[0] + w * 0.5;
  out[3] = state[1] + h * 0.5;
}

void ByteTracker::init_track(Track & track, const TrackerInput & det, double now_s)
{
  double z[4];
  box_to_measurement(det.box, z);
  for (int i = 0; i < kN; ++i) {
    track.state[i] = 0.0;
    for (int j = 0; j < kN; ++j) {
      track.covariance[i][j] = 0.0;
    }
  }
  for (int i = 0; i < kM; ++i) {
    track.state[i] = z[i];
  }
  // Position/size initial uncertainty plus broad velocity uncertainty.
  const double diag[kN] = {10.0, 10.0, 10.0, 10.0, 100.0, 100.0, 100.0, 100.0};
  for (int i = 0; i < kN; ++i) {
    track.covariance[i][i] = diag[i];
  }
  for (int i = 0; i < 4; ++i) {
    track.box[i] = det.box[i];
  }
  track.score = det.score;
  track.cls = det.cls;
  track.hits = 1;
  track.first_seen_s = now_s;
  track.last_update_s = now_s;
  track.detection_index = det.source_index;
  track.matched = true;
}

void ByteTracker::predict(Track & track, double dt)
{
  if (dt <= 0.0) {
    return;
  }
  double F[kN][kN] = {{0.0}};
  for (int i = 0; i < kN; ++i) {
    F[i][i] = 1.0;
  }
  for (int i = 0; i < 4; ++i) {
    F[i][i + 4] = dt;
  }
  double predicted_state[kN] = {0.0};
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kN; ++j) {
      predicted_state[i] += F[i][j] * track.state[j];
    }
  }
  for (int i = 0; i < kN; ++i) {
    track.state[i] = predicted_state[i];
  }
  double FP[kN][kN];
  mat_mul(F, track.covariance, FP);
  double FPFt[kN][kN];
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kN; ++j) {
      double sum = 0.0;
      for (int k = 0; k < kN; ++k) {
        sum += FP[i][k] * F[j][k];
      }
      FPFt[i][j] = sum;
    }
  }
  const double q_diag[kN] = {
    0.05 * dt, 0.05 * dt, 0.02 * dt, 0.02 * dt,
    0.5 * dt, 0.5 * dt, 0.05 * dt, 0.05 * dt};
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kN; ++j) {
      track.covariance[i][j] = FPFt[i][j];
    }
    track.covariance[i][i] += q_diag[i];
  }
}

void ByteTracker::update_measurement(
  Track & track, const TrackerInput & det, double now_s)
{
  double z[kM];
  box_to_measurement(det.box, z);
  // H = [I4 0]; innovation y = z - Hx.
  double y[kM];
  for (int i = 0; i < kM; ++i) {
    y[i] = z[i] - track.state[i];
  }
  double S[kM][kM] = {{0.0}};
  for (int i = 0; i < kM; ++i) {
    for (int j = 0; j < kM; ++j) {
      S[i][j] = track.covariance[i][j];
    }
    S[i][i] += 1.0;  // measurement noise R = I
  }
  double Sinv[kM][kM];
  if (!invert4(S, Sinv)) {
    return;
  }
  // K = P H^T S^-1 -> use first 4 columns of P.
  double PHt[kN][kM];
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kM; ++j) {
      PHt[i][j] = track.covariance[i][j];
    }
  }
  double K[kN][kM] = {{0.0}};
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kM; ++j) {
      double sum = 0.0;
      for (int k = 0; k < kM; ++k) {
        sum += PHt[i][k] * Sinv[k][j];
      }
      K[i][j] = sum;
    }
  }
  for (int i = 0; i < kN; ++i) {
    double correction = 0.0;
    for (int j = 0; j < kM; ++j) {
      correction += K[i][j] * y[j];
    }
    track.state[i] += correction;
  }
  // P = (I - K H) P.
  double KH[kN][kN] = {{0.0}};
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kM; ++j) {
      KH[i][j] = K[i][j];
    }
  }
  double IKH[kN][kN] = {{0.0}};
  for (int i = 0; i < kN; ++i) {
    IKH[i][i] = 1.0;
    for (int j = 0; j < kN; ++j) {
      IKH[i][j] -= KH[i][j];
    }
  }
  double new_P[kN][kN];
  mat_mul(IKH, track.covariance, new_P);
  for (int i = 0; i < kN; ++i) {
    for (int j = 0; j < kN; ++j) {
      track.covariance[i][j] = new_P[i][j];
    }
  }
  // State size must stay positive.
  track.state[2] = std::max(1.0, track.state[2]);
  track.state[3] = std::max(1.0, track.state[3]);
  for (int i = 0; i < 4; ++i) {
    track.box[i] = det.box[i];
  }
  track.score = det.score;
  track.cls = det.cls;
  track.hits++;
  track.last_update_s = now_s;
  track.detection_index = det.source_index;
  track.matched = true;
}

std::vector<TrackerOutput> ByteTracker::update(
  const std::vector<TrackerInput> & detections, double now_s)
{
  for (Track & track : tracks_) {
    const double dt = std::max(0.0, now_s - track.last_update_s);
    predict(track, dt);
    track.matched = false;
    track.detection_index = -1;
  }

  std::vector<int> high;
  std::vector<int> low;
  for (size_t i = 0; i < detections.size(); ++i) {
    const float s = detections[i].score;
    if (s >= config_.high_score_thresh) {
      high.push_back(static_cast<int>(i));
    } else if (s >= config_.low_score_thresh) {
      low.push_back(static_cast<int>(i));
    }
  }

  auto match_stage = [this, now_s, &detections](
    const std::vector<int> & det_indices, std::vector<bool> & det_used,
    std::vector<bool> & track_used) {
      struct Pair
      {
        int track;
        int det;
        double score;
      };
      std::vector<Pair> pairs;
      for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        if (track_used[ti]) {
          continue;
        }
        double pred_box[4];
        state_to_box(tracks_[ti].state, pred_box);
        for (int di : det_indices) {
          if (det_used[di]) {
            continue;
          }
          if (detections[di].cls != tracks_[ti].cls) {
            continue;
          }
          const double score = iou(pred_box, detections[di].box);
          if (score >= config_.match_iou_thresh) {
            pairs.push_back(Pair{static_cast<int>(ti), di, score});
          }
        }
      }
      std::sort(
        pairs.begin(), pairs.end(), [](const Pair & a, const Pair & b) {
          if (a.score != b.score) {
            return a.score > b.score;
          }
          if (a.track != b.track) {
            return a.track < b.track;
          }
          return a.det < b.det;
        });
      for (const Pair & pair : pairs) {
        if (det_used[pair.det] || track_used[pair.track]) {
          continue;
        }
        update_measurement(tracks_[pair.track], detections[pair.det], now_s);
        det_used[pair.det] = true;
        track_used[pair.track] = true;
      }
    };

  std::vector<bool> det_used(detections.size(), false);
  std::vector<bool> track_used(tracks_.size(), false);
  match_stage(high, det_used, track_used);
  match_stage(low, det_used, track_used);

  // New tracks from unmatched high-score detections.
  for (int di : high) {
    if (det_used[di]) {
      continue;
    }
    if (detections[di].score < config_.new_track_thresh) {
      continue;
    }
    Track track;
    track.id = next_id_++;
    init_track(track, detections[di], now_s);
    tracks_.push_back(track);
    det_used[di] = true;
  }

  // Age unmatched tracks and drop expired ones.
  std::vector<Track> kept;
  kept.reserve(tracks_.size());
  for (size_t ti = 0; ti < tracks_.size(); ++ti) {
    Track & track = tracks_[ti];
    const bool was_matched = track.matched ||
      (ti < track_used.size() && track_used[ti]);
    if (!was_matched) {
      if (now_s - track.last_update_s > config_.lost_buffer_s + 1e-9) {
        continue;
      }
      double box[4];
      state_to_box(track.state, box);
      for (int i = 0; i < 4; ++i) {
        track.box[i] = box[i];
      }
      track.detection_index = -1;
    }
    kept.push_back(track);
  }
  tracks_.swap(kept);

  std::vector<TrackerOutput> out;
  out.reserve(tracks_.size());
  for (const Track & track : tracks_) {
    TrackerOutput o;
    o.track_id = track.id;
    o.state = track.matched ? TrackState::kActive : TrackState::kLost;
    for (int i = 0; i < 4; ++i) {
      o.box[i] = track.box[i];
    }
    o.score = track.score;
    o.cls = track.cls;
    o.detection_index = track.detection_index;
    o.age_s = std::max(0.0, now_s - track.first_seen_s);
    o.time_since_update_s = std::max(0.0, now_s - track.last_update_s);
    o.hits = track.hits;
    out.push_back(o);
  }
  // Stable output order by track id.
  std::sort(
    out.begin(), out.end(), [](const TrackerOutput & a, const TrackerOutput & b) {
      return a.track_id < b.track_id;
    });
  return out;
}
}  // namespace robot_webrtc::av
