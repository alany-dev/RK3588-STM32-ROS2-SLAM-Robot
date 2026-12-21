// Unit checks for the ticket-05 latency primitives. Pure C++17, no board
// dependencies, so it runs on the VM as well as on the RK3588.
//
// Build/run: g++ -std=c++17 -O2 -Wall -Wextra -o latency_math_test latency_math_test.cpp && ./latency_math_test
#include <cmath>
#include <cstdio>
#include <vector>

#include "latency_math.hpp"

namespace {

int g_failures = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    std::printf("FAIL %s\n", what);
    ++g_failures;
  }
}

void checkNear(double got, double want, double tol, const char* what) {
  if (std::fabs(got - want) > tol) {
    std::printf("FAIL %s: got %.9f want %.9f (tol %.3g)\n", what, got, want, tol);
    ++g_failures;
  }
}

}  // namespace

int main() {
  using namespace latency_math;

  // 90 kHz conversion: one tick is 11.111... us, mod 2^32 applies.
  check(rtpFromUs(0) == 0u, "rtp at zero");
  check(rtpFromUs(100000) == 9000u, "rtp 100 ms = 9000 ticks");
  checkNear(rtpToUs(9000), 100000.0, 1e-6, "rtpToUs round trip");
  const uint64_t wrap_us = (uint64_t(1) << 32) * 100 / 9;  // first wrap point
  check(rtpFromUs(wrap_us - 100) > 0xFFFFFF00u, "rtp just before wrap");
  check(rtpFromUs(wrap_us + 100) < 0x1000u, "rtp just after wrap");

  // Unwrap accepts small signed deltas and rejects session resets.
  uint64_t out = 0;
  check(unwrapRtp(0xFFFFF000u, 0x00001000u, 90000, &out) && out == 0x100001000ull,
        "unwrap across 32-bit wrap");
  check(!unwrapRtp(1000, 1000 + 90000 * 10, 90000, &out), "unwrap rejects large step");
  check(!unwrapRtp(1000000, 10, 90000, &out), "unwrap rejects negative session reset");

  // Clock filter: median of the samples that survive the 1.5x min-RTT gate.
  // rtt 2.0 / 2.4 / 2.6 all pass (gate = 3.0); rtt 100 is dropped.
  ClockOffsetFilter f(10);
  f.add(1000.0, 51001.0, 1002.0);   // rtt 2.0, offset 50000
  f.add(2000.0, 52001.2, 2002.4);   // rtt 2.4, offset 50000
  f.add(3000.0, 53005.3, 3002.6);   // rtt 2.6, offset 50004
  f.add(4000.0, 54050.0, 4100.0);   // rtt 100 -> filtered out
  checkNear(f.minRttMs(), 2.0, 1e-9, "min rtt");
  checkNear(f.offsetMs(), 50000.0, 1e-9, "median offset drops slow sample");
  checkNear(f.uncertaintyMs(), 1.0 + 4.0, 1e-9, "uncertainty = min_rtt/2 + spread");

  // Nearest-rank percentile and the window segments.
  std::vector<double> v{5, 1, 4, 2, 3};
  checkNear(percentile(v, 0.50), 3.0, 1e-9, "p50 nearest rank");
  checkNear(percentile(v, 0.95), 5.0, 1e-9, "p95 clamps to max");

  WindowStats w(4, 1000000);
  FrameSample s;
  s.capture_us = 0; s.eis_done_us = 1000; s.encode_start_us = 2000;
  s.encode_done_us = 5000; s.send_us = 6000;
  w.add(s);
  WindowStats::Segment a, b, c, d, e;
  w.segments(10000, &a, &b, &c, &d, &e);
  checkNear(a.p50, 1.0, 1e-9, "capture_to_eis ms");
  checkNear(b.p50, 1.0, 1e-9, "eis_to_encode ms");
  checkNear(c.p50, 3.0, 1e-9, "encode ms");
  checkNear(d.p50, 1.0, 1e-9, "encode_to_send ms");

  // e2e and alignment sign conventions.
  checkNear(e2eMs(120.0, 50000.0, 50030.0), 90.0, 1e-9, "e2e = display + offset - capture");
  checkNear(alignMs(110.0, 90.0), 20.0, 1e-9, "align = t_v - t_c");
  checkNear(alignForOverlayMs(80.0, 90.0), 0.0, 1e-9, "negative align clamps to 0");

  if (g_failures == 0) {
    std::printf("latency_math_test: all checks passed\n");
    return 0;
  }
  std::printf("latency_math_test: %d failure(s)\n", g_failures);
  return 1;
}
