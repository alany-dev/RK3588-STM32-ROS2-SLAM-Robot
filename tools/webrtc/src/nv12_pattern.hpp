// Synthetic NV12 test pattern shared by the MPP encoder, the libx264
// fallback encoder and the standalone benchmarks.
//
// High-entropy luma so the CBR rate controller actually has to work; a smooth
// ramp compresses far below the 4 Mbps target and proves nothing. The texture
// is scrolled horizontally a few pixels per frame, so motion-compensated P
// frames stay cheap while the rate controller still has to hold the target.
#pragma once

#include <cstdint>
#include <cstring>

namespace webrtc_bench {

inline void fill_scrolled_nv12(uint8_t* y_plane, int y_stride,
                               uint8_t* uv_plane, int uv_stride, int width,
                               int height, uint32_t frame_index) {
  const int shift = static_cast<int>((frame_index * 3) % width);
  for (int y = 0; y < height; ++y) {
    uint8_t* row = y_plane + y * y_stride;
    for (int x = 0; x < width; ++x) {
      const int tx = (x + shift) % width;
      uint32_t v = (static_cast<uint32_t>(tx) * 73856093u) ^
                   (static_cast<uint32_t>(y) * 19349663u);
      v ^= v >> 13;
      v *= 0x5bd1e995u;
      v ^= v >> 15;
      row[x] = static_cast<uint8_t>((v + tx + y) & 0xff);
    }
  }
  for (int y = 0; y < height / 2; ++y) {
    uint8_t* row = uv_plane + y * uv_stride;
    for (int x = 0; x < width; x += 2) {
      row[x] = 128;
      row[x + 1] = 128;
    }
  }
}

}  // namespace webrtc_bench
