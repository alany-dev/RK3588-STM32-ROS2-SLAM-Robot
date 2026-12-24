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
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

// Versioned map snapshots on the reliable ordered `telemetry-map` DataChannel
// (ticket 15 §3).  A map payload is compressed once (PNG for the global
// occupancy map, raw uint8 for the rolling local costmap), then split into
// <=32 KB chunks.  Every chunk is a self-describing binary envelope:
//
//   u32 total_len   bytes after this field (rest of the frame)
//   u32 magic       0x524D4150 ("RMAP")
//   u32 json_len    length of the UTF-8 metadata JSON that follows
//   u8  json[json_len]
//   u8  payload[]   this chunk's slice of the map payload
//
// Metadata JSON:
//   {"schema_version":1,"msg_id":N,"version":N,"kind":"global"|"local",
//    "frame_id":"map","width":W,"height":H,"resolution":R,
//    "origin_x":X,"origin_y":Y,"encoding":"png"|"raw_u8",
//    "total_size":N,"chunk_index":I,"chunk_count":C,
//    "map_to_odom":{"x":..,"y":..,"yaw":..}}   // local snapshots only
//
// All integers and floats in the envelope are little-endian.  The metadata
// JSON stays inside the 512-byte header reserve so a full frame never exceeds
// the configured chunk limit (32768 bytes by default).
namespace robot_webrtc::control
{
constexpr uint32_t kMapFrameMagic = 0x524D4150U;
constexpr uint8_t kMapProtocolVersion = 1;
constexpr size_t kMapChunkMaxBytes = 32 * 1024;
constexpr size_t kMapChunkHeaderReserve = 512;
constexpr size_t kMapMaxChunkCount = 4096;
constexpr size_t kMapMaxPayloadBytes = 16 * 1024 * 1024;

struct MapGrid
{
  uint32_t width = 0;
  uint32_t height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::string frame_id = "map";
  // Row-major OccupancyGrid values: -1 unknown, 0..100 free..occupied.
  std::vector<int8_t> data;
};

struct MapToOdom
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  bool valid = false;
};

struct MapSnapshot
{
  uint64_t msg_id = 0;
  uint64_t version = 0;
  std::string kind = "global";
  std::string frame_id = "map";
  uint32_t width = 0;
  uint32_t height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::string encoding = "png";
  std::vector<uint8_t> payload;
  MapToOdom map_to_odom;
};

struct MapChunk
{
  uint64_t msg_id = 0;
  uint64_t version = 0;
  std::string kind;
  std::string frame_id;
  uint32_t width = 0;
  uint32_t height = 0;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::string encoding;
  uint32_t total_size = 0;
  uint32_t chunk_index = 0;
  uint32_t chunk_count = 0;
  MapToOdom map_to_odom;
  std::vector<uint8_t> payload;
};

// PNG grayscale encoder (8-bit, filter 0).  OccupancyGrid values map to the
// conventional map_server palette: occupied=0, free=254, unknown=205.
std::vector<uint8_t> encode_occupancy_png(const MapGrid & grid);
// Rolling local costmap: one byte per cell, unknown=255, costs 0..100 verbatim.
std::vector<uint8_t> encode_costmap_raw_u8(const MapGrid & grid);

std::vector<std::vector<uint8_t>> serialize_map_chunks(
  const MapSnapshot & snapshot, size_t max_chunk_bytes = kMapChunkMaxBytes);
bool parse_map_chunk(
  const uint8_t * data, size_t size, MapChunk & out, std::string * error = nullptr);

// Sender-side cache: keeps only the current snapshot/chunks per kind, replaces
// them on change and hands the same chunks to a reconnecting session.
class MapSnapshotCache
{
public:
  explicit MapSnapshotCache(size_t max_chunk_bytes = kMapChunkMaxBytes);

  bool update_global(const MapGrid & grid);
  bool update_local(const MapGrid & grid, const MapToOdom & map_to_odom);
  bool has(const std::string & kind) const;
  uint64_t version(const std::string & kind) const;
  uint64_t msg_id(const std::string & kind) const;
  const std::vector<std::vector<uint8_t>> & chunks(const std::string & kind) const;
  const MapSnapshot & snapshot(const std::string & kind) const;
  void clear();

private:
  size_t max_chunk_bytes_;
  uint64_t next_msg_id_ = 0;
  uint64_t next_global_version_ = 0;
  uint64_t next_local_version_ = 0;
  std::map<std::string, MapSnapshot> snapshots_;
  std::map<std::string, std::vector<std::vector<uint8_t>>> chunks_;
};

// Receiver-side reassembler: drops stale versions/msg_ids, buffers chunks by
// index, clears incomplete transfers when a newer snapshot starts and commits
// the complete payload atomically when the last chunk arrives.
class MapSnapshotAssembler
{
public:
  enum class Result
  {
    kNeedMore,
    kComplete,
    kStale,
    kRejected,
  };

  explicit MapSnapshotAssembler(size_t max_payload_bytes = kMapMaxPayloadBytes);

  Result accept(const MapChunk & chunk, MapSnapshot & completed);
  bool has(const std::string & kind) const;
  uint64_t version(const std::string & kind) const;
  const MapSnapshot & snapshot(const std::string & kind) const;
  void reset();

private:
  struct Pending
  {
    bool active = false;
    uint64_t msg_id = 0;
    uint64_t version = 0;
    std::string kind;
    std::string frame_id;
    std::string encoding;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t chunk_count = 0;
    uint32_t total_size = 0;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    MapToOdom map_to_odom;
    std::vector<std::vector<uint8_t>> chunks;
    std::vector<bool> received;
    size_t received_count = 0;
    size_t received_bytes = 0;
  };

  struct KindState
  {
    bool has_snapshot = false;
    uint64_t version = 0;
    uint64_t msg_id = 0;
    MapSnapshot snapshot;
    Pending pending;
  };

  KindState & state_for(const std::string & kind);
  Result start_pending(KindState & state, const MapChunk & chunk);
  static bool same_pending_metadata(const MapChunk & chunk, const Pending & pending);

  size_t max_payload_bytes_;
  std::map<std::string, KindState> states_;
};
}  // namespace robot_webrtc::control
