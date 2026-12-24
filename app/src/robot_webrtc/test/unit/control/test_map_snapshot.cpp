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
#include <gtest/gtest.h>

#include <zlib.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "robot_webrtc/control/telemetry/map_snapshot.hpp"

namespace
{
using robot_webrtc::control::MapChunk;
using robot_webrtc::control::MapGrid;
using robot_webrtc::control::MapSnapshot;
using robot_webrtc::control::MapSnapshotAssembler;
using robot_webrtc::control::MapSnapshotCache;
using robot_webrtc::control::MapToOdom;
using robot_webrtc::control::encode_costmap_raw_u8;
using robot_webrtc::control::encode_occupancy_png;
using robot_webrtc::control::kMapChunkMaxBytes;
using robot_webrtc::control::kMapFrameMagic;
using robot_webrtc::control::parse_map_chunk;
using robot_webrtc::control::serialize_map_chunks;

uint32_t load_be32(const std::vector<uint8_t> & data, size_t offset)
{
  return (static_cast<uint32_t>(data[offset]) << 24) |
         (static_cast<uint32_t>(data[offset + 1]) << 16) |
         (static_cast<uint32_t>(data[offset + 2]) << 8) |
         static_cast<uint32_t>(data[offset + 3]);
}

MapSnapshot make_snapshot(
  const std::string & kind, uint64_t version, uint64_t msg_id, size_t payload_size)
{
  MapSnapshot snapshot;
  snapshot.kind = kind;
  snapshot.msg_id = msg_id;
  snapshot.version = version;
  snapshot.frame_id = kind == "global" ? "map" : "odom";
  snapshot.width = 64;
  snapshot.height = 64;
  snapshot.resolution = 0.05;
  snapshot.origin_x = -1.5;
  snapshot.origin_y = -2.5;
  snapshot.encoding = kind == "global" ? "png" : "raw_u8";
  snapshot.payload.resize(payload_size);
  for (size_t i = 0; i < payload_size; ++i) {
    snapshot.payload[i] = static_cast<uint8_t>((i * 37 + version * 11) & 0xFFU);
  }
  if (kind == "local") {
    snapshot.map_to_odom.x = 0.5;
    snapshot.map_to_odom.y = -0.25;
    snapshot.map_to_odom.yaw = 0.1;
    snapshot.map_to_odom.valid = true;
  }
  return snapshot;
}

std::vector<std::vector<uint8_t>> serialize_chunks(const MapSnapshot & snapshot)
{
  return serialize_map_chunks(snapshot, kMapChunkMaxBytes);
}

TEST(MapSnapshotTest, OccupancyGridEncodesAsGrayscalePng)
{
  MapGrid grid;
  grid.width = 4;
  grid.height = 2;
  grid.resolution = 0.05;
  grid.origin_x = 1.0;
  grid.origin_y = 2.0;
  grid.frame_id = "map";
  grid.data = {-1, 0, 100, 50, 0, 100, -1, 25};
  const std::vector<uint8_t> png = encode_occupancy_png(grid);
  ASSERT_GT(png.size(), 32u);
  const uint8_t signature[8] = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
  EXPECT_EQ(std::memcmp(png.data(), signature, 8), 0);
  EXPECT_EQ(load_be32(png, 16), 4u);
  EXPECT_EQ(load_be32(png, 20), 2u);
  EXPECT_EQ(png[24], 8);
  EXPECT_EQ(png[25], 0);
  // Find IDAT, inflate it and check filter bytes + palette mapping.
  size_t offset = 8;
  std::vector<uint8_t> idat;
  while (offset + 12 <= png.size()) {
    const uint32_t length = load_be32(png, offset);
    const std::string type(
      reinterpret_cast<const char *>(png.data() + offset + 4), 4);
    if (type == "IDAT") {
      idat.assign(
        png.begin() + static_cast<std::ptrdiff_t>(offset + 8),
        png.begin() + static_cast<std::ptrdiff_t>(offset + 8 + length));
    }
    offset += 12 + length;
  }
  ASSERT_FALSE(idat.empty());
  std::vector<uint8_t> raw(2 * (4 + 1));
  uLongf raw_size = raw.size();
  ASSERT_EQ(uncompress(raw.data(), &raw_size, idat.data(), idat.size()), Z_OK);
  ASSERT_EQ(raw_size, raw.size());
  const std::vector<uint8_t> expected = {
    0, 205, 254, 0, 127,
    0, 254, 0, 205, 191};
  EXPECT_EQ(raw, expected);
}

TEST(MapSnapshotTest, LocalCostmapUsesRawU8WithUnknownSentinel)
{
  MapGrid grid;
  grid.width = 3;
  grid.height = 2;
  grid.resolution = 0.05;
  grid.frame_id = "odom";
  grid.data = {-1, 0, 100, 50, 10, 99};
  const std::vector<uint8_t> raw = encode_costmap_raw_u8(grid);
  const std::vector<uint8_t> expected = {255, 0, 100, 50, 10, 99};
  EXPECT_EQ(raw, expected);
}

TEST(MapSnapshotTest, GlobalMapChunksReassembleOutOfOrder)
{
  const MapSnapshot snapshot = make_snapshot("global", 3, 7, 100000);
  const auto frames = serialize_chunks(snapshot);
  ASSERT_GE(frames.size(), 4u);
  std::vector<MapChunk> chunks;
  for (const auto & frame : frames) {
    ASSERT_LE(frame.size(), kMapChunkMaxBytes);
    MapChunk chunk;
    std::string error;
    ASSERT_TRUE(parse_map_chunk(frame.data(), frame.size(), chunk, &error)) << error;
    EXPECT_EQ(chunk.msg_id, 7u);
    EXPECT_EQ(chunk.version, 3u);
    EXPECT_EQ(chunk.kind, "global");
    EXPECT_EQ(chunk.frame_id, "map");
    EXPECT_EQ(chunk.width, 64u);
    EXPECT_EQ(chunk.height, 64u);
    EXPECT_DOUBLE_EQ(chunk.resolution, 0.05);
    EXPECT_DOUBLE_EQ(chunk.origin_x, -1.5);
    EXPECT_DOUBLE_EQ(chunk.origin_y, -2.5);
    EXPECT_EQ(chunk.encoding, "png");
    EXPECT_EQ(chunk.total_size, 100000u);
    EXPECT_EQ(chunk.chunk_count, frames.size());
    chunks.push_back(std::move(chunk));
  }
  EXPECT_EQ(chunks.front().chunk_index, 0u);
  EXPECT_EQ(chunks.back().chunk_index, static_cast<uint32_t>(frames.size() - 1));

  MapSnapshotAssembler assembler;
  MapSnapshot completed;
  // Reliable ordered channels preserve order, but the reassembler also accepts
  // out-of-order/duplicate chunks from a buggy sender.
  MapSnapshotAssembler::Result result = MapSnapshotAssembler::Result::kNeedMore;
  for (auto it = chunks.rbegin(); it != chunks.rend(); ++it) {
    result = assembler.accept(*it, completed);
    if (result == MapSnapshotAssembler::Result::kComplete) {
      break;
    }
    EXPECT_EQ(result, MapSnapshotAssembler::Result::kNeedMore);
  }
  EXPECT_EQ(result, MapSnapshotAssembler::Result::kComplete);
  EXPECT_EQ(completed.msg_id, 7u);
  EXPECT_EQ(completed.version, 3u);
  EXPECT_EQ(completed.kind, "global");
  EXPECT_EQ(completed.payload, snapshot.payload);
  EXPECT_TRUE(assembler.has("global"));
  EXPECT_EQ(assembler.version("global"), 3u);
  EXPECT_EQ(assembler.snapshot("global").payload, snapshot.payload);
}

TEST(MapSnapshotTest, LocalSnapshotIsSingleChunkWithMapToOdom)
{
  const MapSnapshot snapshot = make_snapshot("local", 4, 9, 3600);
  const auto frames = serialize_chunks(snapshot);
  ASSERT_EQ(frames.size(), 1u);
  MapChunk chunk;
  ASSERT_TRUE(parse_map_chunk(frames[0].data(), frames[0].size(), chunk));
  EXPECT_EQ(chunk.kind, "local");
  EXPECT_EQ(chunk.encoding, "raw_u8");
  EXPECT_EQ(chunk.chunk_count, 1u);
  EXPECT_TRUE(chunk.map_to_odom.valid);
  EXPECT_DOUBLE_EQ(chunk.map_to_odom.x, 0.5);
  EXPECT_DOUBLE_EQ(chunk.map_to_odom.y, -0.25);
  EXPECT_DOUBLE_EQ(chunk.map_to_odom.yaw, 0.1);
  MapSnapshotAssembler assembler;
  MapSnapshot completed;
  EXPECT_EQ(
    assembler.accept(chunk, completed),
    MapSnapshotAssembler::Result::kComplete);
  EXPECT_EQ(completed.payload, snapshot.payload);
  EXPECT_EQ(completed.kind, "local");
}

TEST(MapSnapshotTest, OldVersionsAndOldPacketsAreDropped)
{
  const MapSnapshot v1 = make_snapshot("global", 1, 1, 70000);
  const MapSnapshot v2 = make_snapshot("global", 2, 2, 80000);
  const auto v1_chunks = serialize_chunks(v1);
  const auto v2_chunks = serialize_chunks(v2);
  ASSERT_GE(v1_chunks.size(), 2u);
  ASSERT_GE(v2_chunks.size(), 2u);
  std::vector<MapChunk> v1_parsed;
  std::vector<MapChunk> v2_parsed;
  for (const auto & frame : v1_chunks) {
    MapChunk chunk;
    ASSERT_TRUE(parse_map_chunk(frame.data(), frame.size(), chunk));
    v1_parsed.push_back(std::move(chunk));
  }
  for (const auto & frame : v2_chunks) {
    MapChunk chunk;
    ASSERT_TRUE(parse_map_chunk(frame.data(), frame.size(), chunk));
    v2_parsed.push_back(std::move(chunk));
  }

  MapSnapshotAssembler assembler;
  MapSnapshot completed;
  // Incomplete v1 is superseded by v2.
  EXPECT_EQ(
    assembler.accept(v1_parsed[0], completed),
    MapSnapshotAssembler::Result::kNeedMore);
  EXPECT_EQ(
    assembler.accept(v2_parsed[0], completed),
    MapSnapshotAssembler::Result::kNeedMore);
  // A late v1 chunk is stale while v2 is in progress.
  EXPECT_EQ(
    assembler.accept(v1_parsed[1], completed),
    MapSnapshotAssembler::Result::kStale);
  MapSnapshotAssembler::Result result = MapSnapshotAssembler::Result::kNeedMore;
  for (size_t i = 1; i < v2_parsed.size(); ++i) {
    result = assembler.accept(v2_parsed[i], completed);
  }
  EXPECT_EQ(result, MapSnapshotAssembler::Result::kComplete);
  EXPECT_EQ(completed.version, 2u);
  EXPECT_EQ(completed.msg_id, 2u);
  // Duplicates of the committed version and anything older are stale.
  EXPECT_EQ(
    assembler.accept(v2_parsed[0], completed),
    MapSnapshotAssembler::Result::kStale);
  EXPECT_EQ(
    assembler.accept(v1_parsed[0], completed),
    MapSnapshotAssembler::Result::kStale);

  // A duplicate pending chunk is harmless; conflicting content is rejected.
  const MapSnapshot v3 = make_snapshot("global", 3, 3, 70000);
  const auto v3_chunks = serialize_chunks(v3);
  MapChunk v3_first;
  ASSERT_TRUE(parse_map_chunk(v3_chunks[0].data(), v3_chunks[0].size(), v3_first));
  EXPECT_EQ(assembler.accept(v3_first, completed), MapSnapshotAssembler::Result::kNeedMore);
  EXPECT_EQ(assembler.accept(v3_first, completed), MapSnapshotAssembler::Result::kNeedMore);
  MapChunk conflicting = v3_first;
  conflicting.payload[0] ^= 0xFFU;
  EXPECT_EQ(assembler.accept(conflicting, completed), MapSnapshotAssembler::Result::kRejected);

  assembler.reset();
  EXPECT_FALSE(assembler.has("global"));
  EXPECT_EQ(assembler.version("global"), 0u);
}

TEST(MapSnapshotTest, MalformedFramesAndOversizedAssembliesAreRejected)
{
  const MapSnapshot snapshot = make_snapshot("global", 1, 1, 70000);
  const auto frames = serialize_chunks(snapshot);
  ASSERT_FALSE(frames.empty());
  const std::vector<uint8_t> & frame = frames.front();
  MapChunk chunk;
  ASSERT_TRUE(parse_map_chunk(frame.data(), frame.size(), chunk));

  std::vector<uint8_t> bad = frame;
  bad[4] ^= 0xFFU;  // magic
  EXPECT_FALSE(parse_map_chunk(bad.data(), bad.size(), chunk));
  bad = frame;
  bad[0] ^= 0x01U;  // total length prefix
  EXPECT_FALSE(parse_map_chunk(bad.data(), bad.size(), chunk));
  bad = frame;
  bad.pop_back();  // truncated payload
  EXPECT_FALSE(parse_map_chunk(bad.data(), bad.size(), chunk));
  EXPECT_FALSE(parse_map_chunk(nullptr, 0, chunk));

  // A snapshot larger than the receiver's configured cap is rejected.
  MapSnapshotAssembler tiny(100);
  MapChunk parsed;
  ASSERT_TRUE(parse_map_chunk(frame.data(), frame.size(), parsed));
  MapSnapshot completed;
  EXPECT_EQ(tiny.accept(parsed, completed), MapSnapshotAssembler::Result::kRejected);
}

TEST(MapSnapshotTest, CacheReplacesChangedMapsAndKeepsOnlyCurrentChunks)
{
  MapSnapshotCache cache(kMapChunkMaxBytes);
  MapGrid grid;
  grid.width = 8;
  grid.height = 8;
  grid.resolution = 0.05;
  grid.origin_x = -0.2;
  grid.origin_y = -0.2;
  grid.frame_id = "map";
  grid.data.assign(64, 0);
  grid.data[10] = 100;
  EXPECT_TRUE(cache.update_global(grid));
  EXPECT_EQ(cache.version("global"), 1u);
  EXPECT_EQ(cache.msg_id("global"), 1u);
  EXPECT_FALSE(cache.update_global(grid));
  EXPECT_EQ(cache.version("global"), 1u);
  const auto first_chunks = cache.chunks("global");
  ASSERT_FALSE(first_chunks.empty());
  const uint8_t png_signature[4] = {0x89, 0x50, 0x4E, 0x47};
  EXPECT_EQ(std::memcmp(cache.snapshot("global").payload.data(), png_signature, 4), 0);

  grid.data[11] = 100;
  EXPECT_TRUE(cache.update_global(grid));
  EXPECT_EQ(cache.version("global"), 2u);
  EXPECT_EQ(cache.msg_id("global"), 2u);
  EXPECT_NE(cache.chunks("global"), first_chunks);

  MapGrid local;
  local.width = 60;
  local.height = 60;
  local.resolution = 0.05;
  local.origin_x = -1.5;
  local.origin_y = -1.5;
  local.frame_id = "odom";
  local.data.assign(3600, 0);
  MapToOdom map_to_odom;
  map_to_odom.x = 0.1;
  map_to_odom.y = 0.2;
  map_to_odom.yaw = 0.0;
  map_to_odom.valid = true;
  EXPECT_TRUE(cache.update_local(local, map_to_odom));
  EXPECT_EQ(cache.version("local"), 1u);
  EXPECT_EQ(cache.chunks("local").size(), 1u);
  EXPECT_FALSE(cache.update_local(local, map_to_odom));
  map_to_odom.x = 0.2;
  EXPECT_TRUE(cache.update_local(local, map_to_odom));
  EXPECT_EQ(cache.version("local"), 2u);
  EXPECT_EQ(cache.msg_id("local"), 4u);

  cache.clear();
  EXPECT_FALSE(cache.has("global"));
  EXPECT_FALSE(cache.has("local"));
  EXPECT_EQ(cache.version("global"), 0u);
  EXPECT_TRUE(cache.chunks("global").empty());
}
}  // namespace
