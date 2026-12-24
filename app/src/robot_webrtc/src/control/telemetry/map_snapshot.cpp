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
#include "robot_webrtc/control/telemetry/map_snapshot.hpp"

#include <zlib.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <utility>
#include <vector>


#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::control
{
using common::JsonBuilder;
using common::JsonObject;
using common::JsonValue;

namespace
{
void put_be32(std::vector<uint8_t> & out, uint32_t value)
{
  out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFU));
  out.push_back(static_cast<uint8_t>(value & 0xFFU));
}

void put_le32(std::vector<uint8_t> & out, uint32_t value)
{
  out.push_back(static_cast<uint8_t>(value & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 16) & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 24) & 0xFFU));
}

uint32_t load_le32(const uint8_t * p)
{
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

bool valid_grid(const MapGrid & grid)
{
  if (grid.width == 0 || grid.height == 0 || grid.width > 8192 || grid.height > 8192) {
    return false;
  }
  if (grid.data.size() != static_cast<size_t>(grid.width) * grid.height) {
    return false;
  }
  if (!std::isfinite(grid.resolution) || grid.resolution <= 0.0 ||
    !std::isfinite(grid.origin_x) || !std::isfinite(grid.origin_y))
  {
    return false;
  }
  return true;
}

uint8_t occupancy_to_gray(int8_t value)
{
  if (value < 0) {
    return 205;
  }
  if (value >= 100) {
    return 0;
  }
  if (value <= 0) {
    return 254;
  }
  const int gray = 254 - (static_cast<int>(value) * 254) / 100;
  return static_cast<uint8_t>(std::clamp(gray, 0, 254));
}

uint8_t occupancy_to_cost_u8(int8_t value)
{
  if (value < 0) {
    return 255;
  }
  return static_cast<uint8_t>(std::clamp(static_cast<int>(value), 0, 100));
}

void append_png_chunk(
  std::vector<uint8_t> & out, const char type[4], const std::vector<uint8_t> & data)
{
  put_be32(out, static_cast<uint32_t>(data.size()));
  const uint8_t type_bytes[4] = {
    static_cast<uint8_t>(type[0]), static_cast<uint8_t>(type[1]),
    static_cast<uint8_t>(type[2]), static_cast<uint8_t>(type[3])};
  out.insert(out.end(), type_bytes, type_bytes + 4);
  out.insert(out.end(), data.begin(), data.end());
  uLong crc = crc32(0L, Z_NULL, 0);
  crc = crc32(crc, type_bytes, 4);
  if (!data.empty()) {
    crc = crc32(crc, data.data(), static_cast<uInt>(data.size()));
  }
  put_be32(out, static_cast<uint32_t>(crc));
}

std::string metadata_json(
  const MapSnapshot & snapshot, uint32_t chunk_index, uint32_t chunk_count,
  uint32_t total_size)
{
  JsonBuilder builder;
  builder.integer("schema_version", kMapProtocolVersion);
  builder.integer("msg_id", static_cast<int64_t>(snapshot.msg_id));
  builder.integer("version", static_cast<int64_t>(snapshot.version));
  builder.string("kind", snapshot.kind);
  builder.string("frame_id", snapshot.frame_id.substr(0, 64));
  builder.integer("width", static_cast<int64_t>(snapshot.width));
  builder.integer("height", static_cast<int64_t>(snapshot.height));
  builder.number("resolution", snapshot.resolution);
  builder.number("origin_x", snapshot.origin_x);
  builder.number("origin_y", snapshot.origin_y);
  builder.string("encoding", snapshot.encoding);
  builder.integer("total_size", static_cast<int64_t>(total_size));
  builder.integer("chunk_index", static_cast<int64_t>(chunk_index));
  builder.integer("chunk_count", static_cast<int64_t>(chunk_count));
  if (snapshot.kind == "local") {
    JsonBuilder map_to_odom;
    map_to_odom.number("x", snapshot.map_to_odom.x);
    map_to_odom.number("y", snapshot.map_to_odom.y);
    map_to_odom.number("yaw", snapshot.map_to_odom.yaw);
    map_to_odom.boolean("valid", snapshot.map_to_odom.valid);
    builder.raw("map_to_odom", map_to_odom.str());
  }
  return builder.str();
}

bool get_number(const JsonObject & object, const char * key, double & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_number() || !std::isfinite(value.number)) {
    return false;
  }
  out = value.number;
  return true;
}

bool get_u64(const JsonObject & object, const char * key, uint64_t & out)
{
  double value = 0.0;
  if (!get_number(object, key, value)) {
    return false;
  }
  if (value < 0.0 || std::floor(value) != value ||
    value > 9007199254740992.0)
  {
    return false;
  }
  out = static_cast<uint64_t>(value);
  return true;
}

bool get_u32(const JsonObject & object, const char * key, uint32_t & out)
{
  uint64_t value = 0;
  if (!get_u64(object, key, value) || value > std::numeric_limits<uint32_t>::max()) {
    return false;
  }
  out = static_cast<uint32_t>(value);
  return true;
}

bool get_string(const JsonObject & object, const char * key, std::string & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_string()) {
    return false;
  }
  out = value.text;
  return true;
}

bool get_bool(const JsonObject & object, const char * key, bool & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_bool()) {
    return false;
  }
  out = value.boolean;
  return true;
}

bool same_map(const MapSnapshot & a, const MapSnapshot & b)
{
  return a.kind == b.kind && a.frame_id == b.frame_id &&
         a.width == b.width && a.height == b.height &&
         a.resolution == b.resolution &&
         a.origin_x == b.origin_x && a.origin_y == b.origin_y &&
         a.encoding == b.encoding && a.payload == b.payload &&
         a.map_to_odom.x == b.map_to_odom.x &&
         a.map_to_odom.y == b.map_to_odom.y &&
         a.map_to_odom.yaw == b.map_to_odom.yaw &&
         a.map_to_odom.valid == b.map_to_odom.valid;
}

bool valid_chunk_metadata(const MapChunk & chunk, size_t max_payload_bytes)
{
  if (chunk.kind != "global" && chunk.kind != "local") {
    return false;
  }
  if (chunk.encoding != "png" && chunk.encoding != "raw_u8") {
    return false;
  }
  if (chunk.width == 0 || chunk.height == 0 ||
    chunk.width > 8192 || chunk.height > 8192)
  {
    return false;
  }
  if (!std::isfinite(chunk.resolution) || chunk.resolution <= 0.0 ||
    !std::isfinite(chunk.origin_x) || !std::isfinite(chunk.origin_y))
  {
    return false;
  }
  if (chunk.chunk_count == 0 || chunk.chunk_count > kMapMaxChunkCount ||
    chunk.chunk_index >= chunk.chunk_count)
  {
    return false;
  }
  if (chunk.total_size == 0 || chunk.total_size > max_payload_bytes) {
    return false;
  }
  if (chunk.payload.empty() || chunk.payload.size() > chunk.total_size) {
    return false;
  }
  return true;
}

}  // namespace

std::vector<uint8_t> encode_occupancy_png(const MapGrid & grid)
{
  if (!valid_grid(grid)) {
    return {};
  }
  std::vector<uint8_t> raw;
  raw.reserve(static_cast<size_t>(grid.height) * (grid.width + 1));
  for (uint32_t y = 0; y < grid.height; ++y) {
    raw.push_back(0);  // PNG filter type: None
    const size_t row = static_cast<size_t>(y) * grid.width;
    for (uint32_t x = 0; x < grid.width; ++x) {
      raw.push_back(occupancy_to_gray(grid.data[row + x]));
    }
  }
  uLongf compressed_size = compressBound(static_cast<uLong>(raw.size()));
  std::vector<uint8_t> compressed(compressed_size);
  if (compress2(
      compressed.data(), &compressed_size, raw.data(),
      static_cast<uLong>(raw.size()), Z_BEST_SPEED) != Z_OK)
  {
    return {};
  }
  compressed.resize(compressed_size);

  std::vector<uint8_t> png;
  const uint8_t signature[8] = {0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
  png.insert(png.end(), signature, signature + 8);
  std::vector<uint8_t> ihdr;
  put_be32(ihdr, grid.width);
  put_be32(ihdr, grid.height);
  ihdr.push_back(8);  // bit depth
  ihdr.push_back(0);  // color type: grayscale
  ihdr.push_back(0);  // compression
  ihdr.push_back(0);  // filter
  ihdr.push_back(0);  // interlace
  append_png_chunk(png, "IHDR", ihdr);
  append_png_chunk(png, "IDAT", compressed);
  append_png_chunk(png, "IEND", {});
  return png;
}

std::vector<uint8_t> encode_costmap_raw_u8(const MapGrid & grid)
{
  if (!valid_grid(grid)) {
    return {};
  }
  std::vector<uint8_t> payload;
  payload.reserve(grid.data.size());
  for (const int8_t value : grid.data) {
    payload.push_back(occupancy_to_cost_u8(value));
  }
  return payload;
}

std::vector<std::vector<uint8_t>> serialize_map_chunks(
  const MapSnapshot & snapshot, size_t max_chunk_bytes)
{
  if (snapshot.kind != "global" && snapshot.kind != "local") {
    return {};
  }
  if (snapshot.encoding != "png" && snapshot.encoding != "raw_u8") {
    return {};
  }
  if (snapshot.width == 0 || snapshot.height == 0 || snapshot.payload.empty() ||
    snapshot.payload.size() > kMapMaxPayloadBytes ||
    snapshot.payload.size() > std::numeric_limits<uint32_t>::max())
  {
    return {};
  }
  if (!std::isfinite(snapshot.resolution) || snapshot.resolution <= 0.0 ||
    !std::isfinite(snapshot.origin_x) || !std::isfinite(snapshot.origin_y))
  {
    return {};
  }
  const size_t limit = max_chunk_bytes < 1024 ? 1024 : max_chunk_bytes;
  if (limit <= kMapChunkHeaderReserve + 12) {
    return {};
  }
  const size_t payload_per_chunk = limit - kMapChunkHeaderReserve - 12;
  const size_t total_size = snapshot.payload.size();
  const size_t chunk_count = (total_size + payload_per_chunk - 1) / payload_per_chunk;
  if (chunk_count == 0 || chunk_count > kMapMaxChunkCount) {
    return {};
  }
  std::vector<std::vector<uint8_t>> frames;
  frames.reserve(chunk_count);
  for (size_t index = 0; index < chunk_count; ++index) {
    const size_t offset = index * payload_per_chunk;
    const size_t length = std::min(payload_per_chunk, total_size - offset);
    const std::string json = metadata_json(
      snapshot, static_cast<uint32_t>(index), static_cast<uint32_t>(chunk_count),
      static_cast<uint32_t>(total_size));
    if (json.size() > kMapChunkHeaderReserve) {
      return {};
    }
    const uint32_t total_len = static_cast<uint32_t>(8 + json.size() + length);
    std::vector<uint8_t> frame;
    frame.reserve(4 + total_len);
    put_le32(frame, total_len);
    put_le32(frame, kMapFrameMagic);
    put_le32(frame, static_cast<uint32_t>(json.size()));
    frame.insert(frame.end(), json.begin(), json.end());
    frame.insert(
      frame.end(), snapshot.payload.begin() + static_cast<std::ptrdiff_t>(offset),
      snapshot.payload.begin() + static_cast<std::ptrdiff_t>(offset + length));
    if (frame.size() > limit) {
      return {};
    }
    frames.push_back(std::move(frame));
  }
  return frames;
}

bool parse_map_chunk(
  const uint8_t * data, size_t size, MapChunk & out, std::string * error)
{
  const auto fail = [error](const std::string & message) {
      if (error != nullptr) {
        *error = message;
      }
      return false;
    };
  if (data == nullptr || size < 12) {
    return fail("frame too short");
  }
  const uint32_t total_len = load_le32(data);
  if (static_cast<size_t>(total_len) + 4 != size) {
    return fail("length prefix mismatch");
  }
  if (load_le32(data + 4) != kMapFrameMagic) {
    return fail("bad magic");
  }
  const uint32_t json_len = load_le32(data + 8);
  if (static_cast<size_t>(json_len) + 12 > size) {
    return fail("metadata length out of range");
  }
  const char * json = reinterpret_cast<const char *>(data + 12);
  JsonObject object;
  std::string parse_error;
  if (!object.parse(json, json_len, parse_error)) {
    return fail("metadata: " + parse_error);
  }
  MapChunk chunk;
  uint64_t schema_version = 0;
  if (!get_u64(object, "schema_version", schema_version) ||
    schema_version != kMapProtocolVersion)
  {
    return fail("unsupported schema_version");
  }
  if (!get_u64(object, "msg_id", chunk.msg_id) ||
    !get_u64(object, "version", chunk.version))
  {
    return fail("missing msg_id/version");
  }
  if (!get_string(object, "kind", chunk.kind) ||
    !get_string(object, "frame_id", chunk.frame_id) ||
    !get_string(object, "encoding", chunk.encoding))
  {
    return fail("missing kind/frame_id/encoding");
  }
  if (chunk.frame_id.size() > 64) {
    return fail("frame_id too long");
  }
  if (!get_u32(object, "width", chunk.width) ||
    !get_u32(object, "height", chunk.height) ||
    !get_u32(object, "total_size", chunk.total_size) ||
    !get_u32(object, "chunk_index", chunk.chunk_index) ||
    !get_u32(object, "chunk_count", chunk.chunk_count))
  {
    return fail("missing integer metadata");
  }
  if (!get_number(object, "resolution", chunk.resolution) ||
    !get_number(object, "origin_x", chunk.origin_x) ||
    !get_number(object, "origin_y", chunk.origin_y))
  {
    return fail("missing map geometry");
  }
  if (chunk.kind == "local") {
    JsonValue map_to_odom;
    if (!object.get("map_to_odom", map_to_odom) || !map_to_odom.is_object()) {
      return fail("local snapshot missing map_to_odom");
    }
    JsonObject nested;
    std::string nested_error;
    if (!nested.parse(map_to_odom.text.data(), map_to_odom.text.size(), nested_error) ||
      !get_number(nested, "x", chunk.map_to_odom.x) ||
      !get_number(nested, "y", chunk.map_to_odom.y) ||
      !get_number(nested, "yaw", chunk.map_to_odom.yaw))
    {
      return fail("invalid map_to_odom");
    }
    bool valid = false;
    if (get_bool(nested, "valid", valid)) {
      chunk.map_to_odom.valid = valid;
    }
  }
  const size_t payload_offset = 12 + json_len;
  chunk.payload.assign(data + payload_offset, data + size);
  if (!valid_chunk_metadata(chunk, kMapMaxPayloadBytes)) {
    return fail("invalid chunk metadata");
  }
  out = std::move(chunk);
  return true;
}

MapSnapshotCache::MapSnapshotCache(size_t max_chunk_bytes)
: max_chunk_bytes_(max_chunk_bytes < 1024 ? 1024 : max_chunk_bytes)
{
}

bool MapSnapshotCache::update_global(const MapGrid & grid)
{
  if (!valid_grid(grid)) {
    return false;
  }
  MapSnapshot candidate;
  candidate.kind = "global";
  candidate.frame_id = grid.frame_id.empty() ? "map" : grid.frame_id;
  candidate.width = grid.width;
  candidate.height = grid.height;
  candidate.resolution = grid.resolution;
  candidate.origin_x = grid.origin_x;
  candidate.origin_y = grid.origin_y;
  candidate.encoding = "png";
  candidate.payload = encode_occupancy_png(grid);
  if (candidate.payload.empty()) {
    return false;
  }
  const auto existing = snapshots_.find("global");
  if (existing != snapshots_.end() && same_map(existing->second, candidate)) {
    return false;
  }
  candidate.version = ++next_global_version_;
  candidate.msg_id = ++next_msg_id_;
  auto chunks = serialize_map_chunks(candidate, max_chunk_bytes_);
  if (chunks.empty()) {
    return false;
  }
  snapshots_["global"] = std::move(candidate);
  chunks_["global"] = std::move(chunks);
  return true;
}

bool MapSnapshotCache::update_local(const MapGrid & grid, const MapToOdom & map_to_odom)
{
  if (!valid_grid(grid)) {
    return false;
  }
  MapSnapshot candidate;
  candidate.kind = "local";
  candidate.frame_id = grid.frame_id.empty() ? "odom" : grid.frame_id;
  candidate.width = grid.width;
  candidate.height = grid.height;
  candidate.resolution = grid.resolution;
  candidate.origin_x = grid.origin_x;
  candidate.origin_y = grid.origin_y;
  candidate.encoding = "raw_u8";
  candidate.payload = encode_costmap_raw_u8(grid);
  candidate.map_to_odom = map_to_odom;
  if (candidate.payload.empty()) {
    return false;
  }
  const auto existing = snapshots_.find("local");
  if (existing != snapshots_.end() && same_map(existing->second, candidate)) {
    return false;
  }
  candidate.version = ++next_local_version_;
  candidate.msg_id = ++next_msg_id_;
  auto chunks = serialize_map_chunks(candidate, max_chunk_bytes_);
  if (chunks.empty()) {
    return false;
  }
  snapshots_["local"] = std::move(candidate);
  chunks_["local"] = std::move(chunks);
  return true;
}

bool MapSnapshotCache::has(const std::string & kind) const
{
  return snapshots_.find(kind) != snapshots_.end();
}

uint64_t MapSnapshotCache::version(const std::string & kind) const
{
  const auto it = snapshots_.find(kind);
  return it == snapshots_.end() ? 0 : it->second.version;
}

uint64_t MapSnapshotCache::msg_id(const std::string & kind) const
{
  const auto it = snapshots_.find(kind);
  return it == snapshots_.end() ? 0 : it->second.msg_id;
}

const std::vector<std::vector<uint8_t>> & MapSnapshotCache::chunks(
  const std::string & kind) const
{
  static const std::vector<std::vector<uint8_t>> kEmpty;
  const auto it = chunks_.find(kind);
  return it == chunks_.end() ? kEmpty : it->second;
}

const MapSnapshot & MapSnapshotCache::snapshot(const std::string & kind) const
{
  static const MapSnapshot kEmpty;
  const auto it = snapshots_.find(kind);
  return it == snapshots_.end() ? kEmpty : it->second;
}

void MapSnapshotCache::clear()
{
  snapshots_.clear();
  chunks_.clear();
}

MapSnapshotAssembler::MapSnapshotAssembler(size_t max_payload_bytes)
: max_payload_bytes_(max_payload_bytes)
{
}

bool MapSnapshotAssembler::same_pending_metadata(
  const MapChunk & chunk, const Pending & pending)
{
  return chunk.msg_id == pending.msg_id && chunk.version == pending.version &&
         chunk.kind == pending.kind && chunk.frame_id == pending.frame_id &&
         chunk.width == pending.width && chunk.height == pending.height &&
         chunk.resolution == pending.resolution &&
         chunk.origin_x == pending.origin_x && chunk.origin_y == pending.origin_y &&
         chunk.encoding == pending.encoding && chunk.total_size == pending.total_size &&
         chunk.chunk_count == pending.chunk_count &&
         chunk.map_to_odom.x == pending.map_to_odom.x &&
         chunk.map_to_odom.y == pending.map_to_odom.y &&
         chunk.map_to_odom.yaw == pending.map_to_odom.yaw &&
         chunk.map_to_odom.valid == pending.map_to_odom.valid;
}

MapSnapshotAssembler::KindState & MapSnapshotAssembler::state_for(const std::string & kind)
{
  return states_[kind];
}

MapSnapshotAssembler::Result MapSnapshotAssembler::start_pending(
  KindState & state, const MapChunk & chunk)
{
  Pending pending;
  pending.active = true;
  pending.msg_id = chunk.msg_id;
  pending.version = chunk.version;
  pending.kind = chunk.kind;
  pending.frame_id = chunk.frame_id;
  pending.encoding = chunk.encoding;
  pending.width = chunk.width;
  pending.height = chunk.height;
  pending.chunk_count = chunk.chunk_count;
  pending.total_size = chunk.total_size;
  pending.resolution = chunk.resolution;
  pending.origin_x = chunk.origin_x;
  pending.origin_y = chunk.origin_y;
  pending.map_to_odom = chunk.map_to_odom;
  pending.chunks.resize(chunk.chunk_count);
  pending.received.assign(chunk.chunk_count, false);
  state.pending = std::move(pending);
  return Result::kNeedMore;
}

MapSnapshotAssembler::Result MapSnapshotAssembler::accept(
  const MapChunk & chunk, MapSnapshot & completed)
{
  if (!valid_chunk_metadata(chunk, max_payload_bytes_)) {
    return Result::kRejected;
  }
  KindState & state = state_for(chunk.kind);
  if (state.has_snapshot) {
    if (chunk.version < state.version) {
      return Result::kStale;
    }
    if (chunk.version == state.version) {
      // Either the already-committed snapshot or an older msg_id with the
      // same version: both are stale duplicates on the receiver side.
      return Result::kStale;
    }
  }
  if (state.pending.active) {
    if (chunk.version < state.pending.version) {
      return Result::kStale;
    }
    if (chunk.version == state.pending.version) {
      if (chunk.msg_id != state.pending.msg_id) {
        return Result::kStale;
      }
    } else {
      // A newer snapshot supersedes whatever was incomplete.
      start_pending(state, chunk);
    }
  } else {
    start_pending(state, chunk);
  }
  Pending & pending = state.pending;
  if (!same_pending_metadata(chunk, pending)) {
    return Result::kRejected;
  }
  if (chunk.chunk_index >= pending.chunks.size()) {
    return Result::kRejected;
  }
  if (pending.received[chunk.chunk_index]) {
    if (pending.chunks[chunk.chunk_index] == chunk.payload) {
      return Result::kNeedMore;
    }
    return Result::kRejected;
  }
  if (pending.received_bytes + chunk.payload.size() > pending.total_size) {
    state.pending = Pending{};
    return Result::kRejected;
  }
  pending.chunks[chunk.chunk_index] = chunk.payload;
  pending.received[chunk.chunk_index] = true;
  ++pending.received_count;
  pending.received_bytes += chunk.payload.size();
  if (pending.received_count < pending.chunk_count) {
    return Result::kNeedMore;
  }
  if (pending.received_bytes != pending.total_size) {
    state.pending = Pending{};
    return Result::kRejected;
  }
  MapSnapshot snapshot;
  snapshot.msg_id = pending.msg_id;
  snapshot.version = pending.version;
  snapshot.kind = pending.kind;
  snapshot.frame_id = pending.frame_id;
  snapshot.width = pending.width;
  snapshot.height = pending.height;
  snapshot.resolution = pending.resolution;
  snapshot.origin_x = pending.origin_x;
  snapshot.origin_y = pending.origin_y;
  snapshot.encoding = pending.encoding;
  snapshot.map_to_odom = pending.map_to_odom;
  snapshot.payload.reserve(pending.total_size);
  for (const auto & part : pending.chunks) {
    snapshot.payload.insert(snapshot.payload.end(), part.begin(), part.end());
  }
  if (snapshot.payload.size() != pending.total_size) {
    state.pending = Pending{};
    return Result::kRejected;
  }
  state.snapshot = snapshot;
  state.version = pending.version;
  state.msg_id = pending.msg_id;
  state.has_snapshot = true;
  state.pending = Pending{};
  completed = std::move(snapshot);
  return Result::kComplete;
}

bool MapSnapshotAssembler::has(const std::string & kind) const
{
  const auto it = states_.find(kind);
  return it != states_.end() && it->second.has_snapshot;
}

uint64_t MapSnapshotAssembler::version(const std::string & kind) const
{
  const auto it = states_.find(kind);
  return it == states_.end() ? 0 : it->second.version;
}

const MapSnapshot & MapSnapshotAssembler::snapshot(const std::string & kind) const
{
  static const MapSnapshot kEmpty;
  const auto it = states_.find(kind);
  if (it == states_.end() || !it->second.has_snapshot) {
    return kEmpty;
  }
  return it->second.snapshot;
}

void MapSnapshotAssembler::reset()
{
  states_.clear();
}
}  // namespace robot_webrtc::control
