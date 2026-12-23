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

#include "robot_webrtc/common/auth/session_token.hpp"

#include <openssl/evp.h>
#include <openssl/hmac.h>

#include <cstring>
#include <string_view>

#include "robot_webrtc/common/json/json_object.hpp"

namespace robot_webrtc::common
{
const char * jwt_status_name(JwtStatus status)
{
  switch (status) {
    case JwtStatus::kOk: return "ok";
    case JwtStatus::kMalformed: return "malformed";
    case JwtStatus::kBadSignature: return "bad_signature";
    case JwtStatus::kExpired: return "expired";
    case JwtStatus::kMissingClaim: return "missing_claim";
  }
  return "malformed";
}

std::string base64url_encode(const uint8_t * data, size_t size)
{
  static const char * alphabet =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
  std::string out;
  out.reserve((size + 2) / 3 * 4);
  size_t i = 0;
  for (; i + 3 <= size; i += 3) {
    const uint32_t chunk = (static_cast<uint32_t>(data[i]) << 16) |
      (static_cast<uint32_t>(data[i + 1]) << 8) | static_cast<uint32_t>(data[i + 2]);
    out.push_back(alphabet[(chunk >> 18) & 0x3F]);
    out.push_back(alphabet[(chunk >> 12) & 0x3F]);
    out.push_back(alphabet[(chunk >> 6) & 0x3F]);
    out.push_back(alphabet[chunk & 0x3F]);
  }
  const size_t rest = size - i;
  if (rest == 1) {
    const uint32_t chunk = static_cast<uint32_t>(data[i]) << 16;
    out.push_back(alphabet[(chunk >> 18) & 0x3F]);
    out.push_back(alphabet[(chunk >> 12) & 0x3F]);
  } else if (rest == 2) {
    const uint32_t chunk = (static_cast<uint32_t>(data[i]) << 16) |
      (static_cast<uint32_t>(data[i + 1]) << 8);
    out.push_back(alphabet[(chunk >> 18) & 0x3F]);
    out.push_back(alphabet[(chunk >> 12) & 0x3F]);
    out.push_back(alphabet[(chunk >> 6) & 0x3F]);
  }
  return out;
}

bool base64url_decode(const std::string & text, std::vector<uint8_t> & out)
{
  out.clear();
  uint32_t buffer = 0;
  int bits = 0;
  for (const char ch : text) {
    uint32_t value = 0;
    if (ch >= 'A' && ch <= 'Z') {
      value = static_cast<uint32_t>(ch - 'A');
    } else if (ch >= 'a' && ch <= 'z') {
      value = static_cast<uint32_t>(ch - 'a' + 26);
    } else if (ch >= '0' && ch <= '9') {
      value = static_cast<uint32_t>(ch - '0' + 52);
    } else if (ch == '-' || ch == '+') {
      value = 62;
    } else if (ch == '_' || ch == '/') {
      value = 63;
    } else if (ch == '=') {
      break;
    } else {
      return false;
    }
    buffer = (buffer << 6) | value;
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      out.push_back(static_cast<uint8_t>((buffer >> bits) & 0xFF));
    }
  }
  return true;
}

std::array<uint8_t, 32> hmac_sha256(
  const uint8_t * key, size_t key_size, const uint8_t * data, size_t data_size)
{
  std::array<uint8_t, 32> digest{};
  unsigned int length = 0;
  const unsigned char * result = HMAC(
    EVP_sha256(), key, static_cast<int>(key_size), data, data_size, digest.data(), &length);
  if (result == nullptr || length != digest.size()) {
    digest.fill(0);
  }
  return digest;
}

namespace
{
std::vector<std::string> split(const std::string & text, char separator)
{
  std::vector<std::string> parts;
  std::string current;
  for (const char ch : text) {
    if (ch == separator) {
      parts.push_back(current);
      current.clear();
    } else {
      current.push_back(ch);
    }
  }
  parts.push_back(current);
  return parts;
}

bool decode_segment(const std::string & text, std::string & out)
{
  std::vector<uint8_t> bytes;
  if (!base64url_decode(text, bytes)) {
    return false;
  }
  out.assign(bytes.begin(), bytes.end());
  return true;
}

bool read_claim_string(const JsonObject & object, const char * key, std::string & out)
{
  JsonValue value;
  if (!object.get(key, value)) {
    return false;
  }
  if (value.is_string()) {
    out = value.text;
    return true;
  }
  if (value.is_number()) {
    out = std::to_string(static_cast<int64_t>(value.number));
    return true;
  }
  return false;
}

bool read_claim_number(const JsonObject & object, const char * key, int64_t & out)
{
  JsonValue value;
  if (!object.get(key, value) || !value.is_number()) {
    return false;
  }
  out = static_cast<int64_t>(value.number);
  return true;
}
}  // namespace

JwtStatus verify_session_jwt(
  const std::string & token, const std::string & secret, int64_t now_unix,
  SessionClaims & claims)
{
  if (token.empty() || secret.empty()) {
    return JwtStatus::kMalformed;
  }
  const std::vector<std::string> parts = split(token, '.');
  if (parts.size() != 3) {
    return JwtStatus::kMalformed;
  }
  std::string header_json;
  std::string payload_json;
  std::vector<uint8_t> signature;
  if (!decode_segment(parts[0], header_json) || !decode_segment(parts[1], payload_json) ||
    !base64url_decode(parts[2], signature))
  {
    return JwtStatus::kMalformed;
  }

  JsonObject header;
  std::string error;
  if (!header.parse(header_json.data(), header_json.size(), error)) {
    return JwtStatus::kMalformed;
  }
  std::string algorithm;
  std::string type;
  if (!read_claim_string(header, "alg", algorithm) || algorithm != "HS256") {
    return JwtStatus::kMalformed;
  }
  if (!read_claim_string(header, "typ", type) || type != "JWT") {
    return JwtStatus::kMalformed;
  }

  const std::string signed_part = parts[0] + "." + parts[1];
  const std::array<uint8_t, 32> expected = hmac_sha256(
    reinterpret_cast<const uint8_t *>(secret.data()), secret.size(),
    reinterpret_cast<const uint8_t *>(signed_part.data()), signed_part.size());
  if (signature.size() != expected.size()) {
    return JwtStatus::kBadSignature;
  }
  // Constant-time comparison: a timing side channel on the signature must not
  // let an attacker recover the shared secret byte by byte.
  uint8_t diff = 0;
  for (size_t i = 0; i < expected.size(); ++i) {
    diff = static_cast<uint8_t>(diff | (expected[i] ^ signature[i]));
  }
  if (diff != 0) {
    return JwtStatus::kBadSignature;
  }

  JsonObject payload;
  if (!payload.parse(payload_json.data(), payload_json.size(), error)) {
    return JwtStatus::kMalformed;
  }
  SessionClaims parsed;
  if (!read_claim_string(payload, "sid", parsed.sid) ||
    !read_claim_string(payload, "robot_id", parsed.robot_id) ||
    !read_claim_string(payload, "role", parsed.role) ||
    !read_claim_number(payload, "exp", parsed.expires_at_unix))
  {
    return JwtStatus::kMissingClaim;
  }
  read_claim_string(payload, "device_id", parsed.device_id);
  read_claim_string(payload, "endpoint", parsed.endpoint);
  read_claim_number(payload, "ver", parsed.token_version);
  if (parsed.expires_at_unix <= now_unix) {
    return JwtStatus::kExpired;
  }
  claims = parsed;
  return JwtStatus::kOk;
}
}  // namespace robot_webrtc::common
