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

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_webrtc::common
{
// Minimal HS256 JWT verification for the session token minted by the
// signalling service (`deploy/vps/signaling/signaling/auth.py`
// `issue_session_token`).  The Data node has no JWT library, and the only
// claims it needs are sid/role/robot_id/exp, so verification is deliberately
// small: header must be HS256+JWT, signature is HMAC-SHA256 over
// `header.payload` with the shared `jwt_secret`, and `exp` must be in the
// future.  Any deviation is a hard rejection, never a degraded acceptance.
struct SessionClaims
{
  std::string sid;
  std::string robot_id;
  std::string role;
  std::string device_id;
  std::string endpoint;
  int64_t expires_at_unix = 0;
  int64_t token_version = 0;
};

enum class JwtStatus
{
  kOk,
  kMalformed,
  kBadSignature,
  kExpired,
  kMissingClaim,
};

const char * jwt_status_name(JwtStatus status);

// `now_unix` is wall-clock seconds; callers pass the current time so the check
// stays testable.
JwtStatus verify_session_jwt(
  const std::string & token, const std::string & secret, int64_t now_unix,
  SessionClaims & claims);

// Base64url without padding, used by the header/payload/signature segments.
std::string base64url_encode(const uint8_t * data, size_t size);
bool base64url_decode(const std::string & text, std::vector<uint8_t> & out);

// HMAC-SHA256 digest helper (OpenSSL-backed).
std::array<uint8_t, 32> hmac_sha256(
  const uint8_t * key, size_t key_size, const uint8_t * data, size_t data_size);
}  // namespace robot_webrtc::common
