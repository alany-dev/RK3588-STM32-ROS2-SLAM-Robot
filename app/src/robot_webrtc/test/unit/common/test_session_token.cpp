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

#include <string>
#include <vector>

#include "robot_webrtc/common/auth/session_token.hpp"

// The Data node trusts a browser only after checking the JWT the signalling
// service minted for it (deploy/vps/signaling/signaling/auth.py).  These are
// the attacks that matter: tampering, other robots, expiry, wrong algorithm.
namespace
{
using robot_webrtc::common::JwtStatus;
using robot_webrtc::common::SessionClaims;
using robot_webrtc::common::base64url_decode;
using robot_webrtc::common::base64url_encode;
using robot_webrtc::common::hmac_sha256;
using robot_webrtc::common::verify_session_jwt;

constexpr const char * kSecret = "signalling-test-secret";
constexpr int64_t kNow = 1'767'000'000;

std::string b64(const std::string & text)
{
  return base64url_encode(reinterpret_cast<const uint8_t *>(text.data()), text.size());
}

std::string sign(const std::string & signing_input, const std::string & secret = kSecret)
{
  const auto mac = hmac_sha256(
    reinterpret_cast<const uint8_t *>(secret.data()), secret.size(),
    reinterpret_cast<const uint8_t *>(signing_input.data()), signing_input.size());
  return signing_input + "." + base64url_encode(mac.data(), mac.size());
}

std::string make_token(
  const std::string & sid = "sess-1", const std::string & role = "operator",
  const std::string & robot = "robot", int64_t exp = kNow + 600,
  const std::string & alg = "HS256")
{
  const std::string header = b64("{\"alg\":\"" + alg + "\",\"typ\":\"JWT\"}");
  const std::string payload = b64(
    "{\"sub\":\"user-1\",\"sid\":\"" + sid + "\",\"robot_id\":\"" + robot +
    "\",\"role\":\"" + role + "\",\"device_id\":\"rk3588-1\",\"endpoint\":\"data\","
    "\"ver\":1,\"iat\":" + std::to_string(kNow - 60) + ",\"exp\":" + std::to_string(exp) +
    ",\"jti\":\"j1\"}");
  return sign(header + "." + payload);
}

TEST(SessionTokenTest, ValidTokenYieldsTheClaimsTheNodeNeeds)
{
  SessionClaims claims;
  EXPECT_EQ(verify_session_jwt(make_token(), kSecret, kNow, claims), JwtStatus::kOk);
  EXPECT_EQ(claims.sid, "sess-1");
  EXPECT_EQ(claims.role, "operator");
  EXPECT_EQ(claims.robot_id, "robot");
  EXPECT_EQ(claims.expires_at_unix, kNow + 600);
  EXPECT_EQ(claims.token_version, 1);
}

TEST(SessionTokenTest, TamperedPayloadIsRejected)
{
  const std::string token = make_token();
  const size_t second = token.find('.', token.find('.') + 1);
  std::string forged = token;
  // Flip a character inside the payload; the signature no longer matches.
  forged[token.find('.') + 2] = forged[token.find('.') + 2] == 'A' ? 'B' : 'A';
  SessionClaims claims;
  EXPECT_EQ(verify_session_jwt(forged, kSecret, kNow, claims), JwtStatus::kBadSignature);
  EXPECT_LT(forged.size(), token.size() + second);
}

TEST(SessionTokenTest, EscalatingTheRoleByResigningWithAnotherSecretFails)
{
  const std::string header = b64("{\"alg\":\"HS256\",\"typ\":\"JWT\"}");
  const std::string payload = b64(
    "{\"sid\":\"sess-1\",\"robot_id\":\"robot\",\"role\":\"admin\",\"exp\":" +
    std::to_string(kNow + 600) + "}");
  SessionClaims claims;
  EXPECT_EQ(
    verify_session_jwt(sign(header + "." + payload, "wrong"), kSecret, kNow, claims),
    JwtStatus::kBadSignature);
}

TEST(SessionTokenTest, ExpiredTokenIsRejected)
{
  SessionClaims claims;
  EXPECT_EQ(
    verify_session_jwt(
      make_token("sess-1", "operator", "robot", kNow - 1), kSecret, kNow,
      claims), JwtStatus::kExpired);
}

TEST(SessionTokenTest, NonHs256AlgorithmIsMalformed)
{
  SessionClaims claims;
  // `alg: none` is the classic downgrade attempt.
  EXPECT_NE(
    verify_session_jwt(
      make_token("sess-1", "operator", "robot", kNow + 60, "none"),
      kSecret, kNow, claims), JwtStatus::kOk);
  EXPECT_NE(verify_session_jwt("not-a-jwt", kSecret, kNow, claims), JwtStatus::kOk);
}

TEST(SessionTokenTest, MissingRobotOrSessionClaimIsRejected)
{
  const std::string header = b64("{\"alg\":\"HS256\",\"typ\":\"JWT\"}");
  const std::string payload = b64(
    "{\"role\":\"operator\",\"exp\":" + std::to_string(
      kNow + 600) + "}");
  SessionClaims claims;
  EXPECT_EQ(
    verify_session_jwt(sign(header + "." + payload), kSecret, kNow, claims),
    JwtStatus::kMissingClaim);
}

TEST(SessionTokenTest, Base64UrlRoundTripsWithoutPadding)
{
  const std::string text = "hai?yes~no";
  const std::string encoded = b64(text);
  EXPECT_EQ(encoded.find('='), std::string::npos);
  std::vector<uint8_t> decoded;
  ASSERT_TRUE(base64url_decode(encoded, decoded));
  EXPECT_EQ(std::string(decoded.begin(), decoded.end()), text);
}

}  // namespace
