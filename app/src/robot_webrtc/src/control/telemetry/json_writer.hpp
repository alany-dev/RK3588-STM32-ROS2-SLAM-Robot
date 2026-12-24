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

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

#include "robot_webrtc/common/json/json_object.hpp"

// Private helper for the telemetry serializers: JsonBuilder without the
// nested-value extension added by other branches, so ticket 14 stays
// independent of uncommitted AV WebRTC work in the shared tree.
namespace robot_webrtc::control::detail
{
class JsonWriter
{
public:
  JsonWriter & string(const std::string & key, const std::string & value)
  {
    key_prefix(key);
    common::json_escape_into(out_, value);
    return *this;
  }

  JsonWriter & number(const std::string & key, double value)
  {
    key_prefix(key);
    char buffer[32];
    const double finite = std::isfinite(value) ? value : 0.0;
    std::snprintf(buffer, sizeof(buffer), "%.4f", finite);
    out_ += buffer;
    return *this;
  }

  JsonWriter & integer(const std::string & key, int64_t value)
  {
    key_prefix(key);
    out_ += std::to_string(value);
    return *this;
  }

  JsonWriter & boolean(const std::string & key, bool value)
  {
    key_prefix(key);
    out_ += value ? "true" : "false";
    return *this;
  }

  JsonWriter & raw(const std::string & key, const std::string & json_value)
  {
    key_prefix(key);
    out_ += json_value.empty() ? std::string("null") : json_value;
    return *this;
  }

  std::string str() const {return out_ + "}";}

private:
  void key_prefix(const std::string & key)
  {
    if (out_.size() > 1) {
      out_.push_back(',');
    }
    common::json_escape_into(out_, key);
    out_.push_back(':');
  }

  std::string out_ = "{";
};
}  // namespace robot_webrtc::control::detail
