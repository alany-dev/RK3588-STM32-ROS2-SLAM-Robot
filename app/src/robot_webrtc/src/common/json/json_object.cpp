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
#include "robot_webrtc/common/json/json_object.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace robot_webrtc::common
{
namespace
{
constexpr size_t kMaxDepth = 8;
// Nested objects on the control wire are single level (an ICE server, the
// auth token pair); anything larger is dropped instead of being copied.
constexpr size_t kMaxRawObjectSize = 65536;

struct Cursor
{
  const char * data;
  size_t size;
  size_t pos = 0;

  bool eof() const {return pos >= size;}
  char peek() const {return data[pos];}
  void skip_ws()
  {
    while (!eof() && (peek() == ' ' || peek() == '\t' || peek() == '\n' || peek() == '\r')) {
      ++pos;
    }
  }
};

bool parse_string(Cursor & c, std::string & out)
{
  if (c.eof() || c.peek() != '"') {
    return false;
  }
  ++c.pos;
  out.clear();
  while (!c.eof()) {
    const char ch = c.data[c.pos++];
    if (ch == '"') {
      return true;
    }
    if (ch != '\\') {
      out.push_back(ch);
      continue;
    }
    if (c.eof()) {
      return false;
    }
    const char esc = c.data[c.pos++];
    switch (esc) {
      case '"': out.push_back('"'); break;
      case '\\': out.push_back('\\'); break;
      case '/': out.push_back('/'); break;
      case 'b': out.push_back('\b'); break;
      case 'f': out.push_back('\f'); break;
      case 'n': out.push_back('\n'); break;
      case 'r': out.push_back('\r'); break;
      case 't': out.push_back('\t'); break;
      case 'u': {
          if (c.size - c.pos < 4) {
            return false;
          }
          unsigned code = 0;
          for (int i = 0; i < 4; ++i) {
            const char h = c.data[c.pos++];
            code <<= 4;
            if (h >= '0' && h <= '9') {
              code |= static_cast<unsigned>(h - '0');
            } else if (h >= 'a' && h <= 'f') {
              code |= static_cast<unsigned>(h - 'a' + 10);
            } else if (h >= 'A' && h <= 'F') {
              code |= static_cast<unsigned>(h - 'A' + 10);
            } else {
              return false;
            }
          }
          // Control-protocol identifiers are ASCII; non-ASCII escapes are kept
          // as '?' rather than smuggling invalid UTF-8 into the logs.
          out.push_back(code < 0x80 ? static_cast<char>(code) : '?');
          break;
        }
      default:
        return false;
    }
  }
  return false;
}

bool parse_value(Cursor & c, JsonValue & out, size_t depth);

// Skips a nested array/object without interpreting it: the protocol ignores
// unknown fields but must still stay in sync with the surrounding object.
bool skip_container(Cursor & c, size_t depth)
{
  if (depth > kMaxDepth) {
    return false;
  }
  if (c.eof()) {
    return false;
  }
  const char open = c.peek();
  const char close = open == '{' ? '}' : ']';
  if (open != '{' && open != '[') {
    return false;
  }
  ++c.pos;
  c.skip_ws();
  if (!c.eof() && c.peek() == close) {
    ++c.pos;
    return true;
  }
  while (!c.eof()) {
    c.skip_ws();
    if (open == '{') {
      std::string key;
      if (!parse_string(c, key)) {
        return false;
      }
      c.skip_ws();
      if (c.eof() || c.peek() != ':') {
        return false;
      }
      ++c.pos;
      c.skip_ws();
      JsonValue ignored;
      if (!parse_value(c, ignored, depth + 1)) {
        return false;
      }
    } else {
      JsonValue ignored;
      if (!parse_value(c, ignored, depth + 1)) {
        return false;
      }
    }
    c.skip_ws();
    if (c.eof()) {
      return false;
    }
    if (c.peek() == close) {
      ++c.pos;
      return true;
    }
    if (c.peek() != ',') {
      return false;
    }
    ++c.pos;
  }
  return false;
}

bool parse_value(Cursor & c, JsonValue & out, size_t depth)
{
  if (depth > kMaxDepth) {
    return false;
  }
  c.skip_ws();
  if (c.eof()) {
    return false;
  }
  const char ch = c.peek();
  if (ch == '"') {
    out.type = JsonType::kString;
    return parse_string(c, out.text);
  }
  if (ch == '{' || ch == '[') {
    // Containers are kept verbatim: the control protocol never needs to walk
    // them, but the signalling client and the auth handshake read one level
    // out of them (`token`, `ice_servers`).
    const size_t start = c.pos;
    out = JsonValue{};
    if (!skip_container(c, depth)) {
      return false;
    }
    const size_t length = c.pos - start;
    if (length <= kMaxRawObjectSize) {
      out.type = ch == '{' ? JsonType::kObject : JsonType::kArray;
      out.text.assign(c.data + start, length);
    }
    return true;
  }
  auto match_literal = [&c](const char * literal) {
      const size_t len = std::strlen(literal);
      if (c.size - c.pos < len || std::memcmp(c.data + c.pos, literal, len) != 0) {
        return false;
      }
      c.pos += len;
      return true;
    };
  if (ch == 't' && match_literal("true")) {
    out.type = JsonType::kBool;
    out.boolean = true;
    return true;
  }
  if (ch == 'f' && match_literal("false")) {
    out.type = JsonType::kBool;
    out.boolean = false;
    return true;
  }
  if (ch == 'n' && match_literal("null")) {
    out = JsonValue{};
    return true;
  }
  const size_t start = c.pos;
  if (!c.eof() && (c.peek() == '-' || c.peek() == '+')) {
    ++c.pos;
  }
  bool digits = false;
  while (!c.eof()) {
    const char d = c.peek();
    if ((d >= '0' && d <= '9') || d == '.' || d == 'e' || d == 'E' || d == '+' || d == '-') {
      digits = digits || (d >= '0' && d <= '9');
      ++c.pos;
    } else {
      break;
    }
  }
  if (!digits) {
    c.pos = start;
    return false;
  }
  const std::string token(c.data + start, c.pos - start);
  char * end = nullptr;
  const double value = std::strtod(token.c_str(), &end);
  if (end == nullptr || *end != '\0' || !std::isfinite(value)) {
    return false;
  }
  out.type = JsonType::kNumber;
  out.number = value;
  // Keep the source token so callers can echo a number back verbatim instead of
  // reformatting 250 into 250.000000.
  out.text = token;
  return true;
}
}  // namespace

bool JsonObject::parse(const char * data, size_t size, std::string & error)
{
  count_ = 0;
  if (data == nullptr || size == 0) {
    error = "empty message";
    return false;
  }
  Cursor c{data, size};
  c.skip_ws();
  if (c.eof() || c.peek() != '{') {
    error = "expected a JSON object";
    return false;
  }
  ++c.pos;
  c.skip_ws();
  if (!c.eof() && c.peek() == '}') {
    ++c.pos;
  } else {
    while (!c.eof()) {
      c.skip_ws();
      std::string key;
      if (!parse_string(c, key)) {
        error = "invalid member name";
        return false;
      }
      c.skip_ws();
      if (c.eof() || c.peek() != ':') {
        error = "expected ':'";
        return false;
      }
      ++c.pos;
      JsonValue value;
      if (!parse_value(c, value, 0)) {
        error = "invalid value for '" + key + "'";
        return false;
      }
      if (count_ >= kMaxFields) {
        error = "too many fields";
        return false;
      }
      fields_[count_].key = std::move(key);
      fields_[count_].value = std::move(value);
      ++count_;
      c.skip_ws();
      if (c.eof()) {
        error = "unterminated object";
        return false;
      }
      if (c.peek() == '}') {
        ++c.pos;
        break;
      }
      if (c.peek() != ',') {
        error = "expected ',' or '}'";
        return false;
      }
      ++c.pos;
    }
  }
  c.skip_ws();
  if (!c.eof()) {
    error = "trailing data after object";
    return false;
  }
  return true;
}

bool JsonObject::get(const std::string & key, JsonValue & out) const
{
  for (size_t i = 0; i < count_; ++i) {
    if (fields_[i].key == key) {
      out = fields_[i].value;
      return true;
    }
  }
  return false;
}

bool json_object_field(const JsonValue & object, const std::string & key, JsonValue & out)
{
  if (!object.is_object()) {
    return false;
  }
  JsonObject parsed;
  std::string error;
  if (!parsed.parse(object.text.data(), object.text.size(), error)) {
    return false;
  }
  return parsed.get(key, out);
}

void JsonArray::push(JsonValue value)
{
  if (count_ >= max_items_) {
    overflowed_ = true;
    return;
  }
  if (count_ < storage_.size()) {
    storage_[count_] = std::move(value);
  } else {
    storage_.push_back(std::move(value));
  }
  ++count_;
}

bool JsonArray::at(size_t index, JsonValue & out) const
{
  if (index >= count_) {
    return false;
  }
  out = storage_[index];
  return true;
}

bool JsonValue::as_array(JsonArray & out) const
{
  out.clear();
  if (!is_array()) {
    return false;
  }
  Cursor c{text.data(), text.size()};
  c.skip_ws();
  if (c.eof() || c.peek() != '[') {
    return false;
  }
  ++c.pos;
  c.skip_ws();
  if (!c.eof() && c.peek() == ']') {
    return true;
  }
  while (!c.eof()) {
    JsonValue element;
    if (!parse_value(c, element, 0)) {
      return false;
    }
    out.push(std::move(element));
    c.skip_ws();
    if (c.eof()) {
      return false;
    }
    if (c.peek() == ']') {
      return true;
    }
    if (c.peek() != ',') {
      return false;
    }
    ++c.pos;
    c.skip_ws();
  }
  return false;
}

void json_escape_into(std::string & out, const std::string & value)
{
  out.push_back('"');
  for (const char ch : value) {
    switch (ch) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(ch) < 0x20) {
          static const char * hex = "0123456789abcdef";
          out += "\\u00";
          out.push_back(hex[(static_cast<unsigned char>(ch) >> 4) & 0xF]);
          out.push_back(hex[static_cast<unsigned char>(ch) & 0xF]);
        } else {
          out.push_back(ch);
        }
    }
  }
  out.push_back('"');
}

void JsonBuilder::key_prefix(const std::string & key)
{
  if (out_.size() > 1) {
    out_.push_back(',');
  }
  json_escape_into(out_, key);
  out_.push_back(':');
}

JsonBuilder & JsonBuilder::string(const std::string & key, const std::string & value)
{
  key_prefix(key);
  json_escape_into(out_, value);
  return *this;
}

JsonBuilder & JsonBuilder::number(const std::string & key, double value)
{
  key_prefix(key);
  char buffer[32];
  const double finite = std::isfinite(value) ? value : 0.0;
  std::snprintf(buffer, sizeof(buffer), "%.4f", finite);
  out_ += buffer;
  return *this;
}

JsonBuilder & JsonBuilder::integer(const std::string & key, int64_t value)
{
  key_prefix(key);
  out_ += std::to_string(value);
  return *this;
}

JsonBuilder & JsonBuilder::boolean(const std::string & key, bool value)
{
  key_prefix(key);
  out_ += value ? "true" : "false";
  return *this;
}

JsonBuilder & JsonBuilder::null(const std::string & key)
{
  key_prefix(key);
  out_ += "null";
  return *this;
}

JsonBuilder & JsonBuilder::raw(const std::string & key, const std::string & json_value)
{
  key_prefix(key);
  out_ += json_value.empty() ? std::string("null") : json_value;
  return *this;
}

std::string JsonBuilder::str() const
{
  return out_ + "}";
}
}  // namespace robot_webrtc::common
