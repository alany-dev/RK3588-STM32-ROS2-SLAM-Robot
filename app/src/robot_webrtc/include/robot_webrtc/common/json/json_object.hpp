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
#include <string>
#include <utility>
#include <vector>

// Minimal, allocation-light JSON layer for the \`control\` DataChannel.
//
// Only the object/value subset used by the control protocol is supported: no
// arrays beyond a small vector, no deep nesting.  The parser reports whether a
// value was present so that \"field missing\" and \"field null\" stay distinct.
namespace robot_webrtc::common
{
enum class JsonType
{
  kNull,
  kBool,
  kNumber,
  kString,
  // Nested containers, kept verbatim in `text` (see `json_object_field` and
  // `JsonValue::as_array`).
  kObject,
  kArray,
};

struct JsonValue;

// Shallow, fixed-capacity list of the elements of a captured array.
class JsonArray
{
public:
  static constexpr size_t kMaxItems = 64;

  explicit JsonArray(size_t max_items = kMaxItems)
  : max_items_(max_items) {}

  void clear()
  {
    count_ = 0;
    overflowed_ = false;
  }
  void push(JsonValue value);
  size_t count() const {return count_;}
  // True when the source array held more than kMaxItems elements.
  bool overflowed() const {return overflowed_;}
  bool at(size_t index, JsonValue & out) const;

private:
  size_t max_items_ = kMaxItems;
  std::vector<JsonValue> storage_;
  size_t count_ = 0;
  bool overflowed_ = false;
};

struct JsonValue
{
  JsonType type = JsonType::kNull;
  bool boolean = false;
  double number = 0.0;
  std::string text;

  bool is_null() const {return type == JsonType::kNull;}
  bool is_bool() const {return type == JsonType::kBool;}
  bool is_number() const {return type == JsonType::kNumber;}
  bool is_string() const {return type == JsonType::kString;}
  bool is_object() const {return type == JsonType::kObject;}
  bool is_array() const {return type == JsonType::kArray;}

  // Fills `out` with the elements of a captured array.
  bool as_array(JsonArray & out) const;
};

// Flat object parser: unknown fields are ignored by the protocol layer, so the
// parser keeps them only as opaque values and never rejects them.
class JsonObject
{
public:
  static constexpr size_t kMaxFields = 32;

  bool parse(const char * data, size_t size, std::string & error);

  // Returns false when the field is absent.
  bool get(const std::string & key, JsonValue & out) const;

private:
  struct Field
  {
    std::string key;
    JsonValue value;
  };

  Field fields_[kMaxFields] = {};
  size_t count_ = 0;
};

// Reads one field out of a nested object value captured by JsonObject::get.
bool json_object_field(const JsonValue & object, const std::string & key, JsonValue & out);

void json_escape_into(std::string & out, const std::string & value);

// Thin builder for the reply objects; keys are emitted in insertion order
// which keeps the wire output readable and diffable in tests.
class JsonBuilder
{
public:
  JsonBuilder & string(const std::string & key, const std::string & value);
  JsonBuilder & number(const std::string & key, double value);
  JsonBuilder & integer(const std::string & key, int64_t value);
  JsonBuilder & boolean(const std::string & key, bool value);
  JsonBuilder & null(const std::string & key);
  // Inserts an already-serialized JSON value verbatim (arrays/objects).
  JsonBuilder & raw(const std::string & key, const std::string & json_value);
  std::string str() const;

private:
  void key_prefix(const std::string & key);
  std::string out_ = "{";
};
}  // namespace robot_webrtc::common
