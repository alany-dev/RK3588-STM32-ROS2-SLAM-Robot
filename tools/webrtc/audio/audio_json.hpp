// Minimal JSON value used by the audio benchmark tools (no external deps).
#pragma once
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>
namespace robot_audio {
struct J {
  enum Type { NUL, BOOL, NUM, STR, ARR, OBJ } t = NUL;
  bool b = false; double n = 0; std::string s;
  std::vector<J> a;
  std::vector<std::pair<std::string, J>> o;
  J() {}
  static J boolean(bool v) { J j; j.t = BOOL; j.b = v; return j; }
  static J num(double v) { J j; j.t = NUM; j.n = v; return j; }
  static J str(const std::string& v) { J j; j.t = STR; j.s = v; return j; }
  static J arr() { J j; j.t = ARR; return j; }
  static J obj() { J j; j.t = OBJ; return j; }
  J& add(J v) { a.push_back(std::move(v)); return *this; }
  J& set(const std::string& k, J v) {
    for (auto& kv : o) if (kv.first == k) { kv.second = std::move(v); return *this; }
    o.emplace_back(k, std::move(v)); return *this;
  }
  static std::string esc(const std::string& in) {
    std::string out;
    for (unsigned char c : in) {
      switch (c) {
        case '"': out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\n': out += "\\n"; break;
        case '\r': out += "\\r"; break;
        case '\t': out += "\\t"; break;
        default:
          if (c < 0x20) { char b[8]; std::snprintf(b, sizeof(b), "\\u%04x", (unsigned)c); out += b; }
          else out += (char)c;
      }
    }
    return out;
  }
  void dumpTo(std::string& out, int ind) const {
    switch (t) {
      case NUL: out += "null"; break;
      case BOOL: out += b ? "true" : "false"; break;
      case NUM: {
        char buf[64];
        if (std::isfinite(n) && n == (double)(long long)n && std::fabs(n) < 1e15)
          std::snprintf(buf, sizeof(buf), "%lld", (long long)n);
        else if (!std::isfinite(n)) std::snprintf(buf, sizeof(buf), "null");
        else std::snprintf(buf, sizeof(buf), "%.6g", n);
        out += buf; break; }
      case STR: out += '"'; out += esc(s); out += '"'; break;
      case ARR:
        if (a.empty()) { out += "[]"; break; }
        out += "[\n";
        for (size_t i = 0; i < a.size(); ++i) {
          out.append((size_t)(ind + 1) * 2, ' '); a[i].dumpTo(out, ind + 1);
          if (i + 1 < a.size()) out += ',';
          out += '\n';
        }
        out.append((size_t)ind * 2, ' '); out += ']'; break;
      case OBJ:
        if (o.empty()) { out += "{}"; break; }
        out += "{\n";
        for (size_t i = 0; i < o.size(); ++i) {
          out.append((size_t)(ind + 1) * 2, ' '); out += '"'; out += esc(o[i].first); out += "\": ";
          o[i].second.dumpTo(out, ind + 1);
          if (i + 1 < o.size()) out += ',';
          out += '\n';
        }
        out.append((size_t)ind * 2, ' '); out += '}'; break;
    }
  }
  std::string dump() const { std::string out; dumpTo(out, 0); return out; }
};
}  // namespace robot_audio