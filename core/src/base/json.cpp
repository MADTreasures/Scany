#include "base/json.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "base/types.h"

namespace scany {
namespace {
struct P {
  const char *p, *e;
  int depth = 0;
  [[noreturn]] void fail() { throw Error("Ungültige JSON-Daten"); }
  void ws() { while (p < e && (*p == ' ' || *p == '\n' || *p == '\t' || *p == '\r')) p++; }
  bool lit(const char* s) { size_t n = strlen(s); if ((size_t)(e - p) >= n && !strncmp(p, s, n)) { p += n; return true; } return false; }
  void utf8(std::string& o, unsigned c) {
    if (c < 0x80) o += (char)c;
    else if (c < 0x800) { o += (char)(0xC0 | c >> 6); o += (char)(0x80 | (c & 63)); }
    else if (c < 0x10000) { o += (char)(0xE0 | c >> 12); o += (char)(0x80 | (c >> 6 & 63)); o += (char)(0x80 | (c & 63)); }
    else { o += (char)(0xF0 | c >> 18); o += (char)(0x80 | (c >> 12 & 63)); o += (char)(0x80 | (c >> 6 & 63)); o += (char)(0x80 | (c & 63)); }
  }
  unsigned hex4() { if (e - p < 4) fail(); unsigned v = 0; for (int i = 0; i < 4; i++, p++) { char c = *p; v = v * 16 + (c >= '0' && c <= '9' ? c - '0' : (c | 32) >= 'a' && (c | 32) <= 'f' ? (c | 32) - 'a' + 10 : (fail(), 0)); } return v; }
  std::string str() {
    std::string o;
    p++;
    while (p < e && *p != '"') {
      if (*p != '\\') { o += *p++; continue; }
      if (++p >= e) fail();
      char c = *p++;
      switch (c) {
        case 'n': o += '\n'; break; case 't': o += '\t'; break; case 'r': o += '\r'; break; case 'b': o += '\b'; break; case 'f': o += '\f'; break;
        case 'u': { unsigned u = hex4(); if (u >= 0xD800 && u < 0xDC00 && e - p >= 6 && p[0] == '\\' && p[1] == 'u') { p += 2; unsigned l = hex4(); u = 0x10000 + ((u - 0xD800) << 10) + (l - 0xDC00); } utf8(o, u); break; }
        default: o += c;
      }
    }
    if (p >= e) fail();
    p++;
    return o;
  }
  Json val() {
    if (++depth > 200) fail();
    ws();
    if (p >= e) fail();
    Json r;
    if (*p == '{') {
      r = Json::object(); p++; ws();
      if (p < e && *p == '}') p++;
      else for (;;) {
        ws(); if (p >= e || *p != '"') fail();
        std::string k = str(); ws(); if (p >= e || *p++ != ':') fail();
        r[k] = val(); ws();
        if (p >= e) fail();
        if (*p == ',') { p++; continue; }
        if (*p == '}') { p++; break; }
        fail();
      }
    } else if (*p == '[') {
      r = Json::array(); p++; ws();
      if (p < e && *p == ']') p++;
      else for (;;) {
        r.push(val()); ws();
        if (p >= e) fail();
        if (*p == ',') { p++; continue; }
        if (*p == ']') { p++; break; }
        fail();
      }
    } else if (*p == '"') r = Json(str());
    else if (lit("true")) r = Json(true);
    else if (lit("false")) r = Json(false);
    else if (lit("null")) r = Json();
    else { char* q; double v = strtod(p, &q); if (q == p) fail(); p = q; r = Json(v); }
    depth--;
    return r;
  }
};
void quote(std::string& o, const std::string& s) {
  o += '"';
  for (char ch : s) {
    unsigned char c = (unsigned char)ch;
    if (c == '"' || c == '\\') { o += '\\'; o += ch; }
    else if (c == '\n') o += "\\n";
    else if (c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", c); o += b; }
    else o += ch;
  }
  o += '"';
}
}  // namespace
Json Json::parse(const std::string& s) { P p{s.data(), s.data() + s.size()}; p.ws(); if (p.p >= p.e) return object(); return p.val(); }
void Json::write(std::string& o) const {
  switch (t_) {
    case Null: o += "null"; break;
    case Bool: o += n_ != 0 ? "true" : "false"; break;
    case Num: {
      char b[40];
      if (!std::isfinite(n_)) { o += "null"; break; }
      if (std::fabs(n_) < 1e15 && n_ == std::floor(n_)) snprintf(b, sizeof b, "%lld", (long long)n_);
      else snprintf(b, sizeof b, "%.9g", n_);
      o += b; break;
    }
    case Str: quote(o, s_); break;
    case Arr: { o += '['; bool f = true; for (auto& v : a_) { if (!f) o += ','; f = false; v.write(o); } o += ']'; break; }
    case Obj: { o += '{'; bool f = true; for (auto& v : o_) { if (!f) o += ','; f = false; quote(o, v.first); o += ':'; v.second.write(o); } o += '}'; break; }
  }
}
std::string Json::dump() const { std::string o; write(o); return o; }
}  // namespace scany
