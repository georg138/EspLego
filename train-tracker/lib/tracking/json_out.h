#pragma once
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>

namespace tracking {

// Tiny JSON appender (snprintf-based, no library): keys and strings here are
// plain ASCII from the firmware, only quotes/backslashes/control chars are
// escaped. Numbers that are not finite become null.
class JsonOut {
 public:
  std::string s;

  void raw(const char* t) { s += t; }
  void fmt(const char* f, ...) __attribute__((format(printf, 2, 3))) {
    char b[96];
    va_list ap;
    va_start(ap, f);
    vsnprintf(b, sizeof b, f, ap);
    va_end(ap);
    s += b;
  }
  void key(const char* k) { fmt("\"%s\":", k); }
  void num(float v, int dec = 1) {
    if (!std::isfinite(v)) { s += "null"; return; }
    fmt("%.*f", dec, double(v));
  }
  void integer(long v) { fmt("%ld", v); }
  void boolean(bool v) { s += v ? "true" : "false"; }
  void str(const char* v) {
    s += '"';
    for (; *v; v++) {
      const unsigned char c = static_cast<unsigned char>(*v);
      if (c == '"' || c == '\\') { s += '\\'; s += char(c); }
      else if (c < 0x20) fmt("\\u%04x", c);
      else s += char(c);
    }
    s += '"';
  }
  // `,` before every element but the first of a list/object
  void sep(bool& first) {
    if (!first) s += ',';
    first = false;
  }
};

}  // namespace tracking
