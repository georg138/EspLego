#include "api_cmd.h"

#include <cstdlib>
#include <cstring>
#include <vector>

namespace tracking {

namespace {

bool to_int(const std::string& t, long lo, long hi, int* out) {
  if (t.empty()) return false;
  char* end = nullptr;
  const long v = strtol(t.c_str(), &end, 10);
  if (*end || v < lo || v > hi) return false;
  *out = int(v);
  return true;
}

bool to_float(const std::string& t, float* out) {
  if (t.empty()) return false;
  char* end = nullptr;
  const float v = strtof(t.c_str(), &end);
  if (*end || !(v > -1e6f && v < 1e6f)) return false;  // also rejects nan
  *out = v;
  return true;
}

bool on_off(const std::string& t, int* out) {
  if (t == "on") *out = 1;
  else if (t == "off") *out = 0;
  else return false;
  return true;
}

}  // namespace

bool parse_command(const std::string& line_in, Command* cmd) {
  *cmd = Command();
  // "layout load" carries the rest verbatim (multi-line); everything else is
  // one trimmed line split on spaces.
  if (line_in.compare(0, 12, "layout load ") == 0 || line_in.compare(0, 12, "layout load\n") == 0) {
    cmd->type = Command::LAYOUT_LOAD;
    cmd->text = line_in.substr(12);
    if (cmd->text.empty()) *cmd = Command();
    return cmd->type != Command::NONE;
  }
  std::vector<std::string> w;
  std::string cur;
  for (char c : line_in) {
    if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
      if (!cur.empty()) w.push_back(cur), cur.clear();
    } else {
      cur += c;
    }
  }
  if (!cur.empty()) w.push_back(cur);
  if (w.empty()) return false;
  const bool for_b = w[0] == "b";
  if (for_b) {
    w.erase(w.begin());
    if (w.empty()) return false;
  }
  const std::string& c = w[0];
  const size_t n = w.size();
  Command r;
  bool ok = false;
  if (c == "auto" && n == 2) {
    r.type = Command::AUTO;
    ok = on_off(w[1], &r.a);
  } else if (c == "target" && n == 2) {
    r.type = Command::TARGET;
    ok = to_int(w[1], -100, 100, &r.a);
  } else if (c == "stop" && n == 1) {
    r.type = Command::STOP;
    ok = true;
  } else if (c == "cruise" && n == 2) {
    r.type = Command::CRUISE;
    ok = to_int(w[1], 5, 100, &r.a);
  } else if (c == "hub" && n == 2) {
    r.type = Command::HUB;
    ok = to_int(w[1], 1, 5, &r.a);
  } else if (c == "limits" && n == 3) {
    r.type = Command::LIMITS;
    ok = to_int(w[1], 0, 100, &r.a) && to_int(w[2], 0, 100, &r.b) && r.a <= r.b;
  } else if (c == "cal" && n == 2) {
    r.type = Command::CAL;
    r.a = w[1] == "start";
    ok = r.a || w[1] == "stop";
  } else if (c == "model" && n == 2 && w[1] == "forget") {
    r.type = Command::MODEL_FORGET;
    ok = true;
  } else if (c == "rule" && n == 3) {
    r.type = Command::RULE;
    r.a = w[1] == "station" ? 0 : w[1] == "split" ? 1 : w[1] == "trail" ? 2 : -1;
    ok = r.a >= 0 && on_off(w[2], &r.b);
  } else if (c == "wait" && n == 3) {
    r.type = Command::WAIT;
    r.a = w[1] == "station" ? 0 : w[1] == "switch" ? 1 : -1;
    ok = r.a >= 0 && to_int(w[2], 0, r.a == 0 ? 300 : 120, &r.b);
  } else if (c == "gap" && n == 2) {
    r.type = Command::GAP;
    ok = to_int(w[1], 0, 50, &r.a);
  } else if (c == "map" && n == 2 && w[1] == "clear") {
    r.type = Command::MAP_CLEAR;
    ok = true;
  } else if (c == "map" && n == 3 && w[1] == "freeze") {
    r.type = Command::MAP_FREEZE;
    ok = on_off(w[2], &r.a);
  } else if (c == "station" && n == 2 && w[1] == "clear") {
    r.type = Command::STATION_CLEAR;
    ok = true;
  } else if (c == "station" && n == 3) {
    r.type = Command::STATION_SET;
    ok = to_float(w[1], &r.x) && to_float(w[2], &r.y);
  } else if (c == "rec" && n == 2) {
    r.type = Command::REC;
    r.a = w[1] == "start";
    ok = r.a || w[1] == "stop";
  } else if (c == "lapmark" && n == 1) {
    r.type = Command::LAPMARK;
    ok = true;
  } else if (c == "size" && n == 3) {
    r.type = Command::SIZE;
    ok = to_int(w[1], 0, 60, &r.a) && to_int(w[2], 0, 100, &r.b);
  } else if (c == "pair" && n == 2) {
    r.type = Command::PAIR;
    r.a = -1;
    const char* k[] = {"start", "virtual", "go", "stop", "off"};
    for (int i = 0; i < 5; i++)
      if (w[1] == k[i]) r.a = i;
    ok = r.a >= 0;
  }
  if (for_b) {  // only what belongs to a train
    r.train = 1;
    ok = ok && (r.type == Command::AUTO || r.type == Command::TARGET || r.type == Command::STOP ||
                r.type == Command::CRUISE || r.type == Command::HUB || r.type == Command::LIMITS ||
                r.type == Command::CAL || r.type == Command::MODEL_FORGET || r.type == Command::SIZE);
  }
  if (ok) *cmd = r;
  return ok;
}

}  // namespace tracking
