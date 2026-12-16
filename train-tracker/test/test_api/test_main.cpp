#include <unity.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "api_cmd.h"
#include "api_json.h"
#include "pipeline.h"
#include "replay_csv.h"
#include "run_summary.h"

using namespace tracking;

void setUp() {}
void tearDown() {}

// ---- a strict little JSON checker (no values kept), to test the builders ----
struct JsonCheck {
  const char* p;
  void ws() { while (*p == ' ' || *p == '\n') p++; }
  bool lit(const char* t) {
    const size_t n = strlen(t);
    if (strncmp(p, t, n)) return false;
    p += n;
    return true;
  }
  bool str() {
    if (*p++ != '"') return false;
    while (*p && *p != '"') {
      if (*p == '\\') p++;
      p++;
    }
    return *p++ == '"';
  }
  bool num() {
    char* e;
    strtod(p, &e);
    if (e == p) return false;
    p = e;
    return true;
  }
  bool val() {
    ws();
    if (*p == '{') {
      p++;
      ws();
      if (*p == '}') { p++; return true; }
      for (;;) {
        ws();
        if (!str()) return false;
        ws();
        if (*p++ != ':') return false;
        if (!val()) return false;
        ws();
        if (*p == ',') { p++; continue; }
        return *p++ == '}';
      }
    }
    if (*p == '[') {
      p++;
      ws();
      if (*p == ']') { p++; return true; }
      for (;;) {
        if (!val()) return false;
        ws();
        if (*p == ',') { p++; continue; }
        return *p++ == ']';
      }
    }
    if (*p == '"') return str();
    if (lit("true") || lit("false") || lit("null")) return true;
    return num();
  }
  static bool valid(const std::string& s) {
    JsonCheck c{s.c_str()};
    if (!c.val()) return false;
    c.ws();
    return *c.p == 0;
  }
};

static std::string data_path(const char* name) {
  std::string path = __FILE__;
  return path.substr(0, path.find_last_of('/')) + "/../data/" + name;
}

static std::string read_path(const std::string& path) {
  FILE* f = fopen(path.c_str(), "r");
  TEST_ASSERT_NOT_NULL(f);
  std::string t;
  char b[4096];
  size_t n;
  while ((n = fread(b, 1, sizeof b, f)) > 0) t.append(b, n);
  fclose(f);
  return t;
}

static std::string read_file(const char* name) { return read_path(data_path(name)); }

void test_cmd_parse() {
  Command c;
  TEST_ASSERT_TRUE(parse_command("auto on", &c));
  TEST_ASSERT_EQUAL_INT(Command::AUTO, c.type);
  TEST_ASSERT_EQUAL_INT(1, c.a);
  TEST_ASSERT_TRUE(parse_command("  auto off\r\n", &c));
  TEST_ASSERT_EQUAL_INT(0, c.a);
  TEST_ASSERT_TRUE(parse_command("target -35", &c));
  TEST_ASSERT_EQUAL_INT(-35, c.a);
  TEST_ASSERT_TRUE(parse_command("limits 10 70", &c));
  TEST_ASSERT_EQUAL_INT(10, c.a);
  TEST_ASSERT_EQUAL_INT(70, c.b);
  TEST_ASSERT_TRUE(parse_command("rule trail on", &c));
  TEST_ASSERT_EQUAL_INT(Command::RULE, c.type);
  TEST_ASSERT_EQUAL_INT(2, c.a);
  TEST_ASSERT_EQUAL_INT(1, c.b);
  TEST_ASSERT_TRUE(parse_command("wait switch 7", &c));
  TEST_ASSERT_EQUAL_INT(1, c.a);
  TEST_ASSERT_EQUAL_INT(7, c.b);
  TEST_ASSERT_TRUE(parse_command("station 12.5 -3", &c));
  TEST_ASSERT_EQUAL_INT(Command::STATION_SET, c.type);
  TEST_ASSERT_EQUAL_FLOAT(12.5f, c.x);
  TEST_ASSERT_EQUAL_FLOAT(-3.0f, c.y);
  TEST_ASSERT_TRUE(parse_command("station clear", &c));
  TEST_ASSERT_EQUAL_INT(Command::STATION_CLEAR, c.type);
  TEST_ASSERT_TRUE(parse_command("map freeze on", &c));
  TEST_ASSERT_TRUE(parse_command("map clear", &c));
  TEST_ASSERT_TRUE(parse_command("rec start", &c));
  TEST_ASSERT_EQUAL_INT(1, c.a);
  TEST_ASSERT_TRUE(parse_command("lapmark", &c));
  TEST_ASSERT_TRUE(parse_command("pair virtual", &c));
  TEST_ASSERT_EQUAL_INT(Command::PAIR, c.type);
  TEST_ASSERT_EQUAL_INT(1, c.a);
  TEST_ASSERT_TRUE(parse_command("b cruise 45", &c));
  TEST_ASSERT_EQUAL_INT(Command::CRUISE, c.type);
  TEST_ASSERT_EQUAL_INT(1, c.train);
  TEST_ASSERT_EQUAL_INT(45, c.a);
  TEST_ASSERT_TRUE(parse_command("b size 12 18", &c));
  TEST_ASSERT_EQUAL_INT(18, c.b);
  TEST_ASSERT_FALSE(parse_command("b map clear", &c));
  TEST_ASSERT_FALSE(parse_command("b", &c));
  TEST_ASSERT_FALSE(parse_command("pair", &c));
  TEST_ASSERT_TRUE(parse_command("layout load abc\ndef\n", &c));
  TEST_ASSERT_EQUAL_INT(Command::LAYOUT_LOAD, c.type);
  TEST_ASSERT_EQUAL_STRING("abc\ndef\n", c.text.c_str());
}

void test_cmd_rejects() {
  Command c;
  const char* bad[] = {"", "   ", "auto", "auto maybe", "target 101", "target x", "target 5x",
                       "cruise 4", "hub 6", "hub 0", "limits 80 20", "limits 1 101",
                       "rule foo on", "rule station maybe", "wait station 301", "wait switch 121",
                       "gap 51", "station 1", "station nan 1", "station 1 inf", "map",
                       "map freeze", "cal pause", "rec", "stop now", "layout load ", "reboot"};
  for (const char* b : bad) {
    c.type = Command::AUTO;
    TEST_ASSERT_FALSE_MESSAGE(parse_command(b, &c), b);
    TEST_ASSERT_EQUAL_INT_MESSAGE(Command::NONE, c.type, b);
  }
}

void test_state_json() {
  ApiState s;
  s.pose.on = true;
  s.pose.x = 12.34f;
  s.stop_key = kStationKey;
  s.rec_name = "run_034\".csv";  // must be escaped
  s.has_station = true;
  s.station_x = 5;
  s.speed_cms = NAN;  // not finite: null, never "nan"
  const std::string j = state_json(s);
  TEST_ASSERT_TRUE_MESSAGE(JsonCheck::valid(j), j.c_str());
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"kind\":\"station\""));
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"speed\":null"));
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "run_034\\\".csv"));
  TEST_ASSERT_NULL(strstr(j.c_str(), "nan"));
  s.stop_key = 3 * 4 + 1;
  TEST_ASSERT_NOT_NULL(strstr(state_json(s).c_str(), "\"kind\":\"trail\""));
  s.stop_key = 3 * 4;
  TEST_ASSERT_NOT_NULL(strstr(state_json(s).c_str(), "\"kind\":\"split\""));
}

void test_trains_json() {
  ApiState s;
  std::string j = state_json(s);
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"trains\":[]"));  // not a fleet: empty
  Fleet f;
  fill_trains(f, &s);
  s.trains[1].online = true;
  s.trains[1].hub = 3;
  s.trains[1].node_battery_mv = 3987;
  s.trains[1].speed_cms = NAN;
  j = state_json(s);
  TEST_ASSERT_TRUE_MESSAGE(JsonCheck::valid(j), j.c_str());
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"trains\":[{\"id\":\"A\",\"online\":false"));
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "{\"id\":\"B\",\"online\":true"));
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"hubNo\":3,\"batteryMv\":3987"));
  // what the old fields were is still there, in place
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"train\":{\"on\":"));
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"drive\":{\"enabled\""));
  TEST_ASSERT_NOT_NULL(strstr(j.c_str(), "\"device\":{\"recording\""));
}

void test_empty_pipeline() {
  Pipeline p;
  ApiState s;
  fill_state(p, &s);
  TEST_ASSERT_FALSE(s.pose.on);
  TEST_ASSERT_TRUE(JsonCheck::valid(state_json(s)));
  const std::string g = geometry_json(p);
  TEST_ASSERT_TRUE_MESSAGE(JsonCheck::valid(g), g.c_str());
  TEST_ASSERT_NOT_NULL(strstr(g.c_str(), "\"lines\":[]"));
}

// the saved layout with two switches wrongly learned 61 cm apart
void test_geometry_wrong_switches() {
  Pipeline p;
  TEST_ASSERT_TRUE(p.load_layout(read_file("layout_wrong_switches.txt")));
  const std::string g = geometry_json(p);
  TEST_ASSERT_TRUE_MESSAGE(JsonCheck::valid(g), g.c_str());
  const char* sw = strstr(g.c_str(), "\"switches\":[[");
  TEST_ASSERT_NOT_NULL(sw);
  float x0, y0, x1, y1;
  TEST_ASSERT_EQUAL_INT(4, sscanf(sw + 13, "%f,%f],[%f,%f]", &x0, &y0, &x1, &y1));
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 61.0f, std::hypot(x1 - x0, y1 - y0));
  // lines come from the graph; the first has 5 numbers
  TEST_ASSERT_NOT_NULL(strstr(g.c_str(), "\"lines\":[["));
}

// a replay through the saved layout: the train is placed and the JSON stays valid throughout
void test_replay_state_json() {
  Pipeline p;
  TEST_ASSERT_TRUE(p.load_layout(read_file("layout_wrong_switches.txt")));
  int n = 0, on = 0;
  uint32_t stamp0 = geometry_stamp(p);
  const bool ok = replay_csv_file(p, data_path("run_033.csv").c_str(),
                                  [&](const Pipeline& q, const Sample&) {
    if (++n % 400) return;
    ApiState s;
    fill_state(q, &s);
    on += s.pose.on;
    const std::string j = state_json(s);
    TEST_ASSERT_TRUE_MESSAGE(JsonCheck::valid(j), j.c_str());
  });
  TEST_ASSERT_TRUE(ok);
  TEST_ASSERT_GREATER_THAN(0, on);
  const std::string g = geometry_json(p);
  TEST_ASSERT_TRUE_MESSAGE(JsonCheck::valid(g), g.c_str());
  (void)stamp0;
}

// The web UI's tests compare the same replays (through the C ABI) against
// these golden files; the firmware's library has to agree with them too.
static std::string replay_summary(const char* layout) {
  Pipeline p;
  if (layout) TEST_ASSERT_TRUE(p.load_layout(read_file(layout)));
  std::vector<Segment> curves;
  uint32_t seen = p.segment_count();
  TEST_ASSERT_TRUE(replay_csv_file(p, data_path("run_033.csv").c_str(),
                                   [&](const Pipeline& q, const Sample&) { collect_curves(q, &seen, &curves); }));
  return run_summary(curves, p);
}

static std::string golden(const char* name) {
  std::string path = __FILE__;
  path = path.substr(0, path.find_last_of('/')) + "/../../../webui/tests/golden/" + name;
  return read_path(path);
}

void test_replay_matches_golden() {
  TEST_ASSERT_EQUAL_STRING(golden("run_033.txt").c_str(), replay_summary(nullptr).c_str());
  TEST_ASSERT_EQUAL_STRING(golden("run_033.on_wrong_switches.txt").c_str(),
                           replay_summary("layout_wrong_switches.txt").c_str());
}

void test_geometry_stamp() {
  Pipeline p;
  const uint32_t a = geometry_stamp(p);
  TEST_ASSERT_EQUAL_UINT32(a, geometry_stamp(p));
  TEST_ASSERT_TRUE(p.load_layout(read_file("layout_wrong_switches.txt")));
  const uint32_t b = geometry_stamp(p);
  TEST_ASSERT_NOT_EQUAL(a, b);
  p.set_frozen(true);
  TEST_ASSERT_NOT_EQUAL(b, geometry_stamp(p));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_cmd_parse);
  RUN_TEST(test_cmd_rejects);
  RUN_TEST(test_state_json);
  RUN_TEST(test_trains_json);
  RUN_TEST(test_empty_pipeline);
  RUN_TEST(test_geometry_wrong_switches);
  RUN_TEST(test_replay_state_json);
  RUN_TEST(test_geometry_stamp);
  RUN_TEST(test_replay_matches_golden);
  return UNITY_END();
}
