#include "web.h"

#include <M5Unified.h>
#include <SD.h>
#include <ESPmDNS.h>
#include <WebServer.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "api.h"
#include "sdlog.h"

#if __has_include("secrets.h")
#include "secrets.h"
#endif

namespace web {
namespace {

constexpr size_t kChunk = 4096;
constexpr uint32_t kBusyMs = 10000;

WebServer* g_srv = nullptr;
std::atomic<uint32_t> g_last_ms{0};
std::atomic<bool> g_in_request{false};

struct Lock {
  Lock() { sdlog::bus_lock(); }
  ~Lock() { sdlog::bus_unlock(); }
};

// Marks a request in progress for standby: activity for kBusyMs after it. Not for requests with
// "X-No-Wake" (the web UI's background recording sync, every 60 s): those kept the CoreS3 from
// ever sleeping until its battery was empty.
struct Busy {
  const bool wake;
  Busy() : wake(!g_srv->hasHeader("X-No-Wake")) {
    if (wake) {
      g_in_request = true;
      g_last_ms = millis();
    }
  }
  ~Busy() {
    if (!wake) return;
    g_last_ms = millis();
    g_in_request = false;
  }
};

// Only plain "run_NNN.csv" names: no paths, nothing outside the recordings.
bool valid_name(const String& n) {
  const char* s = n.c_str();
  if (strncmp(s, "run_", 4) != 0) return false;
  const char* p = s + 4;
  if (!isdigit(static_cast<unsigned char>(*p))) return false;
  while (isdigit(static_cast<unsigned char>(*p))) p++;
  return strcmp(p, ".csv") == 0 && n.length() < 20;
}

bool is_recording(const String& n) { return sdlog::recording() && n == sdlog::rec_name(); }

struct Entry { char name[20]; uint32_t size; };

// Newest last, like the REC screen.
int list(Entry* out, int max) {
  int n = 0;
  {
    Lock l;
    if (!sdlog::present()) return -1;
    File root = SD.open("/");
    if (!root) return -1;
    for (File f = root.openNextFile(); f; f = root.openNextFile()) {
      if (!f.isDirectory() && n < max && valid_name(f.name())) {
        snprintf(out[n].name, sizeof out[n].name, "%s", f.name());
        out[n].size = f.size();
        n++;
      }
      f.close();
    }
    root.close();
  }
  std::sort(out, out + n, [](const Entry& a, const Entry& b) {
    return atoi(a.name + 4) < atoi(b.name + 4);
  });
  return n;
}

void handle_index() {
  Busy b;
  static Entry e[128];
  const int n = list(e, 128);
  String h;
  h.reserve(4096);
  h += F("<!doctype html><meta charset=utf-8><meta name=viewport content='width=device-width'>"
         "<title>Recordings</title><style>body{font:15px system-ui;margin:16px;max-width:640px}"
         "td{padding:4px 10px}td.r{text-align:right}button{font:inherit}</style><h2>Recordings</h2>");
  if (n < 0) {
    h += F("<p>No SD card.</p>");
  } else {
    char line[200];
    const int64_t fr = sdlog::free_bytes();
    if (fr >= 0) { snprintf(line, sizeof line, "<p>%d files, %.1f MB free</p>", n, fr / 1048576.0); h += line; }
    h += F("<table>");
    for (int i = n - 1; i >= 0; i--) {
      const bool rec = is_recording(e[i].name);
      h += "<tr><td>";
      if (rec) {
        h += e[i].name; h += F(" (recording)");
      } else {
        h += "<a href='/"; h += e[i].name; h += "'>"; h += e[i].name; h += "</a>";
      }
      snprintf(line, sizeof line, "</td><td class=r>%.1f kB</td><td>", e[i].size / 1024.0);
      h += line;
      if (!rec) {
        h += F("<form method=post style=margin:0 onsubmit=\"return confirm('Delete ");
        h += e[i].name; h += F("?')\" action='/delete?f="); h += e[i].name;
        h += F("'><button>delete</button></form>");
      }
      h += F("</td></tr>");
    }
    h += F("</table>");
  }
  g_srv->send(200, "text/html", h);
}

void handle_list() {
  Busy b;
  static Entry e[128];
  const int n = list(e, 128);
  if (n < 0) { g_srv->send(503, "text/plain", "no SD card\n"); return; }
  String t;
  char line[40];
  for (int i = 0; i < n; i++) {
    if (is_recording(e[i].name)) continue;
    snprintf(line, sizeof line, "%s %lu\n", e[i].name, static_cast<unsigned long>(e[i].size));
    t += line;
  }
  g_srv->send(200, "text/plain", t);
}

void handle_file() {
  Busy b;
  String name = g_srv->uri().substring(1);
  if (!valid_name(name)) { g_srv->send(404, "text/plain", "not found\n"); return; }
  if (is_recording(name)) { g_srv->send(409, "text/plain", "still recording\n"); return; }
  File f;
  size_t size = 0;
  {
    Lock l;
    f = SD.open("/" + name, FILE_READ);
    if (f) size = f.size();
  }
  if (!f) { g_srv->send(404, "text/plain", "not found\n"); return; }
  g_srv->sendHeader("Content-Disposition", "attachment; filename=\"" + name + "\"");
  g_srv->setContentLength(size);
  g_srv->send(200, "text/csv", "");
  static char buf[kChunk];
  WiFiClient c = g_srv->client();
  size_t sent = 0;
  while (sent < size && c.connected()) {
    int got;
    { Lock l; got = f.read(reinterpret_cast<uint8_t*>(buf), kChunk); }
    if (got <= 0) break;
    if (c.write(reinterpret_cast<uint8_t*>(buf), got) != size_t(got)) break;
    sent += got;
    g_last_ms = millis();
  }
  { Lock l; f.close(); }
}

void handle_delete() {
  Busy b;
  const String name = g_srv->arg("f");
  if (!valid_name(name)) { g_srv->send(400, "text/plain", "bad name\n"); return; }
  if (is_recording(name)) { g_srv->send(409, "text/plain", "still recording\n"); return; }
  bool ok;
  { Lock l; ok = SD.remove("/" + name); }
  if (ok) sdlog::notify_list_changed();
  g_srv->sendHeader("Location", "/");
  g_srv->send(ok ? 303 : 404, "text/plain", ok ? "deleted\n" : "not found\n");
}

// The saved map (read-only), to look at it on a computer.
void handle_layout() {
  Busy b;
  std::string t;
  if (!sdlog::read_text("/layout.txt", &t)) { g_srv->send(404, "text/plain", "no layout\n"); return; }
  g_srv->send(200, "text/plain", t.c_str());
}

// --- the web UI's API (api.cpp): reads are open on the LAN, writes need the token ---

constexpr size_t kMaxBody = 65536;  // a saved layout is a few KB

void send_json(const std::string& j) {
  g_srv->sendHeader("Cache-Control", "no-store");
  g_srv->send(200, "application/json", j.c_str());
}

void handle_api_state() {
  Busy b;
  std::string j;
  if (!api::state(&j)) { g_srv->send(503, "text/plain", "starting\n"); return; }
  send_json(j);
}

void handle_api_geometry() {
  Busy b;
  std::string j;
  if (!api::geometry(&j)) { g_srv->send(503, "text/plain", "starting\n"); return; }
  send_json(j);
}

// 0: ok, else the HTTP status to answer.
int check_token() {
#ifdef API_TOKEN
  const String t = g_srv->header("X-Token");
  const char* want = API_TOKEN;
  const size_t n = strlen(want);
  unsigned diff = t.length() ^ n;  // compared without stopping at the first difference
  for (size_t i = 0; i < n; i++) diff |= unsigned(i < t.length() ? t[i] : 0) ^ unsigned(want[i]);
  return diff ? 401 : 0;
#else
  return 403;  // no API_TOKEN in secrets.h: writes are off
#endif
}

void queue_command(const std::string& line) {
  const int bad = check_token();
  if (bad) { g_srv->send(bad, "text/plain", bad == 401 ? "bad token\n" : "no token configured\n"); return; }
  auto* c = new tracking::Command();
  if (!tracking::parse_command(line, c)) {
    delete c;
    g_srv->send(400, "text/plain", "bad command\n");
    return;
  }
  if (!api::submit(c)) { g_srv->send(503, "text/plain", "busy\n"); return; }
  g_srv->send(202, "text/plain", "queued\n");
}

void handle_api_cmd() {
  Busy b;
  // curl -d defaults to a form content type, which WebServer parses into
  // arguments instead of "plain": send Content-Type: text/plain (or ?c=...)
  queue_command(g_srv->hasArg("plain") ? g_srv->arg("plain").c_str() : g_srv->arg("c").c_str());
}

void handle_layout_put() {
  Busy b;
  const String body = g_srv->arg("plain");
  if (body.length() > kMaxBody) { g_srv->send(413, "text/plain", "too large\n"); return; }
  queue_command(std::string("layout load ") + body.c_str());
}

void task(void*) {
  for (;;) {
    g_srv->handleClient();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

}  // namespace

void begin() {
  if (g_srv) return;
  g_srv = new WebServer(80);
  g_srv->on("/", HTTP_GET, handle_index);
  g_srv->on("/list.txt", HTTP_GET, handle_list);
  g_srv->on("/layout.txt", HTTP_GET, handle_layout);
  g_srv->on("/delete", HTTP_POST, handle_delete);
  g_srv->on("/api/state", HTTP_GET, handle_api_state);
  g_srv->on("/api/geometry", HTTP_GET, handle_api_geometry);
  g_srv->on("/api/cmd", HTTP_POST, handle_api_cmd);
  g_srv->on("/layout.txt", HTTP_PUT, handle_layout_put);
  const char* headers[] = {"X-Token", "X-No-Wake"};
  g_srv->collectHeaders(headers, 2);
  g_srv->onNotFound([] {
    if (g_srv->method() == HTTP_GET) handle_file();
    else g_srv->send(404, "text/plain", "not found\n");
  });
  g_srv->begin();
  MDNS.addService("http", "tcp", 80);  // the OTA's MDNS.begin() is already up
  xTaskCreatePinnedToCore(task, "web", 8192, nullptr, 1, nullptr, 0);
}

bool busy() { return g_in_request || (g_last_ms && millis() - g_last_ms < kBusyMs); }

}  // namespace web
