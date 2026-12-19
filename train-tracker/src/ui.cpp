#include "ui.h"

#include <M5Unified.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "api_json.h"
#include "app.h"
#include "drive.h"
#include "imu_task.h"
#include "net.h"
#include "nodes.h"
#include "power.h"
#include "rfid.h"
#include "sdlog.h"
#include "servo.h"
#include "standby.h"

using namespace tracking;

namespace ui {
namespace {

constexpr int W = 320, H = 240, NAV_Y = 206, NAV_H = H - NAV_Y;
constexpr uint32_t kFrameMs = 100;

constexpr uint16_t rgb(int r, int g, int b) {
  return uint16_t(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
constexpr uint16_t BLACK = 0, WHITE = 0xFFFF, GREY = rgb(130, 130, 130), DARK = rgb(40, 40, 40),
                   MID = rgb(70, 70, 70), RED = rgb(220, 50, 40), GREEN = rgb(40, 200, 80),
                   YELLOW = rgb(250, 210, 40), CYAN = rgb(60, 200, 230), ORANGE = rgb(250, 140, 30),
                   BLUE = rgb(50, 110, 230), DKRED = rgb(120, 30, 30),
                   MAGENTA = rgb(230, 80, 250);  // train B

constexpr int BANNER_X = 184;

struct R {
  int x, y, w, h;
  bool in(int px, int py) const { return px >= x && px < x + w && py >= y && py < y + h; }
};

enum Screen : uint8_t { S_LIVE, S_SEGS, S_LAP, S_MAP, S_AUTO, S_REC, S_TEST, S_INFO };
constexpr int kScreens = 8;
const char* const kNavLabel[kScreens] = {"LIVE", "SEGS", "LAP", "MAP", "AUTO", "REC", "TEST", "INFO"};

M5Canvas cv(&M5.Display);
bool g_ok = false;
Screen scr = S_LIVE;
uint32_t last_draw = 0;
int sel_file = -1;

// ---- text helpers ('~' in a string draws a degree sign; Font2 has no glyph for it) ----

int tw(const char* s) {
  int w = 0;
  char tmp[64];
  for (const char* p = s; *p;) {
    const char* q = strchr(p, '~');
    size_t len = q ? size_t(q - p) : strlen(p);
    if (len > 63) len = 63;
    memcpy(tmp, p, len);
    tmp[len] = 0;
    w += cv.textWidth(tmp);
    if (!q) break;
    w += 6;
    p = q + 1;
  }
  return w;
}

// align: 0 left, 1 centre, 2 right
void put(int x, int y, const char* s, uint16_t col, int align = 0) {
  if (align == 1) x -= tw(s) / 2;
  else if (align == 2) x -= tw(s);
  cv.setTextColor(col);
  const int fh = cv.fontHeight();
  const int r = fh >= 24 ? 3 : 2;
  char tmp[64];
  for (const char* p = s; *p;) {
    const char* q = strchr(p, '~');
    size_t len = q ? size_t(q - p) : strlen(p);
    if (len > 63) len = 63;
    memcpy(tmp, p, len);
    tmp[len] = 0;
    cv.setCursor(x, y);
    cv.print(tmp);
    x += cv.textWidth(tmp);
    if (!q) break;
    cv.drawCircle(x + r, y + r + 1, r, col);
    x += 2 * r + 2;
    p = q + 1;
  }
}

void small() { cv.setFont(&fonts::Font0); }
void normal() { cv.setFont(&fonts::Font2); }
void big() { cv.setFont(&fonts::Font4); }

void button(const R& r, const char* label, uint16_t fill, bool enabled = true,
            uint16_t txt = WHITE) {
  cv.fillRoundRect(r.x, r.y, r.w, r.h, 5, enabled ? fill : DARK);
  put(r.x + r.w / 2, r.y + (r.h - cv.fontHeight()) / 2, label, enabled ? txt : GREY, 1);
}

void fmt_bytes(char* out, size_t n, int64_t b) {
  if (b < 0) snprintf(out, n, "?");
  else if (b >= (1LL << 30)) snprintf(out, n, "%.1f GB", b / double(1LL << 30));
  else if (b >= (1 << 20)) snprintf(out, n, "%.1f MB", b / double(1 << 20));
  else snprintf(out, n, "%d KB", int(b >> 10));
}

// ---- shared pieces ----

// Right-hand replay banner; the one thing that must never be missed.
void replay_banner() {
  if (!g_replay.loaded) return;
  cv.fillRect(BANNER_X, 0, W - BANNER_X, 22, RED);
  normal();
  char s[40];
  if (g_replay.active) snprintf(s, sizeof s, "REPLAY %dx  %d%%", g_replay.speed, int(g_replay.progress * 100));
  else snprintf(s, sizeof s, "REPLAY END");
  put(W - 6, 3, s, WHITE, 2);
}

// Battery at the right end of the header (the replay banner takes its place).
void battery_badge() {
  if (!power::known()) return;
  const bool lo = power::low();
  const uint16_t col = power::charging() ? CYAN : (lo ? RED : (power::level() <= 30 ? YELLOW : GREEN));
  // icon: 22x11 body + tip, fill proportional to level
  const int bx = W - 30, by = 6;
  cv.drawRect(bx, by, 22, 11, col);
  cv.fillRect(bx + 22, by + 3, 2, 5, col);
  cv.fillRect(bx + 2, by + 2, 18 * power::level() / 100, 7, col);
  normal();
  char b[12];
  snprintf(b, sizeof b, "%s%d%%", power::charging() ? "+" : "", power::level());
  // blink when low so it is noticed from across the layout
  if (!lo || (millis() / 500) % 2) put(bx - 4, 3, b, col, 2);
}

void header(const char* title) {
  cv.fillRect(0, 0, W, 22, DARK);
  normal();
  put(6, 3, title, WHITE);
  if (g_replay.loaded) replay_banner();
  else battery_badge();
}

const char* radius_tag(Radius r, bool certain, char* buf, size_t n) {
  snprintf(buf, n, "%s%s", r == Radius::R40 ? "R40" : "R56", certain ? "" : "?");
  return buf;
}

// ---- Live ----

void draw_live() {
  cv.fillRect(0, 0, W, 22, DARK);
  const SegType st = g_pipe.seg.state();
  const uint16_t scol = st == SegType::STRAIGHT ? MID : (st == SegType::CURVE_L ? BLUE : ORANGE);
  cv.fillRect(0, 0, 36, 22, scol);
  big();
  // the 26 px font is taller than the bar, so nudge it up
  put(18, -2, st == SegType::STRAIGHT ? "S" : (st == SegType::CURVE_L ? "L" : "R"), WHITE, 1);
  normal();
  char b[48], tag[8];
  if (st == SegType::STRAIGHT) {
    put(44, 3, "straight", WHITE);
  } else {
    bool cert;
    const Radius r = g_pipe.live_radius(&cert);
    char cm[12] = "";
    if (g_pipe.radius.live_valid()) snprintf(cm, sizeof cm, " %.0fcm", g_pipe.radius.live_cm());
    snprintf(b, sizeof b, "%s%s  %.0f~  %.1fs", radius_tag(r, cert, tag, sizeof tag), cm,
             std::fabs(g_pipe.seg.live_angle_deg()), g_pipe.seg.live_duration_s());
    put(44, 3, b, YELLOW);
  }
  if (g_replay.loaded) replay_banner();
  else battery_badge();

  // --- yaw-rate graph, 10 s ---
  const int gx = 0, gy = 24, gw = 220, gh = 110, cy = gy + gh / 2;
  cv.drawRect(gx, gy, gw, gh, MID);
  const int n = g_pipe.hist_size();
  float mx = 0;
  for (int i = 0; i < n; i++) mx = std::fmax(mx, std::fabs(g_pipe.hist_at(i)));
  const float steps[] = {40, 60, 80, 100, 150, 250};
  float ymax = steps[5];
  for (float s : steps)
    if (mx * 1.1f <= s) { ymax = s; break; }
  const float en = g_settings.enter_dps, ex = g_settings.exit_dps;
  const float sc = (gh / 2 - 3) / ymax;
  cv.drawFastHLine(gx + 1, cy, gw - 2, MID);
  for (int x = gx + 1; x < gx + gw - 1; x += 6) {  // dashed thresholds
    cv.drawFastHLine(x, cy - int(en * sc), 3, RED);
    cv.drawFastHLine(x, cy + int(en * sc), 3, RED);
    cv.drawFastHLine(x, cy - int(ex * sc), 2, DKRED);
    cv.drawFastHLine(x, cy + int(ex * sc), 2, DKRED);
  }
  const float step = float(gw - 3) / (Pipeline::kHistN - 1);
  int px = 0, py = 0;
  for (int i = 0; i < n; i++) {
    const int x = gx + gw - 2 - int((n - 1 - i) * step);
    int y = cy - int(g_pipe.hist_at(i) * sc);
    y = y < gy + 1 ? gy + 1 : (y > gy + gh - 2 ? gy + gh - 2 : y);
    if (i) cv.drawLine(px, py, x, y, CYAN);
    px = x;
    py = y;
  }
  small();
  snprintf(b, sizeof b, "+-%.0f dps", ymax);
  put(gx + 3, gy + 3, b, GREY);
  put(gx + gw - 3, gy + gh - 11, "10 s", GREY, 2);
  normal();

  // --- compass ---
  const int ccx = 272, ccy = 66, cr = 38;
  cv.drawCircle(ccx, ccy, cr, GREY);
  small();
  put(ccx, ccy - cr - 10, "N", GREY, 1);
  normal();
  const float hd = g_pipe.yaw.heading_deg();
  // left turns are positive, so the needle swings counter-clockwise
  const float a = -hd * float(M_PI) / 180.0f;
  const int tx = ccx + int(std::sin(a) * (cr - 4)), ty = ccy - int(std::cos(a) * (cr - 4));
  cv.drawLine(ccx, ccy, tx, ty, RED);
  cv.drawLine(ccx + 1, ccy, tx + 1, ty, RED);
  cv.drawLine(ccx, ccy, ccx - (tx - ccx) / 3, ccy - (ty - ccy) / 3, WHITE);
  cv.fillCircle(ccx, ccy, 3, WHITE);
  snprintf(b, sizeof b, "%+.1f~", hd);
  big();
  put(ccx, 108, b, WHITE, 1);
  normal();
  float wrapped = std::fmod(hd, 360.0f);
  if (wrapped < 0) wrapped += 360.0f;
  snprintf(b, sizeof b, "%.0f~ of 360", wrapped);
  put(ccx, 136, b, GREY, 1);

  // --- sideways accel (what the radius is computed from) vs what R40/R56
  // would give at the current turn rate: a = omega^2 * R ---
  {
    const auto& re = g_pipe.radius;
    const float w = g_pipe.yaw.yaw_rate_dps() * float(M_PI) / 180.0f;
    const float g40 = w * w * 0.32f / 9.80665f, g56 = w * w * 0.448f / 9.80665f;
    small();
    snprintf(b, sizeof b, re.axis_known() ? "side %+.3fg" : "side %.3fg", re.side_g());
    put(316, 148, b, re.axis_known() ? CYAN : WHITE, 2);
    snprintf(b, sizeof b, "base %.3fg", re.baseline_g());
    put(316, 161, b, GREY, 2);
    snprintf(b, sizeof b, "R40 %.3fg", g40);
    put(316, 174, b, GREY, 2);
    snprintf(b, sizeof b, "R56 %.3fg", g56);
    put(316, 187, b, GREY, 2);
    normal();
  }

  // --- status lines ---
  snprintf(b, sizeof b, "rate %+6.1f~/s", g_pipe.yaw.yaw_rate_dps());
  put(6, 140, b, WHITE);
  if (!g_pipe.yaw.calibrated()) {
    put(6, 158, "CALIBRATING - hold still", YELLOW);
    cv.drawRect(6, 178, 150, 8, YELLOW);
    cv.fillRect(6, 178, int(150 * g_pipe.yaw.calib_progress()), 8, YELLOW);
  } else {
    const char ax = "XYZ"[g_pipe.yaw.axis()];
    snprintf(b, sizeof b, "%s  bias %+.2f~/s  yaw %c%c",
             g_pipe.yaw.stationary() ? "STATIONARY" : "moving",
             g_pipe.yaw.bias_dps(), g_pipe.yaw.axis_sign() > 0 ? '+' : '-', ax);
    put(6, 158, b, g_pipe.yaw.stationary() ? GREEN : GREY);
  }
  snprintf(b, sizeof b, "segs %u   %u Hz   lost %u", unsigned(g_pipe.segment_count()),
           unsigned(imu::rate_hz()), unsigned(imu::dropped()));
  put(6, 176, b, GREY);
  if (g_pipe.laps.lap_count() > 0 && g_pipe.laps.has_last()) {
    snprintf(b, sizeof b, "lap %d  err %.1f~  kinks %d", g_pipe.laps.last().index,
             g_pipe.laps.last().heading_error_deg, g_pipe.laps.last().kinks);
    put(6, 190, b, GREY);
  }
}

// ---- Segments ----

void draw_segs() {
  char b[48];
  snprintf(b, sizeof b, "SEGMENTS  (%u)", unsigned(g_pipe.segment_count()));
  header(b);
  normal();
  const auto& v = g_pipe.segments();
  if (v.empty()) put(W / 2, 90, "no segments yet", GREY, 1);
  int y = 24;
  for (auto it = v.rbegin(); it != v.rend() && y + 18 <= NAV_Y; ++it, y += 18) {
    const Segment& s = *it;
    const bool st = s.type == SegType::STRAIGHT;
    const uint16_t c = st ? GREY : (s.type == SegType::CURVE_L ? CYAN : ORANGE);
    put(6, y, st ? "S" : (s.type == SegType::CURVE_L ? "L" : "R"), c);
    if (st) {
      snprintf(b, sizeof b, "%.1fs", s.duration_s);
      put(30, y, b, c);
      continue;
    }
    snprintf(b, sizeof b, "%.1f~", std::fabs(s.angle_rounded));
    put(30, y, b, WHITE);
    char tag[8];
    put(96, y, radius_tag(s.radius, s.radius_certain, tag, sizeof tag), s.radius_certain ? YELLOW : GREY);
    snprintf(b, sizeof b, "%.1fs", s.duration_s);
    put(140, y, b, c);
    snprintf(b, sizeof b, "%.0f~/s", s.mean_rate);
    put(178, y, b, GREY);
    // accel radius, pooled over similar curves (what decided the tag);
    // grey = this curve was too slow to trust, its own raw value
    snprintf(b, sizeof b, "%.0fcm", s.radius_cm_valid ? s.radius_cm_mean : s.radius_cm);
    put(258, y, b, s.radius_cm_valid ? WHITE : MID, 2);
    if (s.kink) {
      cv.fillRoundRect(266, y, 50, 16, 3, YELLOW);
      put(291, y, "KINK", BLACK, 1);
    }
  }
}

// ---- Lap ----

constexpr R LAP_MARK{4, 170, 112, 32}, LAP_MODE{196, 0, 124, 22}, EXP_MINUS{176, 170, 34, 32},
    EXP_PLUS{282, 170, 34, 32};

// Last `max` characters of a sequence, so the newest pieces stay visible.
void put_seq(int y, const std::string& s, uint16_t col) {
  constexpr size_t kLine = 36;
  std::string t = s.size() > 2 * kLine ? ".." + s.substr(s.size() - (2 * kLine - 2)) : s;
  // wrap at a space near kLine
  size_t cut = t.size();
  if (t.size() > kLine) {
    cut = t.rfind(' ', kLine);
    if (cut == std::string::npos) cut = kLine;
  }
  put(6, y, t.substr(0, cut).c_str(), col);
  if (cut < t.size()) put(6, y + 16, t.substr(cut + (t[cut] == ' ')).c_str(), col);
}

void draw_lap() {
  const LapStats& L = g_pipe.laps;
  cv.fillRect(0, 0, W, 22, DARK);
  normal();
  char b[64];
  snprintf(b, sizeof b, "LAP %d", L.lap_count() + 1);
  put(6, 3, b, WHITE);
  if (g_replay.loaded) {
    cv.fillRect(60, 0, 130, 22, RED);
    put(125, 3, g_replay.active ? "REPLAY" : "REPLAY END", WHITE, 1);
  }
  button(LAP_MODE, L.mode() == LapStats::Mode::MANUAL ? "MODE: manual" : "MODE: auto 360~", MID);

  const LapFinder& F = g_pipe.lapfind;
  if (F.found()) {
    // the lap found in the curve sequence, and the gyro correction learned from it
    std::string t = F.sequence();
    if (t.size() > 22) t = t.substr(0, 20) + "..";
    snprintf(b, sizeof b, "x%d gyro%+.1f%% %s", F.repeats(), (g_pipe.yaw.scale() - 1) * 100,
             t.c_str());
    put(6, 26, b, CYAN);
  } else {
    put(6, 26, L.mode() == LapStats::Mode::MANUAL ? "now (tap LAP MARK at reference):"
                                                    : "now (new lap each 360~ of heading):", GREY);
  }
  put_seq(42, L.current_sequence().empty() ? "-" : L.current_sequence(), WHITE);

  if (L.has_last()) {
    const LapResult& r = L.last();
    snprintf(b, sizeof b, "last #%d  err %.1f~  kinks %d/%d  %.0fs", r.index, r.heading_error_deg,
             r.kinks, L.expected_kinks(), r.duration_s);
    put(6, 78, b, r.heading_error_deg < 10 && r.kinks >= L.expected_kinks() ? GREEN : ORANGE);
    put_seq(94, r.sequence, GREY);
  } else {
    put(6, 78, "no lap closed yet", GREY);
  }

  big();
  const float kr = L.kink_rate_pct();
  if (kr >= 0) snprintf(b, sizeof b, "Kinks %.0f%%", kr);
  else snprintf(b, sizeof b, "Kinks: set expected");
  put(6, 118, b, kr >= 95 ? GREEN : (kr < 0 ? GREY : ORANGE));
  if (kr >= 0) {
    normal();
    snprintf(b, sizeof b, "%d of %d", L.total_kinks_detected(), L.total_kinks_expected());
    put(170, 124, b, GREY);
    big();
  }
  snprintf(b, sizeof b, "Hdg err %.1f~/lap", L.mean_heading_error_deg());
  put(6, 142, b, L.lap_count() == 0 ? GREY : (L.mean_heading_error_deg() < 10 ? GREEN : ORANGE));
  // The go / no-go verdict from the plan: kink >95 %, heading error <10 deg per lap.
  const bool have = L.lap_count() > 0 && kr >= 0;
  const bool go = have && kr > 95.0f && L.mean_heading_error_deg() < 10.0f;
  const R v{262, 116, 54, 48};
  cv.fillRoundRect(v.x, v.y, v.w, v.h, 6, !have ? DARK : (go ? GREEN : RED));
  normal();
  put(v.x + v.w / 2, v.y + 16, !have ? "--" : (go ? "GO" : "NO GO"), WHITE, 1);

  button(LAP_MARK, "LAP MARK", L.mode() == LapStats::Mode::MANUAL ? BLUE : MID);
  put(122, 170 + 8, "expect", GREY);
  put(122, 170 + 8 + 14, "kinks", GREY);
  button(EXP_MINUS, "-", MID);
  button(EXP_PLUS, "+", MID);
  big();
  snprintf(b, sizeof b, "%d", L.expected_kinks());
  put(246, 170 + 3, b, WHITE, 1);
  normal();
}

// ---- Map ----

constexpr R FREEZE_BTN{W - 70, 44, 66, 22}, CLEAR_BTN{W - 70, 70, 66, 22};
// CLEAR asks once: a second tap within this deletes the map
constexpr uint32_t kClearConfirmMs = 3000;
uint32_t g_clear_ms = 0;
// the map's screen transform at the last draw (a long press sets the station)
float g_map_ox = 0, g_map_oy = 0, g_map_k = 0;
bool g_map_ok = false;
int g_map_y0 = 0, g_map_y1 = 0;
// driving through the knob controller (src/drive): a strip above the footer
constexpr int DRV_Y = NAV_Y - 46;
constexpr R DRV_HUB{4, DRV_Y, 36, 22}, DRV_MINUS{44, DRV_Y, 34, 22}, DRV_STOP{82, DRV_Y, 48, 22},
    DRV_PLUS{134, DRV_Y, 34, 22}, DRV_AUTO{172, DRV_Y, 50, 22};

int g_sel = 0;  // the train the strip and the AUTO screen are for (chosen on AUTO)

void draw_drive() {
  char b[40];
  normal();
  snprintf(b, sizeof b, "%c:%d", "AB"[g_sel], g_settings.hub(g_sel));
  button(DRV_HUB, b, g_sel ? MAGENTA : DKRED);
  const bool live = drive::hub_ok(g_sel);
  button(DRV_MINUS, "-", MID, live);
  button(DRV_STOP, "STOP", RED, live);
  button(DRV_PLUS, "+", MID, live);
  // stopped in AUTO: the same button drives on
  button(DRV_AUTO, drive::is_auto(g_sel) && drive::held(g_sel) ? "GO" : "AUTO",
         drive::is_auto(g_sel) ? (drive::held(g_sel) ? GREEN : BLUE) : MID, live);
  const auto& h = drive::hub(g_sel);
  const int x = DRV_AUTO.x + DRV_AUTO.w + 6, y = DRV_Y + 3;
  if (drive::knob_took_over(g_sel)) {
    put(x, y, "KNOB", ORANGE);
  } else if (!drive::linked()) {
    put(x, y, "no controller", GREY);
  } else if (g_sel && g_settings.hub(0) == g_settings.hub(1)) {
    put(x, y, "A's hub", GREY);
  } else if (!h.connected) {
    snprintf(b, sizeof b, "hub %d off", g_settings.hub(g_sel));
    put(x, y, b, GREY);
  } else if (drive::program(g_sel)) {
    const auto& st = drive::stops(g_sel).stop();
    switch (st.state()) {
      case StationStop::CRUISE: snprintf(b, sizeof b, "run %d>%d%%", g_settings.cruise_of(g_sel), h.effective); break;
      case StationStop::APPROACH:
      case StationStop::STOPPING: snprintf(b, sizeof b, "stopping %d%%", h.effective); break;
      case StationStop::WAIT:
        if (drive::stops(g_sel).key() == kGateKey) snprintf(b, sizeof b, "HOLD");
        else snprintf(b, sizeof b, "WAIT %ds", int(st.wait_left_s() + 0.5f));
        break;
    }
    put(x, y, b, st.state() == StationStop::WAIT ? GREEN : CYAN);
  } else {
    if (drive::is_auto(g_sel)) snprintf(b, sizeof b, "%d>%d%%", drive::target(g_sel), h.effective);
    else snprintf(b, sizeof b, "knob %d%%", h.effective);
    put(x, y, b, drive::is_auto(g_sel) ? CYAN : WHITE);
  }
  if (drive::hub_ok(g_sel) && h.battery_mv) {
    snprintf(b, sizeof b, "%.1fV", h.battery_mv / 1000.0f);
    put(W - 4, y, b, GREY, 2);
  }
}

// Something learned to show (and to CLEAR).
bool map_shown() { return g_pipe.map.valid() || g_pipe.layout.placed_count() > 0; }

uint16_t pair_color() {
  return drive::pair().state() == coord::RunTrains::State::FAULT ? ORANGE : CYAN;
}

void draw_map() {
  const TrackMap& M = g_pipe.map;
  const LapFinder& F = g_pipe.lapfind;
  char b[64];
  if (!map_shown()) {
    header("MAP");
    put(W / 2, 80, "no lap yet", GREY, 1);
    put(W / 2, 100, "drive the same lap twice", GREY, 1);
    if (drive::enabled()) draw_drive();
    return;
  }
  // The train: on the route the recent curves place it on (works right after
  // a switch is thrown), else on the repeating lap.
  const int loc = g_pipe.located_route();
  const bool on_graph = g_pipe.gloc.sure();
  const NewTrack& N = g_pipe.fresh;
  if (g_pipe.frozen() && g_pipe.from_photo())  // not driven on yet
    snprintf(b, sizeof b, on_graph ? "MAP  from photo, on track" : "MAP  from photo, finding...");
  else if (g_pipe.frozen())
    snprintf(b, sizeof b, on_graph ? "MAP  frozen, on track" : "MAP  frozen, finding...");
  else if (g_pipe.layout_mismatch()) snprintf(b, sizeof b, "MAP  layout changed? RESET");
  else if (g_pipe.layout_full()) snprintf(b, sizeof b, "MAP  layout full");
  else if (N.off()) snprintf(b, sizeof b, "MAP  new track");
  else if (F.found()) snprintf(b, sizeof b, "MAP  x%d", F.repeats());
  else if (on_graph) snprintf(b, sizeof b, "MAP  on track");
  else if (loc >= 0) snprintf(b, sizeof b, "MAP  on route");
  else if (g_pipe.layout_loaded()) snprintf(b, sizeof b, "MAP  finding...");
  else snprintf(b, sizeof b, "MAP  off lap");
  header(b);

  // What to draw: every placed route of the combined layout when the lap
  // being driven is one of them (and there is more than one), else this lap.
  const TrackLayout& L = g_pipe.layout;
  const int cur = loc >= 0 ? loc : L.find(M);
  // the layout (graph) when there is more than one route or a switch
  // track driven off the graph so far (new_cm), drawn on the layout too
  bool trails = false;
  for (const auto& t : N.trails()) trails |= t.new_cm >= 60.0f || t.closed;
  // a saved layout (or new track beside it): always the whole layout
  const bool combined = ((trails || g_pipe.layout_loaded() || g_pipe.frozen() || !M.valid() ||
                          (nodes::online() && L.placed_count() > 0)) &&
                         L.placed_count() > 0) ||
                        (cur >= 0 && L.routes()[cur].placed &&
                         (L.placed_count() > 1 || !L.graph().switches().empty()));
  // drawn alone: the located route's map, else this lap's
  const TrackMap& alone = loc >= 0 ? L.routes()[loc].map : M;
  // point of element i of a route's map (or this lap's, r < 0), display frame
  auto pt = [&](int r, const TrackMap& m, int i, float t, float* x, float* y, float* h) {
    float mx, my, mh;
    m.point_at(i, t, &mx, &my, &mh);
    if (r >= 0) L.to_display(r, mx, my, mh, x, y, h);
    else *x = mx, *y = my, *h = mh;
  };
  float bx0 = combined ? L.min_x() : alone.min_x(), bx1 = combined ? L.max_x() : alone.max_x();
  float by0 = combined ? L.min_y() : alone.min_y(), by1 = combined ? L.max_y() : alone.max_y();
  if (combined && trails)
    for (const auto& t : N.trails())
      for (const auto& q : t.pts) {
        if (q.known) continue;
        float dx, dy, dh;
        L.layout_to_display(q.x, q.y, q.h, &dx, &dy, &dh);
        bx0 = std::min(bx0, dx), bx1 = std::max(bx1, dx);
        by0 = std::min(by0, dy), by1 = std::max(by1, dy);
      }

  // fit into the area between header and footer, same scale both ways
  const int X0 = 8, Y0 = 44, X1 = W - 8, Y1 = drive::enabled() ? DRV_Y - 4 : NAV_Y - 22;
  const float w = std::max(1.0f, bx1 - bx0);
  const float h = std::max(1.0f, by1 - by0);
  const float k = std::min((X1 - X0) / w, (Y1 - Y0) / h);
  const float ox = X0 + ((X1 - X0) - w * k) / 2 - bx0 * k;
  const float oy = Y0 + ((Y1 - Y0) - h * k) / 2 + by1 * k;  // y up -> screen down
  auto sx = [&](float x) { return int(std::lround(ox + x * k)); };
  auto sy = [&](float y) { return int(std::lround(oy - y * k)); };
  g_map_ok = combined;
  g_map_ox = ox;
  g_map_oy = oy;
  g_map_k = k;
  g_map_y0 = Y0;
  g_map_y1 = Y1;

  auto draw_route = [&](int r, const TrackMap& m) {
    const auto& E = m.elems();
    for (int i = 0; i < int(E.size()); i++) {
      const TrackMap::Elem& e = E[i];
      if (e.len_cm <= 0) continue;
      const uint16_t col = !e.curve ? WHITE : (e.sw || e.pair ? YELLOW : (e.wide ? ORANGE : CYAN));
      const int n = e.curve ? e.pieces * 4 : e.pieces;  // also marks the piece joints
      float px, py, ph;
      pt(r, m, i, 0, &px, &py, &ph);
      for (int q = 1; q <= n; q++) {
        float qx, qy, qh;
        pt(r, m, i, float(q) / n, &qx, &qy, &qh);
        cv.drawWideLine(sx(px), sy(py), sx(qx), sy(qy), 2, col);
        px = qx;
        py = qy;
      }
      // joints between pieces: a dark dot every piece
      const int pieces = std::max(1, e.pieces);
      for (int q = 0; q < pieces; q++) {
        pt(r, m, i, float(q) / pieces, &px, &py, &ph);
        cv.fillCircle(sx(px), sy(py), 1, DARK);
      }
    }
  };
  if (combined) {
    // the track graph: each piece once, switches with both their routes,
    // stubs (grey) for switch exits never driven; the merged routes if no
    // graph could be built
    static const uint16_t kKind[] = {WHITE, CYAN, ORANGE, YELLOW, GREY};
    const auto& lines = L.graph_lines().empty() ? L.merged() : L.graph_lines();
    for (const auto& l : lines)
      cv.drawWideLine(sx(l.x0), sy(l.y0), sx(l.x1), sy(l.y1), 2, kKind[l.kind]);
    for (const auto& w : L.graph().switches()) {  // a dot on each switch's points end
      float dx, dy, dh;
      L.layout_to_display(w.x, w.y, 0, &dx, &dy, &dh);
      const int who = drive::pair().switch_holder(int(&w - L.graph().switches().data()));
      if (who >= 0) cv.fillCircle(sx(dx), sy(dy), 6, who ? MAGENTA : RED);  // the crossing is taken
      cv.fillCircle(sx(dx), sy(dy), 3, YELLOW);
    }
    // new track, not in the graph yet: thin, as driven (dead reckoning)
    for (const auto& t : N.trails()) {
      if (t.new_cm < 60.0f && !t.closed) continue;
      for (size_t i = 1; i < t.pts.size(); i++) {
        const auto& a = t.pts[i - 1];
        const auto& c = t.pts[i];
        if (a.known && c.known) continue;
        float ax, ay, cx, cy, dh;
        L.layout_to_display(a.x, a.y, a.h, &ax, &ay, &dh);
        L.layout_to_display(c.x, c.y, c.h, &cx, &cy, &dh);
        cv.drawLine(sx(ax), sy(ay), sx(cx), sy(cy), kKind[c.kind]);
      }
      if (t.closed && t.pts.size() > 1) {  // its loop closed
        float ax, ay, cx, cy, dh;
        const auto& a = t.pts.back();
        const auto& c = t.pts[t.loop_from];
        L.layout_to_display(a.x, a.y, a.h, &ax, &ay, &dh);
        L.layout_to_display(c.x, c.y, c.h, &cx, &cy, &dh);
        cv.drawLine(sx(ax), sy(ay), sx(cx), sy(cy), kKind[c.kind]);
      }
    }
  } else {
    draw_route(-1, alone);
  }

  // The train: on the track graph when that is sure (any switch setting),
  // else on the route its recent curves match, else on the repeating lap.
  float tx, ty, th;
  bool on;
  bool unsure = false;
  if (combined && g_pipe.frozen() && g_pipe.gloc.best(&tx, &ty, &th)) {
    // frozen: the train is on this track, at the locator's best place
    L.layout_to_display(tx, ty, th, &tx, &ty, &th);
    on = true;
    unsure = !on_graph;
  } else if (combined && N.off() && N.pose(&tx, &ty, &th)) {  // on new track
    L.layout_to_display(tx, ty, th, &tx, &ty, &th);
    on = true;
  } else if (combined && on_graph && g_pipe.gloc.best(&tx, &ty, &th)) {
    L.layout_to_display(tx, ty, th, &tx, &ty, &th);
    on = true;
  } else if (combined && N.state() == NewTrack::KNOWN && N.pose(&tx, &ty, &th)) {
    L.layout_to_display(tx, ty, th, &tx, &ty, &th);  // the locator unsure: kept on track
    on = true;
  } else {
    on = loc >= 0 ? g_pipe.train_on_route(&tx, &ty, &th)
                  : F.found() && g_pipe.train_on_map(&tx, &ty, &th);
    if (on && combined) {
      if (cur >= 0 && L.routes()[cur].placed) L.to_display(cur, tx, ty, th, &tx, &ty, &th);
      else on = false;  // a route not placed in the layout drawn
    }
  }
  // the station: a green square (long press on the frozen map sets / clears it)
  if (combined && g_pipe.has_station()) {
    float dx, dy, dh;
    L.layout_to_display(g_pipe.station_x(), g_pipe.station_y(), 0, &dx, &dy, &dh);
    cv.fillRect(sx(dx) - 5, sy(dy) - 5, 10, 10, GREEN);
    cv.drawRect(sx(dx) - 5, sy(dy) - 5, 10, 10, BLACK);
  }
  if (on) {
    const float r = th * 3.14159265f / 180.0f;
    const int x = sx(tx), y = sy(ty);
    cv.drawWideLine(x, y, x + int(std::cos(r) * 14), y - int(std::sin(r) * 14), 2, RED);
    if (unsure) {  // still finding: a ring
      cv.drawCircle(x, y, 6, RED);
      cv.drawCircle(x, y, 5, RED);
    } else {
      cv.fillCircle(x, y, 6, RED);
    }
  }

  // train B (the node's pipeline), on the same layout: a magenta marker with a "B"; hollow
  // while its locator is unsure. Only drawn on the combined layout, whose frame both share.
  const bool b_online = nodes::online();
  if (combined && b_online) {
    const TrainPose pb = train_pose(g_fleet.train(1));
    if (pb.on) {
      const float r = pb.hdg * 3.14159265f / 180.0f;
      const int x = sx(pb.x), y = sy(pb.y);
      cv.drawWideLine(x, y, x + int(std::cos(r) * 14), y - int(std::sin(r) * 14), 2, MAGENTA);
      if (pb.unsure || !g_fleet.train(1).gloc.sure()) {
        cv.drawCircle(x, y, 6, MAGENTA);
        cv.drawCircle(x, y, 5, MAGENTA);
      } else {
        cv.fillCircle(x, y, 6, MAGENTA);
      }
      normal();
      put(x + 8, y - 16, "B", MAGENTA);
    }
  }

  // legend: a row under the header
  normal();
  {
    struct Key { uint16_t col; const char* name; };
    static const Key keys[] = {{WHITE, "straight"}, {CYAN, "R40"}, {ORANGE, "R56"},
                               {YELLOW, "switch"}, {RED, "A"}, {MAGENTA, "B"}};
    const int ly = 25, my = ly + cv.fontHeight() / 2;
    int x = 6;
    for (const Key& key : keys) {
      const bool off = key.col == MAGENTA && !b_online;  // B's node is not sending
      const uint16_t col = off ? GREY : key.col;
      if (key.col == RED || key.col == MAGENTA) cv.fillCircle(x + 4, my, 4, col);
      else cv.drawWideLine(x, my, x + 10, my, 2, col);
      x += 14;
      put(x, ly, off ? "B off" : key.name, col);
      x += tw(off ? "B off" : key.name) + 10;
    }
  }
  if (L.placed_count() > 0)
    button(FREEZE_BTN, g_pipe.frozen() ? "FROZEN" : "FREEZE", g_pipe.frozen() ? BLUE : MID);
  {
    const bool ask = g_clear_ms && millis() - g_clear_ms < kClearConfirmMs;
    button(CLEAR_BTN, ask ? "SURE?" : "CLEAR", ask ? RED : DKRED);
  }
  if (drive::pair_active()) snprintf(b, sizeof b, "%s", drive::pair_text().c_str());
  else if (combined)
    snprintf(b, sizeof b, "%.2f x %.2f m  %d routes  lap %.1f m  gap %.0fcm", w / 100, h / 100,
             L.placed_count(), alone.length_cm() / 100, alone.closure_cm());
  else
    snprintf(b, sizeof b, "%.2f x %.2f m  lap %.1f m  str %d  gap %.0fcm",
             alone.width_cm() / 100, alone.height_cm() / 100, alone.length_cm() / 100,
             alone.straight_pieces(), alone.closure_cm());
  put(6, NAV_Y - 18, b, drive::pair_active() ? pair_color() : GREY);
  if (drive::enabled()) draw_drive();
}

// ---- Info: CPU per train, train B's link ----

constexpr R IN_HM{200, 150, 30, 22}, IN_HP{282, 150, 30, 22};

void draw_info() {
  header("INFO  trains");
  normal();
  char b[72];
  int y = 26;
  // Phase 0 of MULTI_TRAIN_PLAN: how long Pipeline::feed() takes per sample, so the CPU
  // budget for more trains is measured, not guessed (the main loop has 5 ms per sample at 200 Hz)
  put(6, y, "feed() per sample   mean / max us   load", GREY);
  y += 18;
  for (int i = 0; i < 2; i++) {
    const FeedStats& f = app_feed_stats(i);
    const float load = f.mean() * float(f.calls()) / 10000.0f;  // % of one core
    snprintf(b, sizeof b, "%c  %4.0f / %4u  (peak %u)   %.1f%%  %u Hz", "AB"[i], f.mean(),
             unsigned(f.max()), unsigned(f.peak()), load, unsigned(f.calls()));
    put(6, y, b, i == 0 ? RED : MAGENTA);
    y += 16;
  }
  y += 6;
  const nodes::Info n = nodes::info();
  snprintf(b, sizeof b, "train B node: %s", n.online ? "ONLINE" : (n.seen ? "OFFLINE" : "not seen"));
  put(6, y, b, n.online ? GREEN : (n.seen ? ORANGE : GREY));
  y += 18;
  if (n.seen) {
    snprintf(b, sizeof b, "%02x:%02x:%02x:%02x:%02x:%02x  %u pkt/s", n.mac[0], n.mac[1], n.mac[2],
             n.mac[3], n.mac[4], n.mac[5], unsigned(n.pps));
    put(6, y, b, WHITE);
    y += 16;
    snprintf(b, sizeof b, "lost %u  recovered %u  dup %u  restarts %u", unsigned(n.lost),
             unsigned(n.recovered), unsigned(n.duplicates), unsigned(n.resyncs));
    put(6, y, b, n.lost ? YELLOW : GREY);
    y += 16;
  }
  if (n.status) {
    snprintf(b, sizeof b, "node %.2f V%s  %u Hz  drop %u  ovf %u", n.battery_mv / 1000.0f,
             n.charging ? " chg" : "", unsigned(n.rate_hz), unsigned(n.node_dropped),
             unsigned(n.node_overflow));
    put(6, y, b, n.battery_mv && n.battery_mv < 3500 ? RED : GREY);
  }
  put(6, 154, "train B hub", GREY);
  button(IN_HM, "-", MID);
  snprintf(b, sizeof b, "H%d", g_settings.drive_hub_b);
  put(256, 154, b, WHITE, 1);
  button(IN_HP, "+", MID);
}

void info_touch(int x, int y) {
  int d = IN_HM.in(x, y) ? -1 : IN_HP.in(x, y) ? 1 : 0;
  if (!d) return;
  drive::set_auto(false, 1);  // the other train is the knob's again
  g_settings.drive_hub_b = (g_settings.drive_hub_b - 1 + d + trainlink::kMaxHubs) % trainlink::kMaxHubs + 1;
  app_settings_changed();
}

// ---- Rec / Replay ----

// ---- AUTO: the stop program (stops at the station, before switches) ----

void drive_touch(int x, int y);  // the drive strip, shared with MAP

constexpr R AU_STN{4, 24, 100, 22}, AU_SPLIT{110, 24, 100, 22}, AU_TRAIL{216, 24, 100, 22};
constexpr R AU_CM{46, 50, 30, 22}, AU_CP{122, 50, 30, 22}, AU_GM{206, 50, 30, 22},
    AU_GP{282, 50, 30, 22};
constexpr R AU_WSM{46, 74, 30, 22}, AU_WSP{122, 74, 30, 22}, AU_WTM{206, 74, 30, 22},
    AU_WTP{282, 74, 30, 22};
// the hub's motor min/max power (kept by the knob controller)
constexpr R AU_LM{46, 98, 30, 22}, AU_LP{122, 98, 30, 22}, AU_HM{206, 98, 30, 22},
    AU_HP{282, 98, 30, 22};
// the speed model: calibrate, forget (twice, like CLEAR)
constexpr R AU_CAL{W - 112, 140, 54, 18}, AU_CLR{W - 54, 140, 50, 18};
uint32_t g_clr_spd_ms = 0;

constexpr R AU_SEL{46, 0, 62, 22}, AU_PAIR{114, 0, 92, 22};

void stepper(const R& minus, const R& plus, const char* label, const char* val) {
  small();
  put(minus.x - 42, minus.y + 8, label, GREY);
  normal();
  button(minus, "-", MID);
  button(plus, "+", MID);
  put((minus.x + minus.w + plus.x) / 2, minus.y + 4, val, WHITE, 1);
}

// "sw2 split 84cm" / "station 120cm"
void stop_name(char* b, size_t n, int key, float d) {
  if (key == kGateKey) snprintf(b, n, "crossing %dcm", int(std::lround(d)));
  else if (key == kStationKey) snprintf(b, n, "station %dcm", int(std::lround(d)));
  else snprintf(b, n, "sw%d %s %dcm", key / 3 + 1, key % 3 == 0 ? "split" : "trail", int(std::lround(d)));
}

void draw_auto() {
  header("AUTO");
  if (!g_replay.loaded) {
    normal();
    button(AU_SEL, g_sel ? "train B" : "train A", g_sel ? MAGENTA : DKRED);
    // without train B's node: try the waiting with train A and an imagined B
    button(AU_PAIR, drive::pair_active() ? "END" : nodes::online() ? "2 TRAINS" : "A + TEST B",
           drive::pair_active() ? YELLOW : MID, drive::enabled(), drive::pair_active() ? BLACK : WHITE);
  }
  char b[64], v[16];
  const Pipeline& pipe = g_fleet.train(g_sel);
  normal();
  const bool stn = g_pipe.has_station();
  button(AU_STN, "STATION", g_settings.auto_station ? BLUE : MID, stn);
  button(AU_SPLIT, "SPLIT", g_settings.auto_split ? BLUE : MID);
  button(AU_TRAIL, "TRAIL", g_settings.auto_trail ? BLUE : MID);
  snprintf(v, sizeof v, "%d%%", g_settings.cruise_of(g_sel));
  stepper(AU_CM, AU_CP, "speed", v);
  snprintf(v, sizeof v, "%dcm", g_settings.stop_gap_cm);
  stepper(AU_GM, AU_GP, "gap", v);
  snprintf(v, sizeof v, "%ds", g_settings.wait_switch_s);
  stepper(AU_WSM, AU_WSP, "wait sw", v);
  snprintf(v, sizeof v, "%ds", g_settings.wait_station_s);
  stepper(AU_WTM, AU_WTP, "wait st", v);
  if (drive::power_mode(g_sel)) {
    snprintf(v, sizeof v, "%d%%", drive::limit_min(g_sel));
    stepper(AU_LM, AU_LP, "min", v);
    snprintf(v, sizeof v, "%d%%", drive::limit_max(g_sel));
    stepper(AU_HM, AU_HP, "max", v);
  } else {
    small();
    put(6, 106, drive::linked() ? "min/max: controller too old" : "min/max: hub not linked", GREY);
    normal();
  }
  // state and the next stop
  const auto& p = drive::stops(g_sel);
  const auto& st = p.stop();
  const int y = 123;
  if (drive::cal_active(g_sel)) {
    snprintf(b, sizeof b, "CAL %d%%%s  %d/%d curves  (%d of %d)", drive::cal_pct(g_sel),
             drive::power_mode(g_sel) ? " power" : "", drive::cal_done_here(g_sel), drive::cal_curves(),
             drive::cal_step(g_sel) + 1, drive::cal_steps());
    put(6, y, b, YELLOW);
  } else if (!drive::enabled()) {
    put(6, y, "no Wi-Fi (secrets.h): no driving", GREY);
  } else if (!drive::program(g_sel)) {
    if (!drive::is_auto(g_sel)) put(6, y, "AUTO off: press AUTO below", GREY);
    else if (drive::held(g_sel)) put(6, y, "stopped: press GO to drive on", GREY);
    else if (g_replay.loaded) put(6, y, "replay: no stops", GREY);
    else put(6, y, stn ? "no stops on" : "no stops on (station: hold MAP)", GREY);
  } else {
    uint16_t col = CYAN;
    switch (st.state()) {
      case StationStop::CRUISE: snprintf(b, sizeof b, "CRUISE %d%%", g_settings.cruise_of(g_sel)); break;
      case StationStop::APPROACH: snprintf(b, sizeof b, "APPROACH %d%%", drive::target(g_sel)); break;
      case StationStop::STOPPING: snprintf(b, sizeof b, "STOPPING"); break;
      case StationStop::WAIT:
        if (p.key() == kGateKey) snprintf(b, sizeof b, "HOLD");
        else snprintf(b, sizeof b, "WAIT %ds", int(st.wait_left_s() + 0.5f));
        col = GREEN;
        break;
    }
    put(6, y, b, col);
    if (p.key() >= 0) stop_name(b, sizeof b, p.key(), p.distance());
    else snprintf(b, sizeof b, pipe.gloc.sure() ? "no stop ahead" : "not sure where");
    put(W - 6, y, b, p.key() >= 0 ? WHITE : GREY, 2);
  }
  small();
  if (std::isnan(st.last_error_cm())) snprintf(b, sizeof b, "stops %d  coast %.1fcm", st.stops(), st.coast_cm());
  else
    snprintf(b, sizeof b, "stops %d  err %+.1fcm  coast %.1fcm", st.stops(), st.last_error_cm(),
             st.coast_cm());
  put(6, 141, b, GREY);
  // the speed model: cm/s per motor volt (per % with an old controller),
  // offset, curves learned, the motor voltage now; and whether it moves the
  // train on the map
  const SpeedModel& m = pipe.speed;
  const bool volts = drive::power_mode(g_sel);
  const float per_v = 100.0f / (trainlink::kNominalMv / 1000.0f);  // % of 9 V per volt
  if (m.ready() && volts)
    snprintf(b, sizeof b, "speed %.1fcm/s/V %+.0f n%d %.1fV %s", m.k() * per_v, m.c(),
             m.samples(), pipe.drive_level() / per_v, pipe.speed_from_drive() ? "in use" : "");
  else if (m.ready())
    snprintf(b, sizeof b, "speed %.2f/%% %+.0f (n %d) %s", m.k(), m.c(), m.samples(),
             pipe.speed_from_drive() ? "in use" : "");
  else
    snprintf(b, sizeof b, "speed: learning (%d curves)", m.samples());
  put(6, 151, b, pipe.speed_from_drive() ? CYAN : GREY);
  normal();
  button(AU_CAL, drive::cal_active(g_sel) ? "END" : "CAL", drive::cal_active(g_sel) ? YELLOW : MID,
         drive::cal_active(g_sel) || (drive::hub_ok(g_sel)), drive::cal_active(g_sel) ? BLACK : WHITE);
  const bool ask = g_clr_spd_ms && millis() - g_clr_spd_ms < 3000;
  button(AU_CLR, ask ? "SURE?" : "CLR", ask ? RED : DKRED);
  put(6, NAV_Y - 18, drive::pair_text().c_str(), drive::pair_active() ? pair_color() : ORANGE);
  if (drive::enabled()) draw_drive();
}

void auto_step(int& v, int d, int lo, int hi) {
  v = std::max(lo, std::min(hi, v + d));
  app_settings_changed();
}

void auto_touch(int x, int y) {
  if (!g_replay.loaded && AU_SEL.in(x, y)) {
    g_sel = !g_sel;
    g_clr_spd_ms = 0;
    return;
  }
  if (!g_replay.loaded && AU_PAIR.in(x, y)) {
    if (drive::pair_active()) drive::pair_end();
    else if (drive::enabled()) drive::pair_start(!nodes::online());
    return;
  }
  bool changed = true;
  if (AU_STN.in(x, y)) g_settings.auto_station = !g_settings.auto_station;
  else if (AU_SPLIT.in(x, y)) g_settings.auto_split = !g_settings.auto_split;
  else if (AU_TRAIL.in(x, y)) g_settings.auto_trail = !g_settings.auto_trail;
  else changed = false;
  if (changed) {
    app_settings_changed();
    return;
  }
  if (AU_CAL.in(x, y)) {
    if (drive::cal_active(g_sel)) drive::stop_cal(g_sel);
    else drive::start_cal(g_sel);
    return;
  }
  if (AU_CLR.in(x, y)) {
    if (g_clr_spd_ms && millis() - g_clr_spd_ms < 3000) {
      drive::forget_model(g_sel);
      g_clr_spd_ms = 0;
    } else {
      g_clr_spd_ms = millis();
    }
    return;
  }
  if (AU_CM.in(x, y)) auto_step(g_settings.cruise_of(g_sel), -5, 5, 100);
  else if (AU_CP.in(x, y)) auto_step(g_settings.cruise_of(g_sel), +5, 5, 100);
  else if (AU_GM.in(x, y)) auto_step(g_settings.stop_gap_cm, -5, 0, 50);
  else if (AU_GP.in(x, y)) auto_step(g_settings.stop_gap_cm, +5, 0, 50);
  else if (AU_WSM.in(x, y)) auto_step(g_settings.wait_switch_s, -1, 0, 120);
  else if (AU_WSP.in(x, y)) auto_step(g_settings.wait_switch_s, +1, 0, 120);
  else if (AU_WTM.in(x, y)) auto_step(g_settings.wait_station_s, -5, 0, 300);
  else if (AU_WTP.in(x, y)) auto_step(g_settings.wait_station_s, +5, 0, 300);
  else if (drive::power_mode(g_sel) && AU_LM.in(x, y))
    drive::set_limits(drive::limit_min(g_sel) - 5, drive::limit_max(g_sel), g_sel);
  else if (drive::power_mode(g_sel) && AU_LP.in(x, y))
    drive::set_limits(std::min(drive::limit_min(g_sel) + 5, drive::limit_max(g_sel)), drive::limit_max(g_sel), g_sel);
  else if (drive::power_mode(g_sel) && AU_HM.in(x, y))
    drive::set_limits(drive::limit_min(g_sel), std::max(drive::limit_max(g_sel) - 5, drive::limit_min(g_sel)), g_sel);
  else if (drive::power_mode(g_sel) && AU_HP.in(x, y))
    drive::set_limits(drive::limit_min(g_sel), drive::limit_max(g_sel) + 5, g_sel);
  else if (drive::enabled()) drive_touch(x, y);
}

constexpr R REC_BTN{4, 20, 140, 34}, FILE_PREV{4, 58, 34, 28}, FILE_NEXT{282, 58, 34, 28},
    SPD1{4, 90, 44, 28}, SPD4{52, 90, 44, 28}, SPD16{100, 90, 44, 28}, PLAY{150, 90, 84, 28},
    RESET{240, 90, 76, 28};
constexpr int PARAM_Y[3] = {122, 146, 170};
constexpr R PMINUS[3] = {{236, 122, 38, 22}, {236, 146, 38, 22}, {236, 170, 38, 22}};
constexpr R PPLUS[3] = {{278, 122, 38, 22}, {278, 146, 38, 22}, {278, 170, 38, 22}};

void clamp_sel() {
  const int n = sdlog::file_count();
  if (n == 0) sel_file = -1;
  else if (sel_file < 0 || sel_file >= n) sel_file = n - 1;
}

uint32_t g_list_closed = 0;  // sdlog::closed_count() when the list was loaded

void enter_rec() {
  g_list_closed = sdlog::closed_count();
  if (!sdlog::recording()) sdlog::refresh_list();
  clamp_sel();
}

// A recording that was just stopped appears once its file is closed: reload
// the list and select it (the newest).
void refresh_rec_if_closed() {
  const uint32_t c = sdlog::closed_count();
  if (c == g_list_closed) return;
  g_list_closed = c;
  sdlog::refresh_list();
  sel_file = sdlog::file_count() - 1;
}

void draw_rec() {
  refresh_rec_if_closed();
  char b[64], t[16];
  normal();
  cv.fillRect(0, 0, W, 18, DARK);
  if (!sdlog::present()) {
    put(6, 1, "SD: NO CARD (insert, re-open REC)", RED);
  } else {
    fmt_bytes(t, sizeof t, sdlog::free_bytes());
    snprintf(b, sizeof b, "SD: ok   free %s", t);
    put(6, 1, b, GREEN);
  }
  if (power::known()) {  // the battery voltage is what matters before a long run
    snprintf(b, sizeof b, "%s%d%% %.2fV", power::charging() ? "+" : "", power::level(),
             power::millivolts() / 1000.0);
    put(W - 6, 1, b, power::low() ? RED : GREY, 2);
  }

  const bool rec = sdlog::recording();
  button(REC_BTN, rec ? "STOP REC" : "REC", rec ? RED : DKRED, !g_replay.loaded && sdlog::present());
  if (rec) {
    fmt_bytes(t, sizeof t, sdlog::rec_bytes());
    put(152, 20, sdlog::rec_name(), WHITE);
    const uint32_t s = sdlog::rec_seconds();
    snprintf(b, sizeof b, "%02u:%02u  %s", unsigned(s / 60), unsigned(s % 60), t);
    put(152, 37, b, RED);
    if (sdlog::rec_dropped()) {
      snprintf(b, sizeof b, "dropped %u!", unsigned(sdlog::rec_dropped()));
      put(W - 4, 37, b, ORANGE, 2);
    } else if (sdlog::rec_retries()) {
      if (sdlog::rec_gaps())
        snprintf(b, sizeof b, "SD retry %u gap %u", unsigned(sdlog::rec_retries()),
                 unsigned(sdlog::rec_gaps()));
      else
        snprintf(b, sizeof b, "SD retry %u", unsigned(sdlog::rec_retries()));
      put(W - 4, 37, b, ORANGE, 2);
    }
  } else if (sdlog::rec_error()) {
    small();
    put(152, 24, "SD:", ORANGE);
    put(152, 36, sdlog::rec_error_text(), ORANGE);
    normal();
  } else {
    put(152, 28, g_replay.loaded ? "(stop replay to record)" : "idle", GREY);
  }

  // file picker
  button(FILE_PREV, "<", MID, sel_file > 0);
  button(FILE_NEXT, ">", MID, sel_file >= 0 && sel_file < sdlog::file_count() - 1);
  if (sel_file >= 0) {
    fmt_bytes(t, sizeof t, sdlog::file_size(sel_file));
    snprintf(b, sizeof b, "%s  %s", sdlog::file_name(sel_file), t);
    put(160, 60, b, WHITE, 1);
    snprintf(b, sizeof b, "%d / %d", sel_file + 1, sdlog::file_count());
    put(160, 73, b, GREY, 1);
  } else {
    put(160, 66, "no recordings", GREY, 1);
  }

  button(SPD1, "1x", g_replay.speed == 1 ? BLUE : MID);
  button(SPD4, "4x", g_replay.speed == 4 ? BLUE : MID);
  button(SPD16, "16x", g_replay.speed == 16 ? BLUE : MID);
  button(PLAY, g_replay.loaded ? "STOP" : "PLAY", g_replay.loaded ? RED : GREEN,
         g_replay.loaded || (sel_file >= 0 && !rec));
  button(RESET, "RESET", MID);

  // thresholds (saved to NVS on every tap)
  const char* lab[3] = {"curve enter", "curve exit", "min duration"};
  float val[3] = {g_settings.enter_dps, g_settings.exit_dps, g_settings.min_dur_s};
  for (int i = 0; i < 3; i++) {
    put(6, PARAM_Y[i] + 4, lab[i], GREY);
    if (i < 2) snprintf(b, sizeof b, "%.1f~/s", val[i]);
    else snprintf(b, sizeof b, "%.2f s", val[i]);
    put(150, PARAM_Y[i] + 4, b, WHITE);
    button(PMINUS[i], "-", MID);
    button(PPLUS[i], "+", MID);
  }
  small();
  put(6, 196, "replay re-runs with the new values: press PLAY again", GREY);
  normal();
}

// ---- touch ----

void adjust(int i, int dir) {
  Settings& s = g_settings;
  if (i == 0) s.enter_dps = std::fmin(60.0f, std::fmax(s.exit_dps + 1.0f, s.enter_dps + dir * 1.0f));
  if (i == 1) s.exit_dps = std::fmin(s.enter_dps - 1.0f, std::fmax(2.0f, s.exit_dps + dir * 0.5f));
  if (i == 2) s.min_dur_s = std::fmin(1.0f, std::fmax(0.05f, s.min_dur_s + dir * 0.05f));
  app_settings_changed();
}

// ---- Test (RFID2 + servo) ----

constexpr R SV_A{4, 134, 74, 32}, SV_B{82, 134, 74, 32}, SV_SWEEP{160, 134, 76, 32},
    SV_LINK{240, 134, 76, 32}, SV_AM{4, 170, 74, 32}, SV_AP{82, 170, 74, 32},
    SV_BM{160, 170, 76, 32}, SV_BP{240, 170, 76, 32};
bool g_tag_toggles = false;  // a tag pass flips the servo between A and B
uint32_t g_seen_reads = 0;
bool g_at_a = true;

void fmt_age(char* b, size_t n, uint32_t ms) {
  const uint32_t s = (millis() - ms) / 1000;
  if (s < 60) snprintf(b, n, "%us", unsigned(s));
  else if (s < 3600) snprintf(b, n, "%um", unsigned(s / 60));
  else snprintf(b, n, "%uh", unsigned(s / 3600));
}

void draw_test() {
  header("TEST  RFID2 + servo");
  char b[64], age[12];
  normal();
  // --- RFID ---
  if (!rfid::present()) {
    put(6, 26, "RFID2: no unit on Port A (plug in, reboot)", RED);
  } else {
    snprintf(b, sizeof b, "RFID2 ready   passes %u   tags %d", unsigned(rfid::reads()),
             rfid::distinct());
    put(6, 26, b, GREEN);
    rfid::Read h[rfid::kHistory];
    const int n = rfid::history(h);
    if (n == 0) {
      put(W / 2, 62, "hold a tag to the reader", GREY, 1);
    } else {
      const bool fresh = millis() - h[0].ms < 1000;
      big();
      put(6, 44, h[0].uid, fresh ? GREEN : WHITE);
      normal();
      fmt_age(age, sizeof age, h[0].ms);
      put(W - 6, 50, age, GREY, 2);
      for (int i = 1; i < n && i < 5; i++) {
        fmt_age(age, sizeof age, h[i].ms);
        snprintf(b, sizeof b, "%s %s", h[i].uid, age);
        small();
        put(6 + ((i - 1) % 2) * 158, 76 + ((i - 1) / 2) * 12, b, GREY);
      }
      normal();
    }
  }
  cv.drawFastHLine(0, 104, W, MID);
  // --- servo ---
  // GPIOs + whether the ports' 5 V is on: the two things to check when it does not move
  static int ext5v = -1;
  static uint32_t ext5v_ms = 0;
  if (ext5v < 0 || millis() - ext5v_ms > 2000) {
    imu::i2c_lock();  // AW9523 read on the internal I2C bus
    ext5v = M5.Power.getExtOutput() ? 1 : 0;
    imu::i2c_unlock();
    ext5v_ms = millis();
  }
  snprintf(b, sizeof b, "SERVO G%d %.0f~ %s%s", servo::pin(), servo::angle(),
           servo::powered() ? "pulse" : "idle", servo::sweeping() ? " sweep" : "");
  put(6, 110, b, servo::powered() ? YELLOW : GREY);
  put(W - 6, 110, ext5v ? "5V on" : "5V OFF", ext5v ? GREEN : RED, 2);
  snprintf(b, sizeof b, "A %d~", g_settings.servo_a_deg);
  button(SV_A, b, MID);
  snprintf(b, sizeof b, "B %d~", g_settings.servo_b_deg);
  button(SV_B, b, MID);
  button(SV_SWEEP, "SWEEP", MID);
  button(SV_LINK, g_tag_toggles ? "TAG>SV on" : "TAG>SV off", g_tag_toggles ? BLUE : DARK);
  button(SV_AM, "A -5", DARK);
  button(SV_AP, "A +5", DARK);
  button(SV_BM, "B -5", DARK);
  button(SV_BP, "B +5", DARK);
}

void test_adjust(int& deg, int d) {
  deg = std::max(0, std::min(180, deg + d));
  app_settings_changed();
  servo::set_angle(deg);  // show the new position right away
}

void test_touch(int x, int y) {
  if (SV_A.in(x, y)) { servo::set_angle(g_settings.servo_a_deg); g_at_a = true; }
  else if (SV_B.in(x, y)) { servo::set_angle(g_settings.servo_b_deg); g_at_a = false; }
  else if (SV_SWEEP.in(x, y)) servo::sweep();
  else if (SV_LINK.in(x, y)) g_tag_toggles = !g_tag_toggles;
  else if (SV_AM.in(x, y)) test_adjust(g_settings.servo_a_deg, -5);
  else if (SV_AP.in(x, y)) test_adjust(g_settings.servo_a_deg, +5);
  else if (SV_BM.in(x, y)) test_adjust(g_settings.servo_b_deg, -5);
  else if (SV_BP.in(x, y)) test_adjust(g_settings.servo_b_deg, +5);
}

// Runs every loop, on any screen: "a train passes a tag, the switch throws".
void tag_link() {
  const uint32_t r = rfid::reads();
  if (r == g_seen_reads) return;
  g_seen_reads = r;
  if (!g_tag_toggles) return;
  g_at_a = !g_at_a;
  servo::set_angle(g_at_a ? g_settings.servo_a_deg : g_settings.servo_b_deg);
}

void drive_touch(int x, int y) {
  if (DRV_HUB.in(x, y)) {
    drive::set_auto(false, g_sel);  // the other train is the knob's again
    g_settings.hub(g_sel) = g_settings.hub(g_sel) % trainlink::kMaxHubs + 1;
    app_settings_changed();
    return;
  }
  if (drive::pair_active() && DRV_STOP.in(x, y)) {  // both, whatever this one's hub does
    drive::stop(g_sel);
    return;
  }
  if (!drive::hub_ok(g_sel)) return;
  if (drive::program(g_sel) && (DRV_MINUS.in(x, y) || DRV_PLUS.in(x, y))) {
    // the stop program drives: -/+ change its cruise speed
    g_settings.cruise_of(g_sel) = std::max(5, std::min(100, g_settings.cruise_of(g_sel) + (DRV_PLUS.in(x, y) ? 5 : -5)));
    app_settings_changed();
    return;
  }
  if (DRV_STOP.in(x, y)) drive::stop(g_sel);
  else if (DRV_MINUS.in(x, y)) drive::set_target((drive::is_auto(g_sel) ? drive::target(g_sel) : drive::hub(g_sel).effective) - 5, g_sel);
  else if (DRV_PLUS.in(x, y)) drive::set_target((drive::is_auto(g_sel) ? drive::target(g_sel) : drive::hub(g_sel).effective) + 5, g_sel);
  else if (DRV_AUTO.in(x, y)) drive::set_auto(drive::held(g_sel) || !drive::is_auto(g_sel), g_sel);
}

// Long press on the frozen map: the station at the nearest track point, or
// cleared when pressed near it.
void map_hold(int x, int y) {
  if (!g_map_ok || !g_pipe.frozen() || g_map_k <= 0 || y < g_map_y0 || y > g_map_y1) return;
  if (FREEZE_BTN.in(x, y) || CLEAR_BTN.in(x, y)) return;
  float lx, ly;
  g_pipe.layout.display_to_layout((x - g_map_ox) / g_map_k, (g_map_oy - y) / g_map_k, &lx, &ly);
  const float near = std::max(15.0f, 12.0f / g_map_k);  // ~12 px
  if (g_pipe.has_station() && std::hypot(lx - g_pipe.station_x(), ly - g_pipe.station_y()) < near) {
    g_pipe.clear_station();
    return;
  }
  float px, py, ph, k;
  if (g_pipe.gloc.nearest(lx, ly, 0, near * 2, 90, &px, &py, &ph, &k)) g_pipe.set_station(px, py);
}

void touch(int x, int y) {
  if (y >= NAV_Y) {
    const int i = x / (W / kScreens);
    if (i >= 0 && i < kScreens && scr != Screen(i)) {
      scr = Screen(i);
      if (scr == S_REC) enter_rec();
    }
    return;
  }
  switch (scr) {
    case S_LAP:
      if (LAP_MARK.in(x, y)) g_pipe.lap_mark();
      else if (LAP_MODE.in(x, y)) {
        g_settings.auto_lap = !g_settings.auto_lap;
        app_settings_changed();
      } else if (EXP_MINUS.in(x, y) && g_settings.expected_kinks > 0) {
        --g_settings.expected_kinks;
        app_settings_changed();
      } else if (EXP_PLUS.in(x, y) && g_settings.expected_kinks < 20) {
        ++g_settings.expected_kinks;
        app_settings_changed();
      }
      break;
    case S_REC:
      if (REC_BTN.in(x, y)) {
        if (sdlog::recording()) {
          sdlog::stop_recording();
        } else {
          app_rec_start();
        }
      } else if (FILE_PREV.in(x, y) && sel_file > 0) --sel_file;
      else if (FILE_NEXT.in(x, y) && sel_file < sdlog::file_count() - 1) ++sel_file;
      else if (SPD1.in(x, y)) g_replay.speed = 1;
      else if (SPD4.in(x, y)) g_replay.speed = 4;
      else if (SPD16.in(x, y)) g_replay.speed = 16;
      else if (PLAY.in(x, y)) {
        if (g_replay.loaded) app_replay_stop();
        else if (sel_file >= 0 && !sdlog::recording()) app_replay_start(sdlog::file_name(sel_file));
      } else if (RESET.in(x, y)) app_reset_tracking();
      else
        for (int i = 0; i < 3; i++) {
          if (PMINUS[i].in(x, y)) adjust(i, -1);
          if (PPLUS[i].in(x, y)) adjust(i, +1);
        }
      break;
    case S_TEST:
      test_touch(x, y);
      break;
    case S_INFO:
      info_touch(x, y);
      break;
    case S_AUTO:
      auto_touch(x, y);
      break;
    case S_MAP:
      if (CLEAR_BTN.in(x, y) && map_shown()) {
        // twice: everything the map learned is deleted (also the saved copy)
        if (g_clear_ms && millis() - g_clear_ms < kClearConfirmMs) {
          g_fleet.clear_map();
          g_clear_ms = 0;
        } else {
          g_clear_ms = millis();
        }
      } else if (FREEZE_BTN.in(x, y) && g_pipe.layout.placed_count() > 0) g_fleet.set_frozen(!g_pipe.frozen());
      else if (drive::enabled()) drive_touch(x, y);
      break;
    default:
      break;
  }
}

void draw_nav() {
  for (int i = 0; i < kScreens; i++) {
    const R r{i * (W / kScreens), NAV_Y, W / kScreens, NAV_H};
    cv.fillRect(r.x, r.y, r.w, r.h, scr == i ? BLUE : DARK);
    cv.drawRect(r.x, r.y, r.w, r.h, BLACK);
    normal();
    uint16_t c = WHITE;
    // a red dot on REC while recording is visible from every screen
    put(r.x + r.w / 2, r.y + (r.h - 16) / 2, kNavLabel[i], c, 1);
    if (i == S_REC && sdlog::recording()) cv.fillCircle(r.x + r.w - 6, r.y + 6, 4, RED);  // 7 tabs: in the corner
    // Wi-Fi/OTA on LIVE: green = OTA ready, yellow = connecting, none = no secrets.h
    if (i == S_LIVE && net::state() != net::State::kOff)
      cv.fillCircle(r.x + 6, r.y + 6, 3, net::state() == net::State::kReady ? GREEN : YELLOW);
  }
}

}  // namespace

void begin() {
  M5.Display.setBrightness(180);
  cv.setPsram(true);
  cv.setColorDepth(16);
  g_ok = cv.createSprite(W, H) != nullptr;
  if (!g_ok) {  // no PSRAM sprite: fall back to a half-height-free direct draw is not worth it
    M5.Display.fillScreen(RED);
    M5.Display.setTextColor(WHITE);
    M5.Display.drawString("sprite alloc failed", 10, 10);
  }
}

void show_error(const char* msg) {
  M5.Display.fillScreen(BLACK);
  M5.Display.setTextColor(RED);
  M5.Display.setFont(&fonts::Font4);
  M5.Display.drawString(msg, 10, 100);
}

void update() {
  if (!g_ok) return;
  tag_link();
  const auto t = M5.Touch.getDetail();
  if (t.wasPressed()) touch(t.x, t.y);
  if (t.wasHold() && scr == S_MAP) map_hold(t.x, t.y);

  const uint32_t now = millis();
  if (now - last_draw < kFrameMs) return;
  last_draw = now;

  cv.fillScreen(BLACK);
  normal();
  cv.setTextWrap(false);
  switch (scr) {
    case S_LIVE: draw_live(); break;
    case S_SEGS: draw_segs(); break;
    case S_LAP: draw_lap(); break;
    case S_MAP: draw_map(); break;
    case S_AUTO: draw_auto(); break;
    case S_REC: draw_rec(); break;
    case S_TEST: draw_test(); break;
    case S_INFO: draw_info(); break;
  }
  draw_nav();
  // Standby countdown, on every screen (a touch cancels it).
  const int sleep_in = standby::seconds_to_sleep();
  if (sleep_in >= 0) {
    char b[24];
    snprintf(b, sizeof b, "SLEEP in %d s", sleep_in);
    big();
    const int w = cv.textWidth(b) + 24;
    cv.fillRoundRect((W - w) / 2, 80, w, 40, 6, ORANGE);
    put(W / 2, 87, b, BLACK, 1);
    normal();
    put(W / 2, 124, "touch to stay on", ORANGE, 1);
  }
  // Low battery: a blinking red frame on every screen (the badge is only on some).
  if (power::low() && (now / 500) % 2)
    for (int i = 0; i < 3; i++) cv.drawRect(i, i, W - 2 * i, H - 2 * i, RED);
  // the LCD shares its SPI pins with the SD card
  sdlog::bus_lock();
  cv.pushSprite(0, 0);
  M5.Display.waitDMA();
  sdlog::bus_unlock();
}

}  // namespace ui
