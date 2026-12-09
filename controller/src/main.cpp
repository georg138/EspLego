// Knob controller: 4 knobs drive up to 5 LEGO hubs over BLE; the CoreS3
// coordinator can drive a hub over ESP-NOW (AUTO) until a knob takes over.
// The behaviour lives in lib/control (Panel, host-tested); this file wires it
// to the hardware.
#include <cstring>
#include <Arduino.h>
#include <Preferences.h>

#include "ble.h"
#include "config.h"
#include "hub_link.h"
#include "io.h"
#include "panel.h"
#include "radio.h"

namespace {

control::Panel g_panel;
lwp3::HubLink g_link[5];
Preferences g_prefs;
uint32_t g_next_status = 0;
uint16_t g_status_seq = 0;
uint32_t g_both_since = 0;  // Couple + Stop All held together (OTA mode)
uint32_t g_next_log = 0;

control::Port& port(int h, int p) { return p == 0 ? g_panel.hub(h).a : g_panel.hub(h).b; }

// Saved min/max per motor port, with the configured defaults they were set
// against: a changed config discards them.
void save_limits(int h, int p) {
  const control::Port& x = port(h, p);
  const uint8_t v[4] = {x.min_power(), x.max_power(), x.default_min(), x.default_max()};
  char key[8];
  snprintf(key, sizeof key, "lim%d%d", h, p);
  g_prefs.putBytes(key, v, 4);
}

void restore_limits(int h, int p) {
  control::Port& x = port(h, p);
  char key[8];
  snprintf(key, sizeof key, "lim%d%d", h, p);
  uint8_t v[4];
  if (x.is_light() || g_prefs.getBytes(key, v, 4) != 4) return;
  if (v[2] != x.default_min() || v[3] != x.default_max()) return;
  x.set_power_limits(v[0], v[1]);
  Serial.printf("hub %d port %c: power %u..%u%% (restored)\n", h, 'A' + p, v[0], v[1]);
}

void setup_hubs() {
  for (int h = 1; h <= 5; h++) {
    const cfg::Hub& c = cfg::kHubs[h - 1];
    lwp3::HubLink& L = g_link[h - 1];
    control::Panel::Hub& H = g_panel.hub(h);
    H.a.configure(false, c.min_a, c.max_a);
    H.b.configure(c.light_b, c.light_b ? 0 : c.min_a, c.light_b ? 100 : c.max_a);
    restore_limits(h, 0);
    restore_limits(h, 1);
    for (int p = 0; p < 2; p++) {
      control::Port& x = port(h, p);
      x.send = [&L, p](int8_t v) { L.set_motor_power(uint8_t(p), v, millis()); };
      x.scaled = [&L](uint8_t pct) { return L.scaled_power(pct); };
    }
    L.set_battery_full_mv(c.full_mv);
    L.set_writer([h](const uint8_t* d, size_t n) { ble::write(h - 1, d, n); });
    L.on_port = [h](uint8_t p, bool attached) {
      if (!attached && p < 2) port(h, p).reset();
    };
    L.on_scale = [h] {
      port(h, 0).refresh();
      port(h, 1).refresh();
    };
    if (c.duplo) {
      L.set_speedometer(true);
      L.on_speed = [](int16_t v) { g_panel.hub1_speed(v, millis()); };
    }
  }
  g_panel.set_stall_check(cfg::kHubs[0].duplo);
}

void handle_ble() {
  ble::Event e;
  while (ble::poll(&e)) {
    const int h = e.hub + 1;
    lwp3::HubLink& L = g_link[e.hub];
    switch (e.kind) {
      case ble::READY:
        Serial.printf("hub %d connected\n", h);
        L.on_ready();
        g_panel.set_connected(h, true);
        break;
      case ble::DISCONNECTED:
        Serial.printf("hub %d disconnected\n", h);
        L.on_disconnected();
        port(h, 0).reset();
        port(h, 1).reset();
        g_panel.set_connected(h, false);
        break;
      case ble::NOTIFY:
        L.on_notify(e.data, e.len);
        break;
    }
  }
}

// OTA mode: trains stopped, hub links dropped (BLE leaves the radio to
// Wi-Fi, or the upload breaks off), then join Wi-Fi. Until the next reboot.
void enter_ota() {
  if (radio::ota_mode()) return;
  g_panel.stop_all();
  ble::pause();
  radio::start_ota();
}

void handle_inputs(uint32_t now) {
  for (int k = 0; k < 4; k++) {
    for (int s = io::take_steps(k); s != 0; s += s > 0 ? -1 : 1)
      g_panel.knob_turn(k + 1, s > 0 ? 1 : -1, now);
    g_panel.knob_button(k + 1, io::knob_pressed(k), now);
  }
  const bool c = io::couple_pressed(), s = io::stop_pressed();
  g_panel.couple_button(c, now);
  g_panel.stop_button(s, now);
  if (c && s) {
    if (!g_both_since) g_both_since = now;
    else if (now - g_both_since > 3000) enter_ota();
  } else {
    g_both_since = 0;
  }
  // "ota" on the serial console does the same
  static char line[8];
  static uint8_t len = 0;
  while (Serial.available()) {
    const char ch = char(Serial.read());
    if (ch == '\n' || ch == '\r') {
      line[len] = 0;
      if (len && std::strcmp(line, "ota") == 0) enter_ota();
      len = 0;
    } else if (len < sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.println("\nEspLego knob controller");
  g_prefs.begin("ctl", false);
  io::begin();
  setup_hubs();
  g_panel.save_limits = save_limits;
  g_panel.log = [](const char* m) { Serial.println(m); };
  g_panel.ota = enter_ota;
  g_panel.set_battery_low_v(cfg::kBatteryLowV);
  radio::begin();
  const char* macs[5];
  for (int i = 0; i < 5; i++) macs[i] = cfg::kHubs[i].mac;
  ble::begin(macs);
  g_panel.boot(millis());
}

void loop() {
  const uint32_t now = millis();
  handle_ble();
  for (int h = 1; h <= 5; h++) {
    g_link[h - 1].loop(now);
    g_panel.hub(h).battery_pct = g_link[h - 1].battery_pct();
  }
  handle_inputs(now);
  trainlink::Speed sp;
  while (radio::poll(&sp)) g_panel.speed_cmd(sp, now);
  trainlink::Limits lim;
  while (radio::poll(&lim)) {
    g_panel.limits_cmd(lim);
    Serial.printf("hub %u: power %u..%u%% (coordinator)\n", lim.hub, lim.min_power, lim.max_power);
  }
  io::loop(now);
  g_panel.set_battery_v(io::battery_v());
  radio::loop(now);
  if (radio::ota_mode()) g_panel.keep_awake();
  g_panel.tick(now);
  bool hub_led[4];
  for (int i = 0; i < 4; i++) hub_led[i] = g_panel.led_hub(i);
  if (radio::ota_mode()) {  // OTA mode: status LED blinks red/blue fast
    io::leds((now / 125) % 2, (now / 125) % 2 == 0, hub_led);
  } else {
    io::leds(g_panel.led_green(), g_panel.led_red(), hub_led);
  }
  if (int32_t(now - g_next_status) >= 0) {
    g_next_status = now + trainlink::kStatusPeriodMs;
    trainlink::HubStatus st = g_panel.status(++g_status_seq);
    for (int i = 0; i < st.n; i++) {
      const float mv = g_link[i].voltage_mv();
      st.hubs[i].battery_mv = std::isnan(mv) ? 0 : uint16_t(mv);
      st.hubs[i].full_mv = cfg::kHubs[i].full_mv;
    }
    radio::send_status(st);
  }
  if (int32_t(now - g_next_log) >= 0) {
    g_next_log = now + 10000;
    Serial.printf("hubs %d, ch %u, rx %u/%u, batt %.2f V, auto %d\n", ble::connected_count(),
                  radio::channel(), unsigned(radio::rx_count()),
                  unsigned(radio::sent_count()), io::battery_v(), g_panel.any_auto());
    for (int i = 0; i < 5; i++) {
      const lwp3::HubLink& L = g_link[i];
      if (!g_panel.hub(i + 1).connected) continue;
      Serial.printf("  hub %d: voltage port %d, scale %.0f/%.0f, %.0f mV\n", i + 1,
                    L.voltage_port() == 0xFF ? -1 : int(L.voltage_port()), L.voltage_raw_max(),
                    L.voltage_si_max(), L.voltage_mv());
    }
  }
  if (g_panel.sleep_now()) {
    delay(100);
    io::deep_sleep();
  }
  delay(1);
}
