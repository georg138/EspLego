#include "rfid.h"

#include <M5Unified.h>
#include <MFRC522_I2C.h>
#include <Wire.h>

#include <cstring>

namespace rfid {
namespace {

constexpr uint8_t kAddr = 0x28;
constexpr uint32_t kPollMs = 20;
constexpr uint32_t kSameTagMs = 1000;  // a tag stays readable for several polls
constexpr int kMaxDistinct = 32;

MFRC522_I2C* g_reader = nullptr;
bool g_present = false;
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// guarded by g_mux (the task writes, the UI reads)
Read g_hist[kHistory];
int g_hist_n = 0;
uint32_t g_reads = 0;
char g_seen[kMaxDistinct][24];
int g_seen_n = 0;

void record(const char* uid) {
  const uint32_t now = millis();
  portENTER_CRITICAL(&g_mux);
  const bool repeat = g_hist_n > 0 && strcmp(g_hist[0].uid, uid) == 0 &&
                      now - g_hist[0].ms < kSameTagMs;
  if (repeat) {
    g_hist[0].ms = now;  // still the same pass: extend it
    portEXIT_CRITICAL(&g_mux);
    return;
  }
  for (int i = kHistory - 1; i > 0; i--) g_hist[i] = g_hist[i - 1];
  snprintf(g_hist[0].uid, sizeof g_hist[0].uid, "%s", uid);
  g_hist[0].ms = now;
  if (g_hist_n < kHistory) ++g_hist_n;
  ++g_reads;
  bool known = false;
  for (int i = 0; i < g_seen_n && !known; i++) known = strcmp(g_seen[i], uid) == 0;
  if (!known && g_seen_n < kMaxDistinct) snprintf(g_seen[g_seen_n++], 24, "%s", uid);
  portEXIT_CRITICAL(&g_mux);
  Serial.printf("rfid: tag %s\n", uid);
}

void task(void*) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPollMs));
    if (!g_reader->PICC_IsNewCardPresent() || !g_reader->PICC_ReadCardSerial()) continue;
    char uid[24];
    int n = 0;
    for (byte i = 0; i < g_reader->uid.size && n + 3 < int(sizeof uid); i++)
      n += snprintf(uid + n, sizeof uid - n, "%02X", g_reader->uid.uidByte[i]);
    g_reader->PICC_HaltA();
    record(uid);
  }
}

}  // namespace

void begin() {
  const int sda = M5.getPin(m5::pin_name_t::port_a_sda);
  const int scl = M5.getPin(m5::pin_name_t::port_a_scl);
  Wire.begin(sda, scl, 400000);
  Wire.beginTransmission(kAddr);
  g_present = Wire.endTransmission() == 0;
  Serial.printf("rfid: %s (Port A SDA %d SCL %d)\n", g_present ? "RFID2 found" : "no unit", sda, scl);
  if (!g_present) return;
  g_reader = new MFRC522_I2C(kAddr, -1, &Wire);
  g_reader->PCD_Init();
  xTaskCreatePinnedToCore(task, "rfid", 4096, nullptr, 2, nullptr, 0);
}

bool present() { return g_present; }

uint32_t reads() {
  portENTER_CRITICAL(&g_mux);
  const uint32_t r = g_reads;
  portEXIT_CRITICAL(&g_mux);
  return r;
}

int distinct() {
  portENTER_CRITICAL(&g_mux);
  const int n = g_seen_n;
  portEXIT_CRITICAL(&g_mux);
  return n;
}

int history(Read* out) {
  portENTER_CRITICAL(&g_mux);
  const int n = g_hist_n;
  for (int i = 0; i < n; i++) out[i] = g_hist[i];
  portEXIT_CRITICAL(&g_mux);
  return n;
}

}  // namespace rfid
