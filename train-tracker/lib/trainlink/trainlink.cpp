#include "trainlink.h"

namespace trainlink {
namespace {

constexpr size_t kHeader = 6;
constexpr size_t kSpeedLen = kHeader + 4;
constexpr size_t kStateLen = 8;

void header(uint8_t* b, Type t, uint16_t seq) {
  b[0] = 'E';
  b[1] = 'L';
  b[2] = kVersion;
  b[3] = t;
  b[4] = uint8_t(seq);
  b[5] = uint8_t(seq >> 8);
}
uint16_t seq_of(const uint8_t* b) { return uint16_t(b[4] | (b[5] << 8)); }
bool speed_ok(int v) { return v >= -100 && v <= 100; }

}  // namespace

size_t encode(const Speed& s, uint8_t* b) {
  if (s.hub < 1 || s.hub > kMaxHubs || s.mode > AUTO || !speed_ok(s.target) || s.cap > 100)
    return 0;
  header(b, SPEED, s.seq);
  b[6] = s.hub;
  b[7] = s.mode;
  b[8] = uint8_t(s.target);
  b[9] = s.cap;
  return kSpeedLen;
}

size_t encode(const HubStatus& s, uint8_t* b) {
  if (s.n > kMaxHubs) return 0;
  header(b, HUB_STATUS, s.seq);
  b[6] = s.n;
  size_t p = kHeader + 1;
  for (int i = 0; i < s.n; i++) {
    const HubState& h = s.hubs[i];
    if (h.hub < 1 || h.hub > kMaxHubs || h.mode > AUTO) return 0;
    b[p++] = h.hub;
    b[p++] = uint8_t((h.connected ? 1 : 0) | (h.knob_took_over ? 2 : 0) | (h.mode << 2));
    b[p++] = uint8_t(h.knob);
    b[p++] = uint8_t(h.effective);
    b[p++] = uint8_t(h.power);
    b[p++] = uint8_t(h.battery_mv);
    b[p++] = uint8_t(h.battery_mv >> 8);
    b[p++] = 0;  // reserved
  }
  return p;
}

uint8_t type_of(const uint8_t* b, size_t len) {
  if (len < kHeader || b[0] != 'E' || b[1] != 'L' || b[2] != kVersion) return 0;
  if (b[3] == SPEED && len == kSpeedLen) return SPEED;
  if (b[3] == HUB_STATUS && len >= kHeader + 1 && b[6] <= kMaxHubs &&
      len == kHeader + 1 + b[6] * kStateLen)
    return HUB_STATUS;
  return 0;
}

bool decode(const uint8_t* b, size_t len, Speed* out) {
  if (type_of(b, len) != SPEED) return false;
  Speed s;
  s.seq = seq_of(b);
  s.hub = b[6];
  s.mode = Mode(b[7]);
  s.target = int8_t(b[8]);
  s.cap = b[9];
  if (s.hub < 1 || s.hub > kMaxHubs || b[7] > AUTO || !speed_ok(s.target) || s.cap > 100)
    return false;
  *out = s;
  return true;
}

bool decode(const uint8_t* b, size_t len, HubStatus* out) {
  if (type_of(b, len) != HUB_STATUS) return false;
  HubStatus s;
  s.seq = seq_of(b);
  s.n = b[6];
  size_t p = kHeader + 1;
  for (int i = 0; i < s.n; i++, p += kStateLen) {
    HubState& h = s.hubs[i];
    h.hub = b[p];
    const uint8_t f = b[p + 1];
    h.connected = f & 1;
    h.knob_took_over = f & 2;
    if ((f >> 2) > AUTO) return false;
    h.mode = Mode(f >> 2);
    h.knob = int8_t(b[p + 2]);
    h.effective = int8_t(b[p + 3]);
    h.power = int8_t(b[p + 4]);
    h.battery_mv = uint16_t(b[p + 5] | (b[p + 6] << 8));
    if (h.hub < 1 || h.hub > kMaxHubs || !speed_ok(h.knob) || !speed_ok(h.effective) ||
        !speed_ok(h.power))
      return false;
  }
  *out = s;
  return true;
}

}  // namespace trainlink
