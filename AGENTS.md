# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

An ESPHome device (ESP32) that drives multiple LEGO Powered Up train hubs
over Bluetooth LE, implementing the LEGO Wireless Protocol v3 (LWP3) as a
custom ESPHome `external_component` (`external_components/lwp3_hub/`) on top
of ESPHome's native `ble_client`. See `PLAN.md` for the full architecture
rationale (why a custom component instead of porting an existing Arduino
library) and build history; `README.md` for current feature/status summary.

## Commands

All commands run from the repo root unless noted. Requires the project venv:

```sh
source .venv/bin/activate
```

If this is a fresh checkout, create it first: `python3 -m venv .venv && source .venv/bin/activate && pip install esphome`.

**Validate a config** (fast, no compile):
```sh
esphome config esphome/train-controller-dev.yaml
```

**Compile** (the real test — there is no other test suite in this repo; a
clean compile against the real ESP-IDF toolchain is how every change here
gets verified):
```sh
esphome compile esphome/train-controller-dev.yaml
```

**Flash + watch logs** (requires real hardware connected):
```sh
esphome run esphome/train-controller-dev.yaml
```

Two top-level configs:
- `esphome/train-controller-dev.yaml` — the active single-board dev/bring-up
  config (currently 5 hubs (hub1/hub5 are mutually exclusive alternatives sharing knob 1 and its status LED; remotes disabled) + 4 rotary encoder knobs + status LEDs + deep sleep).
  This is the one that gets changed and tested first.
- `esphome/train-controller.yaml` — the full 5-hub build (same controls via
  `esphome/controls.yaml`), using
  `esphome/hub-package.yaml` as a reusable per-hub template via
  `packages:`/`vars:`. Features get backported here once confirmed in the
  dev config (see "Dev config vs full config" below).

**SSL cert errors during compile** (`CERTIFICATE_VERIFY_FAILED` downloading
PlatformIO packages): set `SSL_CERT_FILE`/`REQUESTS_CA_BUNDLE` to a cert
bundle containing public CA roots before compiling:
```sh
export SSL_CERT_FILE=$(python3 -m certifi)
export REQUESTS_CA_BUNDLE=$SSL_CERT_FILE
```

**Build cache**: `esphome/.esphome/` holds CMake/Ninja's incremental build
state. Leave it in place between compiles — deleting it forces a full
ESP-IDF framework rebuild (1000+ steps) instead of an incremental one. It's
already gitignored.

**Secrets**: `esphome/secrets.yaml` (gitignored; copy from
`esphome/secrets.yaml.example`) must live next to the YAML configs — ESPHome
resolves `!secret` relative to the config file's directory, not the repo
root.

**`train-tracker/`** is a separate, non-ESPHome firmware (PlatformIO +
Arduino + M5Unified, M5Stack CoreS3; on-train IMU position tracking, MIT).
Work from inside that directory with the same venv's `pio`
(`.venv/bin/pio`): `pio test -e native` runs the host unit tests of the pure
C++ in `lib/tracking/`, `pio run -e cores3` builds the firmware. See
`train-tracker/README.md`.

## Architecture

### `external_components/lwp3_hub/` — the custom component

- `lwp3_protocol.{h,cpp}`: pure LWP3 byte encode/decode (message framing,
  motor power, Duplo speaker sounds, Hub Attached I/O parsing). No
  ESPHome/BLE includes — written fresh against LEGO's public protocol docs,
  not ported from any reference implementation (licensing — see below).
- `lwp3_hub.{h,cpp}`: `LWP3Hub` class, one instance per physical hub,
  extends `ble_client::BLEClientNode` + `Component`. Lifecycle: connect
  (handled by ESPHome's `ble_client`) → discover the LWP3 GATT
  service/characteristic → subscribe to notify → parse Hub Attached I/O to
  learn live port topology → accept writes → encode Port Output Command.
  **Important**: the characteristic handle is cached once at
  `ESP_GATTC_SEARCH_CMPL_EVT` and reused for all later writes via
  `esp_ble_gattc_write_char()` directly — do not call `get_characteristic()`
  again later, since ESPHome releases its GATT cache once every registered
  `BLEClientNode` reaches `ESTABLISHED`, after which it returns `nullptr`.
- `number/` and `button/` subdirectories: ESPHome platform implementations
  (`LWP3MotorNumber`, `LWP3SoundButton`), each `Parented<LWP3Hub>`, calling
  back into the hub instance rather than touching BLE directly.
- `LWP3MotorNumber::control()` maps requests statelessly onto the motor's
  `min_power`: 0 stays 0 and any nonzero request 1..100 maps linearly onto
  `min_power`..cap (sign kept), so a motor that needs a minimum power to move
  (Duplo: 50) never sits in a dead zone and no direction tracking is needed.
  The cap is `max_power` (70); holding a knob button and turning Knob 2/3 changes that train's
  min/max at runtime (`set_power_limits()`, `adjust_held` in controls.yaml); the
  values are saved to flash (ESPHome preferences) and restored at boot unless the
  configured min_power/max_power changed since; while adjusting, the train runs at the min/max being set
  (`preview_power()`) until the button is released (`end_preview()`). Both `min_power` and `max_power` are % of the
  hub's `battery_full_voltage`: the hub reads its own voltage sensor (io type
  0x0014) and `LWP3Hub::scaled_power()` raises the PWM as the battery drains
  (re-sent via `refresh()`), so a given request keeps giving the same motor
  voltage. Without a known voltage they are plain PWM %. Button stops BRAKE (power 127) via `brake()`; motor
  commands are re-sent until the hub's command feedback confirms them.
  The number publishes the REQUESTED speed, not the mapped power. (An older
  direction-aware lift/snap deadband was replaced because it made the absolute
  knob stutter.) With `light: true` the port is a headlight instead (on/off
  from "was a nonzero speed requested", plus a manual brightness override).

### YAML structure

- `esphome/common/base.yaml`: shared `esphome:`/`esp32:`/`wifi:`/`api:`/
  `ota:`/`web_server:` — included by every top-level config via `packages:`.
- `esphome/common/ble_base.yaml`: `esp32_ble_tracker:`/`esp32_ble:`. Scan
  parameters are deliberately low-duty-cycle passive scanning
  (`active: false`; currently `window: 100ms` of a `160ms` interval, temporarily
  raised from `30ms`/`320ms` while debugging hubs that were never discovered —
  lower it again if connections drop) — a defaulted
  window auto-raises to match the interval (100% duty continuous active
  scanning) once Wi-Fi is configured, which competes for radio time with
  maintaining multiple live `ble_client` connections and was an observed
  cause of flaky BLE drops.
- `esphome/common/safety.yaml`: the global "Stop All Trains" switch (full
  config only); it runs the `stop_all` script from `controls.yaml`.
- `esphome/hub-package.yaml`: reusable per-hub block (`ble_client` +
  `lwp3_hub` + per-port `number`), parametrized via substitutions
  (`hub_id`, `hub_mac`, `hub_name`, `min_power_a`, `min_power_b`, `max_power_a`,
  `battery_full_v`, `light_b`). Hub-specific
  extras that aren't generic across all hubs (e.g. one hub's Duplo speaker
  sound buttons) don't belong in this shared template — add them as a
  one-off block in the top-level config instead, targeting that hub's
  `lwp3_hub_id` directly.
- `esphome/hub1-stall.yaml`: Hub 1's Duplo speedometer sensor and stall reset,
  included by both top-level configs (Hub 1 must be the Duplo base; Hub 5 has
  no speedometer entity).
- Physical GPIO wiring (rotary encoder, buttons, status LEDs, battery
  sensor, deep sleep wake pin, inactivity timer) lives only in
  `esphome/controls.yaml`, which both top-level configs include — never in
  `hub-package.yaml`, since it's board-specific, not something that can be
  parametrized per virtual hub. See `docs/gpio_pinout.md` for the current
  pin map. Per-knob blocks live in `knob-package.yaml` (instantiated 4x from
  `controls.yaml`). Both configs must define hubs `hub1`..`hub5` (ids
  `hubN_ble`, `hubN_port_a/b`) and the `battery_low_v` substitution.
  Hub 1/Hub 5 exclusivity (`!extend` on `hub1_ble`/`hub5_ble` in the full
  config) is declared per top-level config, not in `controls.yaml`.

### Dev config vs full config

`train-controller-dev.yaml` is where new hub hardware gets brought up and
tested first (single board, fast iteration). Once a hub's quirks are
confirmed (which port is the motor, whether it needs `min_power`, whether it
has extra hardware like a speaker), that gets merged into
`train-controller.yaml`/`hub-package.yaml` via the `min_power_a`/
`min_power_b` substitution overrides and any one-off blocks — see how Hub 1
(Duplo Train Base, `min_power_a: "50"`, 5 sound buttons) differs from Hubs
2-4 (plain Powered Up Train Hub, `min_power_a: "10"` default) in
`train-controller.yaml`.

### Licensing

The combined `LICENSE` mirrors ESPHome's own split: `.c`/`.cpp`/`.h`/`.hpp`/
`.tcc`/`.ino` files under `external_components/` are GPLv3 (they derive from
ESPHome's own GPLv3-licensed C++ runtime classes — `Component`,
`ble_client::BLEClientNode`, `number::Number`, `button::Button`); everything
else (YAML, Python codegen/schema files, docs) is MIT. Don't port code from
`esp32_PoweredUp`, `legoino`, or similar reference implementations — they're
either unlicensed or the point of this project is a clean-room implementation
against LEGO's publicly-documented protocol.

### ESP32 hardware quirks worth knowing

- Reusing one GPIO across two components requires `allow_other_uses:
  true` on **every** config that references that pin, or ESPHome's pin
  validator rejects it with "Pin N is used in multiple places". (Not
  `ignore_pin_validation_error` — that flag is for a different, unrelated
  validation check.)
- Classic ESP32 (`esp32dev`) only supports `ANY_HIGH` or `ALL_LOW` for
  multi-pin deep-sleep wake (`esp32_ext1_wakeup`) — `ANY_LOW` is
  newer-chip-only, so the pins must be active-high. The knobs are wired
  active-high by swapping the KY-040's power pins (module `+` to GND, module
  GND to 3.3V): the module's own resistors become pull-downs and its onboard
  debounce keeps working, so rotation and buttons read cleanly (verified with
  `esphome/knob-test.yaml`). All 12 knob lines (CLK/DT/SW, all RTC pins; hub status LEDs
  were moved to non-RTC pins to make room) are the EXT1 `ANY_HIGH` wake set, so
  turning or pressing any knob wakes the device with no extra parts. Leaving `+` open while tying the common to 3.3V instead is what
  gave noisy readings earlier - don't do that (see `docs/gpio_pinout.md`).
- GPIO34-39 are input-only (no internal pull resistor) — fine for pure
  inputs (encoder/button lines) because the KY-040 module supplies its own
  pull-downs, not usable for outputs (LEDs) or with an internal pull.
