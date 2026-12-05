# Several trains, one stationary coordinator (map, control, schedules)

## Context
Today a CoreS3 rides on one train and does everything itself: IMU, mapping, locating and the UI.
The user wants:
- up to 4 trains, each carrying only a cheap IMU node (M5Stack AtomS3R: ESP32-S3 + BMI270, the same IMU as the CoreS3) that streams raw IMU data;
- a stationary CoreS3 coordinator that runs the tracking for every train, shows them all on one map, drives switch servos and runs schedules;
- remote speed control and collision avoidance, sent over ESP-NOW to the ESPHome controller, which keeps the BLE links, knobs and power scaling.

Branch `train-tracking`. New code lives under `train-tracker/` (it becomes the home of all three ESP-NOW endpoints) and `esphome/`.

## Architecture
```
AtomS3R x4 --ESP-NOW (IMU batches)--> CoreS3 coordinator --ESP-NOW (speed/mode)--> ESPHome controller --BLE--> hubs
                                       |  per train: Pipeline (shared layout)       <-- status (speed, connected, battery)
                                       |  servos (switches), MAP/TRAINS/SCHED UI
```
- **Radio:**
  - Everything uses ESP-NOW on the Wi-Fi AP's channel. Every device stays a Wi-Fi station, which fixes the channel and still allows OTA.
  - Wi-Fi power save is off (`WiFi.setSleep(false)`); power save drops ESP-NOW frames.
- **Packets** (≤250 B: the Arduino core is IDF 4.4, ESP-NOW v1). They live in a pure C++ lib `lib/link/` that is host-tested:
  - `Imu`: node id, seq, then 8 samples. Each sample is int16 gyro xyz, int16 accel xyz and a uint16 µs delta, about 14 B per sample. Each packet also repeats the previous 8 samples, so one lost packet costs nothing. That is about 230 B at 25 packets/s per train.
  - `Hello`/`Status` (node → coordinator, 1 Hz): battery, rate, dropped.
  - `Speed` (coordinator → controller, 5 Hz and on change): per hub, mode (manual/auto), target speed and cap.
  - `HubStatus` (controller → coordinator, 2 Hz): requested speed, effective speed, connected, battery.
  - `Servo` is internal; the servos are wired to the coordinator.

## Phases (commit after each)

### 0. Measure: can one CoreS3 run 4 pipelines at 200 Hz?
- Time `Pipeline::feed()` on the device (esp_timer around feed, mean/max shown on the INFO screen) during a replay of run 22.
- Budget: 4 × 200 Hz × feed ≤ about 50% of one core, so feed must average ≤ 600 µs.
- If it doesn't fit:
  - decimate to 100 Hz on the node (average pairs);
  - or run the heavy parts (layout rebuild, recheck) only on lap events. They already are; only `gloc.update` and `fresh.update` run every sample, so profile those.

### 1. Shared layout, several trains in the library (host-tested)
- Split `Pipeline` (`lib/tracking/pipeline.{h,cpp}`):
  - `Pipeline` stays per train (yaw, seg, radius, lapfind, map, gloc, fresh, locate, gyro scale).
  - The `TrackLayout` it uses becomes a pointer to a shared layout, owned by a new `Fleet` class (`lib/tracking/fleet.{h,cpp}`).
- `Fleet`:
  - `trains[4]`, `layout`, `version`, `frozen`.
  - `feed(train, Sample)`.
  - A lap found by any train → `layout.add` → `gloc.set_graph` and `fresh.recheck` on **all** trains.
- Save and load:
  - `save()`/`load()`: the existing text format, plus `train <id> <gyro scale> <laps>` lines keyed by node MAC.
  - Reuse `Pipeline::save_layout`/`load_layout`, moving the layout part to `Fleet`.
- The standalone tracker (`env:cores3`) becomes a `Fleet` with one train fed by the onboard IMU. Behaviour is unchanged; all 49 tests must still pass.
- New tests (`test/test_tracking`):
  - two replays fed interleaved as two trains: run 22, plus run 16 or 18 time-shifted;
  - the layout is learned once, both trains are located, and neither disturbs the other;
  - a lap from train B adds a route train A then locates on.

### 2. Train node firmware (AtomS3R)
- New env `atoms3r` in `train-tracker/platformio.ini` with `build_src_filter = +<node/>`. New `src/node/main.cpp`:
  - BMI270 at 200 Hz, configured as in `src/imu_task.cpp`. Factor the register setup into a shared helper.
  - Batching into `link::Imu`, ESP-NOW unicast to the coordinator.
  - Finding the coordinator: the MAC learned from its broadcast `Beacon`, then remembered in NVS.
  - The LED shows link/no-link; Wi-Fi STA + ArduinoOTA as in `src/net.cpp` (hostname `esplego-node-<mac4>`).
- Power: always on in this phase. A 5 V power bank or a LiPo base, to be chosen by the user. Sleep on long stillness comes later.

### 3. Coordinator firmware (CoreS3, new env `coordinator`)
- **Receiving:**
  - The ESP-NOW receive callback decodes into one `SpscRing<Sample>` per train (`lib/tracking/spsc_ring.h`), dropping duplicates by seq.
  - The main loop feeds `Fleet`, using the node's timestamps.
  - A gap longer than 0.2 s is fed as a gap; `YawFilter` must not integrate across it, so this needs a check plus a test.
- **Trains:**
  - New nodes appear on a **TRAINS** screen: MAC, rate, loss, battery.
  - Assign a hub (1–5), a name and a colour there; persist the assignment in `/trains.txt` (`sdlog::write_text`).
- **Recording/replay:**
  - Record all trains into one `run_NNN.csv` with a train column.
  - Replay feeds the `Fleet` the same way, so the recordings make the host tests for phases 5–6.
- **MAP:**
  - The existing `draw_map` (`src/ui.cpp`), with one dot per train in its colour and its name/speed beside it.
  - The FREEZE and RESET logic moves to `Fleet`.
- The existing screens (YAW/SEG/LAP…) get a train selector (◀ name ▶) and show that train's `Pipeline`.

### 4. Speed over ESP-NOW to the ESPHome controller
- **Transport:**
  - `esphome/common/espnow.yaml` uses ESPHome's `espnow:` component (present in 2026.9), with `on_receive` running a lambda that decodes `Speed`.
  - The packet layout is shared as a small header `external_components/lwp3_hub/espnow_link.h`, a plain struct mirror of `lib/link/`.
- **Per-hub control in `LWP3MotorNumber`:**
  - New `set_auto(target, cap)`.
  - Effective request = auto ? min(target, cap) : min(knob request, cap).
  - Turning or pressing the knob drops the hub back to manual (knob wins), and the coordinator sees that in `HubStatus`.
- **Safety:**
  - With a cap set or the hub in auto mode, a coordinator silence longer than 1.5 s stops that hub (`brake()`).
  - Manual mode without a cap keeps running, as today.
- **Status:** `HubStatus` is sent every 500 ms (interval) to the coordinator's MAC (a `peers:` entry from secrets).
- **Early spike, before the rest of this phase:** classic ESP32 with 5 BLE links + Wi-Fi + ESP-NOW. Check that motor latency stays under 300 ms and that BLE doesn't drop.
- **UI:** the coordinator's TRAINS screen gets a speed slider, STOP and AUTO/MANUAL per train, plus STOP ALL.

### 5. Collision avoidance (pure C++ `lib/coord/`, host-tested)
- **Path ahead:**
  - From `GraphLocator`, the train's edge and position along it.
  - Following switches by their known servo state (phase 6).
  - Before that, and for any unknown switch, both branches are taken (conservative).
- **Distance to the next train:** along that path to another train's position, also against an oncoming train on the same edge.
- **Speed cap:**
  - stop distance = v²/(2·a_brake) + margin (40 cm + train length);
  - cap = speed that stops before the gap;
  - `v` comes from `curve_speed`, and power→speed is learned per train from `HubStatus`;
  - a cap of 0 → brake.
- **Uncertainty:** a train whose locator is unsure blocks its last sure edge plus its neighbours.
- **Tests:** two simulated trains on the oval or figure 8 from the recorded IMU streams; the gap never drops below the margin, and no deadlock with 2 trains on one loop.

### 6. Switch servos at the coordinator
- **Hardware:**
  - PCA9685 16-channel servo board on Port A (I2C). This replaces the single Grove PWM servo of `src/servo.cpp`, which gets a channel parameter.
  - Up to 8 switches.
- **Teaching (SWITCH screen):** tap a switch node on MAP, pick a servo channel, set the A/B angles. Persist the mapping in `/switches.txt`.
- **Use:**
  - The switch state goes to `GraphLocator` as a hint: prefer that branch, which helps locating.
  - It also feeds the path-ahead of phase 5.
  - The servo is not thrown while a train is within 30 cm of the switch.

### 7. Schedules
- **Stations:** tap a point on MAP to set a station, persisted in `/stations.txt`.
- **A schedule per train** is a list of steps: drive to station S (setting the switches on the way), wait T s, set speed, repeat. They are edited on a SCHED screen (preset templates: shuttle A↔B, loop with stop at S).
- **Execution:**
  - A per-train state machine in `lib/coord/schedule.{h,cpp}` (host-tested), sending targets through phase 4.
  - Phase 5 caps always apply.
  - Braking into a station: target speed ramps down over the last stop distance.

## Critical files
- **Library:**
  - `lib/tracking/pipeline.{h,cpp}`
  - new `lib/tracking/fleet.{h,cpp}`
  - new `lib/link/`
  - new `lib/coord/`
- **CoreS3 firmware:**
  - `src/main.cpp` and `src/ui.cpp` (coordinator mode, train selector, TRAINS/SWITCH/SCHED screens)
  - `src/imu_task.cpp` (shared BMI270 setup)
  - `src/servo.cpp`
- **Train node:** new `src/node/`.
- **Build and docs:** `platformio.ini` (envs `atoms3r`, `coordinator`); README and HOWTO.
- **ESPHome controller:**
  - `external_components/lwp3_hub/number/lwp3_motor_number.{h,cpp}` (auto/cap/timeout)
  - new `esphome/common/espnow.yaml`, included by both top-level configs
  - `esphome/secrets.yaml.example` (coordinator MAC)

## Verification
- **Every phase:**
  - `pio test -e native` passes;
  - `pio run -e cores3 -e coordinator -e atoms3r` builds;
  - `esphome compile esphome/train-controller-dev.yaml`.
- **Phase 0:** feed time measured on the device, numbers reported.
- **Phase 2/3:**
  - one AtomS3R on a train: the coordinator shows rate ≈200 Hz and loss < 1%;
  - MAP learns the layout like the onboard tracker did;
  - a recording replays to the same result.
- **Phase 4:**
  - the slider moves the train;
  - a knob turn takes over;
  - powering off the coordinator while a train is in AUTO stops that train within 1.5 s.
- **Phase 5:** host sim tests; then two trains on one loop at different speeds, and the faster one keeps its distance.
- **Phase 6/7:** the servo throws on SWITCH; a shuttle schedule runs 10 cycles unattended.

## Open (to decide while building)
- Power for the AtomS3R on the train (power bank vs LiPo base), and sleep/wake.
- Straight-length factor (×1.12) per train; per-node calibration may be needed.
