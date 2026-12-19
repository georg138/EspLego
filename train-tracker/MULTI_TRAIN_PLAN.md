# Several trains, one coordinator (map, control, schedules)

Start with milestone 1 (existing hardware only); the phases after it are the long-term plan.

## Context
Today a CoreS3 rides on one train and does everything itself: IMU, mapping, locating and the UI.
The user wants:
- up to 4 trains, each carrying only a cheap IMU node that streams raw IMU data: a Waveshare ESP32-S3-Matrix (€9.90 at BerryBase; ESP32-S3 + QMI8658C IMU, 25×25 mm);
- a stationary CoreS3 coordinator that runs the tracking for every train, shows them all on one map, drives switch servos and runs schedules;
- remote speed control and collision avoidance, sent over ESP-NOW to the knob controller (the same ESP32 board, rewritten without ESPHome: phase 3b), which keeps the BLE links, knobs and power scaling.

Branch `train-tracking`. New code lives under `train-tracker/` (it becomes the home of all three ESP-NOW endpoints) and `esphome/`.

## Architecture
```
S3-Matrix x4 --ESP-NOW (IMU batches)--> CoreS3 coordinator --ESP-NOW (speed/mode)--> knob controller (same ESP32 board, PlatformIO) --BLE--> hubs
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

## Milestone 1 (now): one CoreS3 = tracker + coordinator, speed via the knob controller

**Status 2026-12-06:** M1–M5 written, host-tested and building (trainlink
f664298, controller 30bcc08, CoreS3 drive 7a7019d, station 8da74be).
On hardware so far (controller flashed by USB, then OTA verified; tracker
flashed by OTA):
- The controller finds the AP channel (6) by an active scan probing for the
  SSID. The SSID is hidden, so a plain scan never lists it.
- CoreS3 → controller ESP-NOW Speed at 5 Hz, delivery counted from seq gaps:
  - BLE off: 100 %. BLE on, not scanning: 100 %.
  - BLE scanning continuously: 35–60 % (whatever the window, 32–160 of 256;
    coex "prefer Wi-Fi" no help).
  - Fix: scan in 500 ms bursts every 3 s, only while a hub is missing. 86 %
    with every hub missing (worst case), gaps ≤ ~0.5 s; no scanning once all
    hubs are connected.

Open:
- with hubs on: discovery with burst scans, delivery with 4–5 links, more
  than 3 links;
- controller → CoreS3 HubStatus (MAP drive strip);
- the parity list and the on-layout checks below.
Only the existing hardware: the CoreS3 riding on the train (as today) and the ESP32 knob controller. No new boards, no servos, no train nodes. The CoreS3 locates its own train, as now, and sets that train's speed through the knob controller.

```
CoreS3 on the train (tracker + coordinator) --ESP-NOW Speed--> knob controller (ESP32, PlatformIO) --BLE--> hub
                                            <--ESP-NOW HubStatus--
```
The tracker stays `env:cores3`. The multi-train `Fleet` (phase 1), the train nodes (phase 2), collision avoidance, servos and schedules come after this milestone.

### M1. Link packets (`train-tracker/lib/link/`, host-tested)
- **`Speed`** (CoreS3 → controller, 5 Hz and on change):
  - magic/version, seq, hub (1–5);
  - mode (manual/auto), target (−100..100), cap (0..100, 100 = none).
- **`HubStatus`** (controller → broadcast, 2 Hz, per connected hub):
  - hub, connected, mode, knob request;
  - effective request, power %, battery V, "knob took over" flag.
- Encode/decode with bounds and magic checks; tests for round trips and rejected garbage.

### M2. Knob controller without ESPHome (phase 3b below, same board and wiring)
- **First, the spike:** NimBLE to the hubs (2 for now, 5 if available) + Wi-Fi STA + ESP-NOW on the classic ESP32. Measure motor latency and BLE drops, then build the rest of 3b.
- **Parity on the dev board**, then ESPHome is kept only as the fallback.

### M3. ESP-NOW speed in the controller (phase 4 below, controller part)
- **Speed control:** `control::Motor::set_auto(target, cap)`. A knob turn or press takes over (manual).
- **Safety:** silence longer than 1.5 s in auto or with a cap → brake.
- **Pairing:** `HubStatus` is broadcast; `Speed` is accepted only from the CoreS3 MAC in `secrets.h` (or, if unset, from the first sender, remembered in NVS).
- **No deep sleep** while a coordinator is in auto for any hub.

### M4. CoreS3: link and DRIVE controls
- **`src/link.{h,cpp}`:**
  - ESP-NOW started once Wi-Fi STA is connected (`src/net.cpp`), so it runs on the AP's channel; `WiFi.setSleep(false)`.
  - Sends `Speed` and receives `HubStatus` into a small state struct read by the UI.
- **Settings** (`src/settings.{h,cpp}`): `hub` (1–5, which hub this train is), and `cruise` (auto speed).
- **DRIVE controls** on the MAP screen (`src/ui.cpp` `draw_map`):
  - a bottom strip with − / STOP / + / AUTO;
  - target speed and effective speed, hub battery and link state;
  - "KNOB" when the knob has taken over.
  - MANUAL means the CoreS3 sends no target (knob only); AUTO means the CoreS3 drives.
- **Standby** (`src/standby.cpp`): no sleep while the link is up and the train is in AUTO or moving.

### M5. Use the position: stop at a station
- **Station:** on a frozen layout, a long press on MAP sets a station at the nearest track point (`GraphLocator::nearest`). Saved with the layout (`Pipeline::save_layout` text: a `station x y hdg` line).
- **Distance to the station:** along the track ahead, on the route the train is located on (`located_route()`, the route map's elements), in a new pure helper in `lib/tracking/` (host-tested on the run 22 layout).
- **Speed model, learned while driving in AUTO:**
  - cm/s per % of target, from `curve_speed_cms` against the effective request in `HubStatus`;
  - the stopping distance at a given speed, measured from STOP until the train stands (`yaw.stationary()`).
- **AUTO with a station:**
  - cruise; when the stopping distance plus a margin reaches the remaining distance, ramp the target down;
  - stop, wait T s (setting, default 10 s), go on;
  - log the stop error (cm) to tune.
  - Only while the locator is sure; when unsure, keep cruising and don't stop.

### Milestone 1 verification
- `pio test -e native` (train-tracker and controller) passes; `pio run -e cores3` and the controller build.
- **Spike numbers:** latency, BLE drops.
- **Parity list on the dev board.**
- **On the layout:**
  - AUTO + slider move the train;
  - a knob turn takes over and the CoreS3 shows KNOB;
  - switching the CoreS3 off in AUTO stops the train within 1.5 s.
- **With a station set:** 10 laps with a stop each, stop error reported (aim ±10 cm); unsure moments don't cause stops.

## Milestone 1b: AUTO screen, stops before switches

**Status 2026-12-06:** written, host-tested (56 tests: stops in order split,
trail, station on a simulated loop, none twice; run 22 switch distance counts
down, split and trail ends reached), `cores3` builds. Not run on the layout yet.

The user's request: a new coordinator screen with automatic controls, e.g. stop
before a switch, then continue. Decided:
- two toggles, SPLIT (facing switches, entered at the points end) and TRAIL
  (trailing switches, entered at an exit);
- continue after a wait time;
- a new 7th nav tab AUTO.

The station stays (set and cleared by a long press on MAP) and becomes one
more stop kind next to the switches.

### 1b.1 Distance to the next switch (`lib/tracking/graph_locator.{h,cpp}`)
`distance_to_switch(sign, max_cm, split, trail, skip_node, *d, *node)`:
- The same depth-first walk as `distance_to`, from the best hypothesis.
- A walk leaving a run segment (`sw < 0`) at a node `sw*3+port` hits a switch:
  - port 0 is a split (facing), 1/2 a trail (trailing);
  - the distance is the walk's `acc` at that end.
- Counted only when that kind is enabled and the node is not `skip_node`.
  Nearest over all branches wins, as for the station.
- A train already inside a switch segment ignores that switch.

### 1b.2 Next stop (`lib/tracking/pipeline.{h,cpp}`)
`next_stop(const StopRules&, int skip_key, *d, *key)`:
- `StopRules`: `station`, `split`, `trail` (bool) and `gap_cm` (default 10 cm):
  a switch stop point lies `gap_cm` before the switch end, so the train
  stands clear of it.
- Returns the nearest enabled stop ahead: the station (key 1000, via
  `station_distance`) or a switch (key = its node), with `d` already reduced
  by `gap_cm` for switches.
- Only while the locator is sure, as the station is now.

### 1b.3 Stop program (`lib/tracking/station_stop.{h,cpp}`, pure)
Generalise `StationStop` (keeping its learned coasting) to a stop target with
a key and a wait per stop:
- `update(dt, have, d, key, wait_s, stationary, cruise)`.
- Re-arming: after WAIT, the served key is skipped (passed to `next_stop` as
  `skip_key`) until the train is past it: the stop is no longer found ahead
  within `rearm_cm`, or a different key is nearest for 40 cm. This replaces
  the "|d| > 40 cm" re-arm, which fails when two stops are close together.
- While approaching and stopping, the stop is held (not switched to another
  one that comes into view).
- Implemented as `StopProgram` (`lib/tracking/stop_program.{h,cpp}`) over a
  `StopSource` interface that `Pipeline` implements; tests drive it on a
  simulated loop.

### 1b.4 Settings (`src/settings.{h,cpp}`, NVS)
- `auto_station`, `auto_split`, `auto_trail` (bool);
- `wait_station_s` (10), `wait_switch_s` (5), `stop_gap_cm` (10);
- `cruise` (existing).

### 1b.5 Drive (`src/drive.{h,cpp}`)
- `station_program()` becomes `program()`: AUTO and not held and not replay,
  with any rule on (and for the station: one set).
- `drive::loop` feeds `next_stop` into the stop program. It also exposes for
  the screen: the next stop (kind, switch number, distance), state, wait left,
  stops served, last stop error and learned coasting.

### 1b.6 AUTO screen (`src/ui.cpp`, new `S_AUTO`, nav "AUTO" as the 7th tab, 45 px each)
- **Top row:** H# (hub), AUTO on/off, STOP (same actions as the MAP drive strip).
- **Cruise:** − value + (speed %).
- **Toggles:** STATION (greyed until a station is set on MAP), SPLIT, TRAIL.
- **Waits:** switch wait − s +, station wait − s +; gap − cm +.
- **Status:**
  - state (CRUISE / APPROACH / STOPPING / WAIT 3 s);
  - next stop ("switch 2 split 84 cm", "station 120 cm", "unsure");
  - target → effective %; stops served, last error, learned coasting;
  - link, hub and battery as on the MAP strip, KNOB when the knob took over.
- The MAP drive strip stays; its status text shows the same program state.

### 1b verification
- **Host tests (`pio test -e native`):**
  - `distance_to_switch` on the run 22 layout: falls steadily towards each
    switch, split and trail found at the right switches.
  - Simulated drive (like `test_station_stop_learns_coasting`) with
    split/trail on: one stop before each enabled switch per lap, waits, goes
    on, no double stops, no stop while unsure.
  - The existing tests pass.
- `pio run -e cores3` builds.
- **On the layout:** SPLIT on, cruise 30 %: the train stops before every
  facing switch, waits the set time and drives on; TRAIL the same for
  trailing ones; stop errors shown and shrinking as coasting is learned.

## Milestone 1c: the speed setting drives the locating (speed model, learned)

**Status 2026-12-06:** written, host-tested (60 tests; simulated slow-down
and 3 s stop: locator 1.8 cm off with the setting, 39.7 cm without; model
learned 38.9 cm/s at 40 % from the curves), `cores3` builds. Not on the
layout yet. Forgetting follows a 20 % change within ~20 curves (0.9 kept).

### Context
The locator (`GraphLocator::update`) and the new-track dead reckoning
(`NewTrack::update`) move the train along the map with one speed:
`Pipeline::curve_speed_cms_`.
- It is measured only at the end of each curve, from the steady turn rate
  × radius, and multiplied by 1.12 on straights
  (`lib/tracking/pipeline.cpp`, around `gloc.update`).
- When AUTO changes the speed (the stop ramp to a 15 % crawl, a stop, a
  restart, another cruise), the position runs on at the old speed until the
  next curve. That is worst exactly where it matters: the approach to a stop.
- In AUTO, though, the coordinator knows the speed it set. Turned into cm/s by
  a per-train model, that gives the speed at once.
- The model is learned automatically: every curve gives a measured speed
  paired with the setting it ran at. A CAL run on the AUTO screen drives
  curves at several settings to cover the range quickly.

**2026-12-07, battery voltage:** the model learns by the voltage at the
motor, not the bare setting. `HubStatus` gets a second layout
(`HUB_STATUS2`, 10 bytes per hub; the old one still decodes) with the power
map `power_lo`/`power_hi` (port A's power at request 1 and 100, battery
scaling included); `trainlink::power_for` is the one mapping both sides use,
`trainlink::motor_level` = |power| x battery V as % of 9 V. `set_drive(known,
pct, level)`: a new setting restarts the steady time, the level drifting
with the battery does not. Saved models are version 2 (old ones dropped).
Host test: learned at 9 V, at 5.5 V (scaling saturated) the level model is
exact, the setting model 10-16 % fast. Needs the controller and the CoreS3
flashed (the CoreS3 first: it reads both layouts).

**2026-12-07, simulated switch stops** (`test_auto_stops_at_switch_simulated`):
the figure 8 learned, then AUTO with TRAIL stops, true speed 1.1 x % - 6
with 0.6 s lag. With the setting: 12 stops, map position still while
standing (0.04 cm), along-track error 2.3 cm slowing and stopping, 3.3 cm
accelerating (2.9 cruising the same stretch), stood 6-11 cm before the
switch (aim 10). By the last curve's speed alone the map runs on 130 cm
while standing (until the stillness is detected), and the locator gets lost.

**2026-12-07, the CoreS3 maps and sends raw power** (user's choice): the
controller reports the hub's raw min/max and full-battery voltage
(`HubStatus2`, 12 bytes per hub); the CoreS3 maps its request onto them and
scales for the battery itself (`trainlink::power_for_request`, as the
controller does) and sends the motor power (`Speed` mode `POWER`, applied as
is; a knob taking over continues from the request it stands for). CAL steps
raw powers at 10/40/70/100 % of min..max; the model is by motor voltage
(power x battery). The crawl before a stop is the minimum power (request 1).
The AUTO screen sets min/max (`Limits` packet, saved by the controller like
a held-knob adjustment).

### 1c.1 `SpeedModel` (`lib/tracking/speed_model.{h,cpp}`, pure, host-tested)
- **`learn(pct, v_cms)`:** one curve at a steady setting, its measured speed.
  - Weighted least squares v = k·pct + c, with forgetting (0.9 per sample)
    so a draining battery or a new train is followed.
  - Settings closer than 15 % together: proportional fit v = k·pct (c = 0).
- **`predict(pct)`:** max(0, k·|pct| + c).
- **`ready()`:** at least 3 samples.
- **`save`/`load`:** as text, so the model can be kept per hub.
- **Lag:** `step(dt, pct)` filters the setting first-order (τ 0.6 s, a
  param), because the train takes time to speed up and to brake;
  `speed_now()` returns the filtered speed.

### 1c.2 Pipeline (`lib/tracking/pipeline.{h,cpp}`)
- **`set_drive(bool known, int pct)`:** the speed setting the hub runs at
  now. In AUTO it is our target; else the hub's effective request from
  `HubStatus`; unknown when not linked.
- **In `feed`:** with the drive known and the model ready, the locator and
  NewTrack get `model.speed_now()`, × the straight factor on straights as
  now. Else `curve_speed_cms_`, as today. Replays without drive data are
  unchanged, so the existing tests stay as they are.
- **Learning:** at each finished non-kink curve with `rate_steady_dps > 0`,
  if the setting was steady over the curve and the second before it
  (min == max of the settings seen, kept as the curve's start time and the
  last change), then `model.learn(pct, v)`, with v as computed today for
  `curve_speed_cms_`.
- **Stationary:** with the drive known and the setting 0 for longer than τ,
  speed 0.

### 1c.3 CoreS3 (`src/drive.cpp`, `src/settings.cpp`, `src/sdlog.cpp`, `src/ui.cpp`)
- **`drive::loop`:** `g_pipe.set_drive(...)` every loop (not during a
  replay; a replay feeds its own, below).
- **Model per hub:** saved in NVS (`spd<hub>`), loaded when the hub is
  chosen, saved after every 5 samples.
- **Recordings:** `#drv,<t_us>,<pct>` lines whenever the setting changes.
  Replay feeds them through `set_drive`, so recordings make host tests with
  speed changes. Old files have none.
- **AUTO screen:**
  - a line "speed 0.92 cm/s/% −6 (n 7)", or "speed: learning";
  - **CAL:** AUTO with stops paused drives 25, 40, 55 and 70 %, holding each
    until 2 curves were learned at it (shows "CAL 40% 1/2"), then back to
    the cruise speed. Any knob, STOP or AUTO tap ends it.
  - **CLR SPD:** forgets the model (a long press, like the map's CLEAR
    confirm).

### 1c verification
- **Host tests:**
  - `SpeedModel`: samples at 3 settings with noise give k and c within
    5 %; samples at one setting give the proportional fit; forgetting
    follows a 20 % slower train within ~20 samples.
  - **CarSim** (`test/test_tracking/car_sim.h`; its `speed_cms` can be
    changed from `each`): on the run 22 figure 8 layout (or the oval),
    drive at 40 %, drop to 15 % on a straight and stop, restart. With
    `set_drive` the locator's distance error at the stop is under 10 cm;
    without it, larger (the test prints both).
  - Replays of runs 22, 26 and 27 unchanged (no drive data).
- `pio run -e cores3` builds.
- **On the layout:** CAL on the AUTO screen gives a model; then AUTO with
  station stops shows a smaller stop error than before (`last error` on the
  AUTO screen). A recording with `#drv` lines replays to the same stops.

## Status 2026-12-13: a second train on the existing parts (Phase 1 slice + a StickS3 node)

Written and host-tested, building (`cores3`, `sticks3`, controller); **nothing flashed or run on
hardware** (the StickS3 had not arrived). This implements a slice of phases 0, 1 and 2 with the
M5Stack StickS3 (ESP32-S3-PICO-1-N8R8, BMI270) as the train node instead of the S3-Matrix:
- **Packets** (`lib/trainlink`): `Imu` (8 samples, the previous batch repeated, scales in the
  header; 243 B), `NodeStatus` (1 Hz, with the stillness calibration), `Beacon` (CoreS3 ->
  broadcast, 1 Hz), `ImuReassembler` (dedupe by seq, recovers a lost packet from the next one's
  prev, counts lost batches). The knob controller ignores them.
- **Fleet** (`lib/tracking/fleet.*`): two `Pipeline`s on one `TrackLayout`; `Pipeline` refers to
  a layout it may not own (default: its own, one train behaves as before). A lap found by either
  train relinks the other's locator and NewTrack. Layout text gets an optional `gyro2` line.
  Host tests: run 22 (A) + run 33 (B, 30 s later): the layout is learned once (3 routes), B is
  located 2 s after its start (alone: 45 s), both trains' laps and segments equal their solo
  runs; run 33 + run 27 join into the figure 8; save/load/reset.
- **Node firmware** (`src/node/`, env `sticks3`, M5Unified): 200 Hz like the CoreS3, ESP-NOW
  unicast to the CoreS3 found by its beacon, channel from a directed AP scan or channel hopping,
  OTA by a button hold, display off, deep sleep when still.
- **CoreS3:** receives train B (`src/nodes`), MAP draws both, INFO screen, `/api/state` `trains`,
  recordings with `#b` rows. Speed control is still train A's only.

**CPU numbers (Phase 0): to measure on the device.** The INFO screen shows `feed()` mean/max
microseconds per train and the load in % of one core (budget: 5 ms per sample per train at 200
Hz). Measure with A and B both running, over a lap that adds to the layout (the max spikes at
`layout.add`), then fill in here. The pure ESP-NOW receive + reassembly runs in the Wi-Fi task.

Open items:
- Everything on hardware: node BMI270 address/axes, the packet loss at 25 pkt/s next to the
  controller link and Wi-Fi, the node's clock drift against the CoreS3's (only differences are
  used), the node's real battery life and the deep-sleep current (PMIC), `qio` flash on the
  StickS3 board definition (no official PlatformIO board yet).
- More than one node (`nodes` takes node 1 only, `Fleet::kTrains` is 2).
- Per-train calibration of what `gyro2` stores (only the scale); the station stays with
  train A.
- Standby: the CoreS3 stays awake while train B moves, but a pairing/authentication beyond "first
  MAC wins" is not there.
- The plan's Waveshare ESP32-S3-Matrix node and phases 2a, 3, 3b, 5-7 are unchanged.

## Status 2026-12-16: two trains taking turns at the crossing

Written, host-tested and building; **not run on hardware** (the StickS3 is not here yet). How to use
it: README, "Two trains taking turns".
- `lib/tracking`: a locator can be told its train's loop (`GraphLocator::set_loop`), is started from
  a known place (`place_on`) and notices the train leaving the loop. The speed model takes curve radii
  from the map; the station stop coasts by time, so a stop from any speed is learned at once.
- `lib/coord`: crossings from the map, the rule (N trains, M crossings), start and faults.
- `src/drive`: a `Train` per hub (AUTO, stops, CAL, model, limits), then the pair on top.
- Simulated: 30 crossings at each of four speed pairs, waiting nose 8-13 cm before the crossing; B's
  packets lost, its node restarting, knob takeover, hand push, wrong switch, wrong way round, both
  silent. The rule alone with 3 and 4 trains on layouts with several crossings.

To do on hardware, in this order:
1. One train: **A + TEST B**. Measure nose to switch at each stop, and that A restarts.
2. StickS3: B by knob, packet loss and place on MAP; `feed()` times on INFO.
3. CAL for B's hub, 2 TRAINS at cruise 30, then faster; then provoke the faults.

For a third train: `Fleet::kTrains` and its named pipelines, the single node in `src/nodes`, the
`gyro2` / `#b` / `#drvb` formats, the A/B selector. Several trains on one loop need blocks (phase 5).

## Status 2026-12-19: the map from a photo

Written and host-tested (synthetic photos: from above, tilted 15 deg, dim and noisy at 10 deg);
**not yet tried on a real photo of the layout**. How to use it: README, "A map from a photo".
- `lib/tracking/piece_fit`: LEGO pieces fitted to a drawn closed loop (dynamic programming over
  the heading, then small swaps checked in position; scale searched), switch S-bends only at
  marked points. `photo_layout`: the loops as a frozen layout, marked `photo 1`, no gyro line.
- `lib/photo`: track mask (colour groups after evening out the light, or the user's samples and
  brush), centre line, camera tilt and scale from the track's width, switches, drivable loops;
  beside forks the centre line is bridged and does not count in the fit.
- Web UI: Map tab "From a photo" with corrections, `POST /api/photo/map`, Save as layout, then
  the existing Push to device. The device shows "from photo" until a train has driven on it.

To do: one real photo of the figure 8 (whole layout, from high up) as `test/data/photo_fig8.jpg`
with a host test against the learned map; tune the colour step and the width scale on it.
Then push it, drive one lap, and compare the stops before the switches with the learned map.

## Later phases (after milestone 1; commit after each; order 0 → 1 → 3 → 3b → 4 → 2/2a → 5 → 6 → 7, see phase 3 test modes)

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

### 2. Train node firmware (Waveshare ESP32-S3-Matrix, QMI8658C)
- New env `s3matrix` in `train-tracker/platformio.ini` (board `esp32-s3-devkitc-1`, 4 MB flash, 2 MB PSRAM), with `build_src_filter = +<node/>`. New `src/node/`:
  - **`qmi8658.{h,cpp}`**: a small own I2C driver.
    - Reset, then 6DOF mode with gyro and accel at 224.2 Hz, the nearest rate to 200 Hz. The pipeline uses timestamps, so the exact rate doesn't matter.
    - Gyro ±512 dps: an R40 at 40 cm/s is about 70 dps, which leaves headroom for bumps with finer resolution than the CoreS3's ±2000.
    - Accel ±4 g.
    - Read through the FIFO, or on data-ready by polling its status register, the same scheme as `src/imu_task.cpp`.
    - No hidden offsets; bias stays with the coordinator's `YawFilter`.
  - **An `Imu` interface:** `begin`/`read(Sample)`. The QMI8658 driver now, a BMI270 one later (the CoreS3 code as reference) if the QMI8658 disappoints.
  - Batching into `link::Imu`, ESP-NOW unicast to the coordinator.
  - Finding the coordinator: the MAC learned from its broadcast `Beacon`, then remembered in NVS.
  - Wi-Fi STA + ArduinoOTA as in `src/net.cpp` (hostname `esplego-node-<mac4>`).
  - **LED matrix:** one dim pixel for link status, the rest off. A lit matrix heats the board, and gyro bias drifts with temperature.
- **Axes:** the board may be mounted in any orientation. The coordinator's `YawFilter` already finds the vertical axis from gravity, as on the CoreS3 (screen up or down); check this for edge mounting too.
- Power: always on in this phase (see C). Sleep on long stillness comes later.

### 2a. IMU check before buying more (one board)
- Mount the S3-Matrix and the CoreS3 on the same car and record the same run with both: the node streams to a second CoreS3 or a laptop logger, the CoreS3 records itself.
- Replay both through the pipeline (host tests). Compare:
  - gyro noise and bias drift while standing still and over 10 min;
  - curves recognised and their radius;
  - lap closure;
  - the learned gyro scale.
- **Pass:** the same layout comes out, and on a saved layout it is located like the CoreS3. Otherwise fall back to a BMI270 board (Atom Matrix v1.1 €19.00 / AtomS3R €20.50).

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
- **Test modes (no train boards needed; build flags of `env:coordinator`):**
  - **Own IMU as train 0 (loopback):** the CoreS3 rides on a train. `src/imu_task.cpp` samples are packed into `link::Imu` packets and pushed straight into train 0's receive path (decode, dedupe by seq, ring), the radio skipped. Everything after that runs as with real nodes. Option: drop or repeat packets on purpose to test loss handling.
  - **Recordings as virtual trains:** up to 3 recorded runs (REC screen: "add as train") are fed as trains 1–3 in real time alongside the live train. Tests MAP with several dots, the train selector, the CPU load of 4 pipelines (phase 0 on the device), and phase 5 against virtual trains. Only runs recorded on the current layout fit it.
  - **A second CoreS3 as a train node:** `env:cores3-node` builds the phase 2 node firmware for the CoreS3's BMI270, streaming over ESP-NOW. Tests the real radio link (loss, repeated batches, gaps, beacon/pairing) before the S3-Matrix boards arrive.
  - Speed commands (phase 4) work from the moving CoreS3 too; servos (phase 6) need it stationary.
  - These modes let phase 3 come before phase 2: order 0 → 1 → 3 (loopback + recordings) → 4 → 2/2a.

### 3b. Knob controller without ESPHome (same ESP32 board and wiring)
Plain PlatformIO/Arduino firmware replaces ESPHome on the existing knob controller, so phase 4 is written once, in C++, sharing `lib/link/` with the CoreS3. No Home Assistant, no web UI: remote control comes from the coordinator and the knobs.
- **Project:** new `controller/` PlatformIO project at the repo root, board `esp32dev`, with `lib_extra_dirs = ../train-tracker/lib` for `link/`. The ESPHome configs stay as the fallback until the new firmware matches them on the dev board, then are retired.
- **`controller/lib/lwp3/`:**
  - `lwp3_protocol.{h,cpp}` moved over unchanged: it is plain C++, your own clean-room code.
  - **A new `Hub` class on NimBLE-Arduino** (central, 5 connections plus scan; NimBLE uses less RAM than ESPHome's Bluedroid stack):
    - connect by MAC, find the LWP3 characteristic, subscribe, parse Hub Attached I/O;
    - write motor commands, re-sent until the hub's feedback confirms them;
    - brake (127) on stop;
    - read the hub's voltage sensor;
    - reconnect with backoff; zero the motor when it disconnects.
- **`controller/lib/control/` (pure C++, host-tested with Unity, like `train-tracker/test`):**
  - `Motor`: the speed mapping from `lwp3_motor_number.cpp` (0 stays 0; 1..100 maps onto min..max power; % of `battery_full_voltage`, scaled up as the battery drains).
  - Held-knob min/max adjust, saved and restored unless the configured values changed.
  - The headlight mode for port B.
  - Auto/cap/timeout (phase 4).
  - `Knob`: encoder steps; press = stop; long presses (Knob 1 3 s: couple/uncouple all hubs; Knob 2 3 s: stop all); hold + turn Knob 2/3 to adjust that train's min/max with the train previewing it.
  - LED patterns (status, battery); the Duplo stall reset (`esphome/hub1-stall.yaml`).
  - The behaviour is taken from `esphome/controls.yaml`, `knob-package.yaml`, `hub-package.yaml` and `hub1-stall.yaml` (≈630 lines of YAML/lambdas). Each rule becomes a test.
- **`controller/src/`:**
  - GPIO per `docs/gpio_pinout.md`: 4 KY-040 knobs on RTC pins wired active-high, status LEDs.
  - Deep sleep after inactivity with EXT1 `ANY_HIGH` wake on all 12 knob lines, battery sense, no sleep while a hub is moving.
  - Preferences (NVS) for min/max; ArduinoOTA; serial log.
  - `include/config.h`: hub MACs, min/max power, battery_full_v, light ports. Secrets in a gitignored `secrets.h`, as in the tracker.
- **LEGO remotes:** ported later. They are compile-tested only in ESPHome and disabled in the dev config.
- **Parity check before retiring ESPHome:** the README's "What it does" list, item by item, on the dev board.

### 4. Speed over ESP-NOW to the knob controller
- **Transport:** ESP-NOW in the new controller firmware, using `lib/link/` directly (`Speed` in, `HubStatus` out); the coordinator's MAC is in `secrets.h`.
- **Per-hub control in `control::Motor`:**
  - New `set_auto(target, cap)`.
  - Effective request = auto ? min(target, cap) : min(knob request, cap).
  - Turning or pressing the knob drops the hub back to manual (knob wins), and the coordinator sees that in `HubStatus`.
- **Safety:**
  - With a cap set or the hub in auto mode, a coordinator silence longer than 1.5 s stops that hub (brake).
  - Manual mode without a cap keeps running, as today.
  - Host-tested.
- **Status:** `HubStatus` every 500 ms: requested and effective speed, connected, battery.
- **Early spike, at the start of 3b:** classic ESP32 with NimBLE (5 hub links) + Wi-Fi + ESP-NOW. Check that motor latency stays under 300 ms and that BLE doesn't drop.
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
  - `src/servo.cpp`
- **Train node:** new `src/node/` (`qmi8658.{h,cpp}`, `main.cpp`).
- **Build and docs:** `platformio.ini` (envs `s3matrix`, `coordinator`); README and HOWTO.
- **Knob controller (new PlatformIO project `controller/`):**
  - `lib/lwp3/` (from `external_components/lwp3_hub/lwp3_protocol.{h,cpp}`, plus a new NimBLE `Hub`)
  - `lib/control/` (`Motor`, `Knob`, auto/cap/timeout), `test/`
  - `src/main.cpp`, `include/config.h`, `include/secrets.h.example`
  - ESPHome (`esphome/`, `external_components/`): kept as the fallback, retired after the parity check; then `AGENTS.md`/README updated

## Verification
- **Every phase:**
  - `pio test -e native` passes;
  - `pio run -e cores3 -e coordinator -e s3matrix` builds;
  - from phase 3b: `pio test -e native` and `pio run -e esp32dev` in `controller/`.
- **Phase 0:** feed time measured on the device, numbers reported.
- **Phase 2a:** the IMU comparison above.
- **Phase 3 test modes:** the CoreS3 on a train in loopback learns and locates as the standalone tracker does (same run, same result); with 2 recordings added, MAP shows 3 dots and the frame time stays under budget; a second CoreS3 node streams with loss < 1%.
- **Phase 2/3:**
  - one S3-Matrix on a train: the coordinator shows rate ≈200 Hz and loss < 1%;
  - MAP learns the layout like the onboard tracker did;
  - a recording replays to the same result.
- **Phase 3b:**
  - host tests for every rule taken from the YAML;
  - the spike numbers;
  - the parity list on the dev board (knobs, long presses, min/max adjust and restore, LEDs, battery scaling, brake, stall reset, sleep and wake on a knob, OTA).
- **Phase 4:**
  - the slider moves the train;
  - a knob turn takes over;
  - powering off the coordinator while a train is in AUTO stops that train within 1.5 s.
- **Phase 5:** host sim tests; then two trains on one loop at different speeds, and the faster one keeps its distance.
- **Phase 6/7:** the servo throws on SWITCH; a shuttle schedule runs 10 cycles unattended.

## Alternatives to decide on

### A. Radio link: train node → coordinator
| | A1: ESP-NOW (as planned above) | A2: BLE |
|---|---|---|
| Bandwidth (≈3 KB/s per train, 4 trains) | fine, 25 packets/s × 230 B | fine: 4 connections on the S3 (max 9), notifications every 10–15 ms |
| Loss | a few retries, then dropped; the plan repeats each batch once | link layer retransmits; no loss while connected |
| Node power | Wi-Fi power save must be off: ≈100 mA or more | ≈30–50 mA |
| Setup | every device a Wi-Fi station on the AP's channel | pairing by MAC, no Wi-Fi network needed |
| Node OTA | ArduinoOTA over Wi-Fi, as today | Wi-Fi off normally; the coordinator sends "OTA mode", the node joins Wi-Fi for ArduinoOTA (BLE OTA is slow and would need writing) |
| Coordinator radio | ESP-NOW only | BLE central (4 nodes) + Wi-Fi/ESP-NOW to the controller, sharing one radio by time-slicing: measure |
| Range | larger | 10–20 m indoors, enough |

If A2 is chosen:
- In `link::Imu`, drop the repeated previous batch; BLE resends lost packets itself.
- The node becomes a NimBLE peripheral with one notify characteristic, and the coordinator a central that connects to known MACs.
- Phase 0 also measures the BLE + ESP-NOW coexistence on the CoreS3.

### B. Link: coordinator → knob controller (rewritten without ESPHome, phase 3b)
- **B1: ESP-NOW (recommended, as planned).** The controller's Wi-Fi is on anyway, so it leaves the BLE side alone. Both ends are on mains power.
- **B2: BLE.** Advised against: the controller already holds 5 hub connections plus scanning, and the scan window had to be tuned for dropouts. A dropped link stops trains in AUTO.
- **B3: HTTP to the ESPHome web_server REST API.** Dropped together with ESPHome (phase 3b).

- **B4: Coordinator owns the hubs; the knob controller becomes a knob remote.** For later, if B1 proves unreliable or schedules mean the coordinator drives most of the time.
  - Coordinator → hubs over BLE (NimBLE-Arduino). Reuse `external_components/lwp3_hub/lwp3_protocol.{h,cpp}`, which is plain C++ (check the license split first: the files under `external_components/` are GPLv3).
  - After phase 3b this is mostly moving `controller/lib/lwp3` and `lib/control` onto the CoreS3.
  - The knob controller keeps its knobs, LEDs and battery with deep sleep, and sends knob turns/presses to the coordinator over ESP-NOW. Its hub links go.
  - Gains: one place for speed and safety (collision caps act directly on the hubs, nothing to arbitrate between devices); exact power known for the speed model. A lost remote link is harmless.
  - Costs: rework of proven code; the coordinator's one radio carries BLE to 5 hubs + ESP-NOW from 4 nodes + Wi-Fi next to 4 pipelines (measure).
  - Moving the knobs onto the CoreS3 is not planned: 12 knob lines need an I/O expander, and it loses the handheld remote.

### C. Powering the train node (5 V via USB-C or the 5V pin)
- **C1: From the LEGO hub's port output.**
  - The circuit: port pins 1/2 at 100% (≈9 V from 6×AA) → bridge rectifier → ≈100 µF → buck converter to 5 V (Mini-360/MP1584) → the node's 5 V. It draws ≈60–90 mA at 9 V.
  - The adapter must present the ID of the LEGO light (88005) on pins 5/6, otherwise the hub doesn't power the port. Measure an original first.
  - Costs the port: on the City hub, port B (the headlight). The headlight could hang off the 5 V through a resistor and stay always on.
  - Node and hub switch off together.
  - Not possible on the Duplo base, which has no ports.
  - The hub's 3.3 V sensor pin (pin 4): the voltage fits (the S3-Matrix's 3V3 pin bypasses its regulator), but it is meant for LEGO sensors, probably a few tens of mA; no published limit.
    - With Wi-Fi/ESP-NOW (≈100 mA average, 300–350 mA bursts): brownouts.
    - With BLE only (A2: ≈40–60 mA, bursts ≈100–130 mA): maybe, with 470–1000 µF on 3V3.
    - Test first: is pin 4 live without a recognised device on the ID pins? Does it hold 3.3 V into 33 Ω (≈100 mA) briefly?
- **C2: A USB power bank in a wagon** (lipstick size, ≈2600 mAh). Needs an "always on"/low-current mode, or it switches off below ≈50 mA.
- **C3: A small LiPo + a 5 V boost board** (the S3-Matrix has no charger). Needs soldering; M5Stack's battery bases don't fit this board.

### D. Train board (chosen: Waveshare ESP32-S3-Matrix)
BerryBase prices, 2026-12:

| Board | IMU | Price | Note |
|---|---|---|---|
| **Waveshare ESP32-S3-Matrix** (chosen) | QMI8658C | €9.90 | Cheapest. Different IMU from the CoreS3: phase 2a. |
| M5Stack Atom Matrix v1.1 | BMI270 | €19.00 | Fallback, same IMU as the CoreS3; classic ESP32. Older versions have the MPU6886. |
| M5Stack AtomS3R | BMI270 + BMM150 | €20.50 | Fallback, same IMU; ESP32-S3. |
| M5Stack M5Capsule | BMI270 | €24.90 | 250 mAh battery built in. |
| Seeed XIAO ESP32-C3 + IMU breakout | — | €7.90 + breakout | Soldering. BerryBase's cheap breakouts are MPU6050 (noisier). |

### E. Smaller open points
- Sleep/wake of the nodes (on stillness, or commanded by the coordinator).
- Straight-length factor (×1.12) per train; per-node calibration may be needed.
