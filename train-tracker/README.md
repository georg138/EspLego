# train-tracker

Firmware for an **M5Stack CoreS3** that rides on a LEGO train and watches its
own gyro. The long-term goal is to learn the track layout from the pattern of
curves (LEGO R40 and BlueBrixx R56 curve pieces, both 22.5 deg; manual switches
whose diverging branch starts with a 22.5 deg R40 kink; no magnets or markers)
and to tell where the train is. Plain PlatformIO + Arduino + M5Unified, no
ESPHome, nothing shared with the rest of this repo. MIT licensed.

**This is Phase 1: record IMU data and show, on the device's own screen,
whether curves, R40 vs R56 and the switch kink are clearly detectable.** Learning
the layout and the position (phases 2-4) come only if the numbers below say go.

## Build, test, flash

Uses the PlatformIO already in the repo venv. Run from `train-tracker/`.

```sh
export SSL_CERT_FILE=$(../.venv/bin/python -m certifi)   # only if downloads fail with SSL errors
export REQUESTS_CA_BUNDLE=$SSL_CERT_FILE

../.venv/bin/pio test -e native          # host unit tests (pure C++ in lib/tracking)
../.venv/bin/pio run -e cores3           # build the firmware
../.venv/bin/pio run -e cores3 -t upload # flash over USB
../.venv/bin/pio device monitor          # serial console (USB CDC)
```

### Wi-Fi and OTA

Copy `include/secrets.h.example` to `include/secrets.h` (gitignored) and fill in
the Wi-Fi credentials, a hostname per train (`esplego-tracker-1`, ...) and an
OTA password (`ota_auth.py` passes it to the upload). Flash that once over USB;
after that:

```sh
../.venv/bin/pio run -e cores3-ota -t upload                 # esplego-tracker-1.local
../.venv/bin/pio run -e cores3-ota -t upload --upload-port esplego-tracker-2.local
```

A dot on the LIVE button shows the state: yellow = connecting, green = OTA
ready (the IP is printed on the serial console). During an upload the screen
shows the progress, a running SD recording is stopped and IMU sampling pauses.
Without `secrets.h` the firmware builds with Wi-Fi off (USB flashing only).

If the upload ends with "No response from device", the macOS firewall is
blocking the device's connection back to the Mac: allow the venv's Python
(System Settings > Network > Firewall > Options, or `socketfilterfw --add`).
If `.local` does not resolve, pass the IP with `--upload-port`.

### Recordings over Wi-Fi

Once Wi-Fi is up, `http://esplego-tracker-1.local/` (or the IP from the LIVE
screen) lists the `run_NNN.csv` files with download and delete. For scripts:

```sh
curl http://esplego-tracker-1.local/list.txt            # "name size" per line
curl -O http://esplego-tracker-1.local/run_004.csv
for f in $(curl -s http://esplego-tracker-1.local/list.txt | cut -d' ' -f1); do
  curl -sO http://esplego-tracker-1.local/$f; done          # all of them
```

The file being recorded is not offered (409 until it is stopped). A request
keeps the tracker awake for 10 s after it ends, but it has to be awake to start
one (touch it, or keep USB attached).

### RFID2 + servo test (TEST screen)

- **M5Stack Unit RFID2** (WS1850S, I2C 0x28) on **Port A** (red). Polled every
  20 ms; the same tag within 1 s counts as one pass. TEST shows the last UID
  (green for 1 s after a read), its age, passes, distinct tags and the four
  reads before; every pass is also logged on the serial console.
- **M5Stack Servo Kit 180 deg** through the kit's Grove-to-servo adapter on
  **Port B** (signal on the yellow line = the port's out pin, GPIO9; 5 V
  from the port, switched on at boot). A / B move to the two switch positions (A/B -5/+5 adjust and store
  them), SWEEP runs 0 -> 180 -> 0. The pulse stops 1 s after the last move.
  Pulse range `Settings::servo_min_us` / `servo_max_us` (500 / 2500 us).
- **TAG>SV**: each tag pass flips the servo between A and B (any screen), the
  "train passes a tag, the switch throws" idea.
- Reading a tag or moving the servo counts as activity (no sleep).

### Sleep and power-off

Standing still with nothing going on, it goes to deep sleep after 2 min and
switches itself off after 5 min (both counted from the last activity; 30 s
before sleeping a "SLEEP in .. s" box appears). Activity = moving, touching
the screen, recording, a replay, an OTA upload, or USB power attached (so it
never sleeps on the bench). While asleep a **touch** wakes it (a normal boot;
the power button does not reach the ESP32 on the CoreS3). Once off, the
**power button** turns it on. It also switches off at 3 % battery. Asleep or
off it is not on Wi-Fi: wake it before an OTA upload. Times are
`Settings::sleep_min` / `off_min` (NVS, 0 = never).

The header shows the battery (AXP2101 gauge: %, `+` while charging; the REC
screen adds the voltage). At 15 % and below it turns red and the whole screen
gets a blinking red frame.

## What is where

- `lib/tracking/` pure C++17, no Arduino: `yaw_filter` (bias calibration while
  parked, smoothing, heading), `segmenter` (straight / left / right, 22.5 deg
  rounding, kink flag, R40 vs R56), `lap_stats` (per-lap sequence, heading error,
  kink counts), `pipeline` (the chain of the three, used for live **and** replay),
  `spsc_ring`. Unit-tested on the host with simulated ovals.
- `src/imu_task` BMI270 sampling at 200 Hz in its own task; `src/sdlog` CSV
  recording and replay; `src/ui` the screens; `src/settings` NVS-stored thresholds; `src/net` Wi-Fi + OTA
  (ESP-NOW reporting to the controller comes here in phase 4).

## Screens

Five buttons along the bottom edge.

- **LIVE** yaw-rate graph of the last 10 s with the curve enter/exit
  thresholds (red dashed), heading as a compass needle plus number, current
  state S/L/R with R40/R56 tag and live angle while in a curve, calibration
  status (bias, "STATIONARY" / "moving", yaw axis picked from gravity).
  Bottom right, the sideways accel the radius comes from: `side` (smoothed,
  baseline removed; signed and cyan once the lateral axis is learned, + =
  toward a left curve's centre), `base` (the straight's tilt/offset baseline),
  and what R40 / R56 would give at the current turn rate (omega^2 * R). In a
  curve, `side` should sit near one of the two.
- **SEGS** most recent segments, newest first: type, angle rounded to 22.5 deg,
  radius tag, duration, mean rate, KINK marker. A tag with `?` (e.g. `R40?`)
  means only one turn-rate cluster has been seen recently, so R40 is just the
  default, not a measurement.
- **LAP** lap mark button (or auto lap at 360 deg of heading; MODE button),
  sequence of the current and last lap, heading error, kinks detected vs
  expected (set expected with +/-), running totals and a GO / NO GO verdict.
- **REC** start/stop recording to microSD (`run_NNN.csv`), SD status and free
  space, file picker, replay at 1x/4x/16x, RESET (clears heading, segments,
  laps), and +/- for curve enter / exit / min duration (stored in NVS, loaded at
  boot). While a replay is loaded, LIVE/SEGS/LAP show the replayed run under a
  red **REPLAY** banner and live samples are ignored; press STOP to go back to live.
  The SD card occasionally fails a write: the recorder keeps the last 64 KB in
  memory, reopens the file and rewrites what did not reach the card. REC then
  shows `SD retry N`; `gap N` means data was lost anyway.

R40 vs R56: each curve's radius is measured from the centripetal
acceleration (`lib/tracking/radius_est`): a least-squares fit of
sideways accel = R x turn rate^2 over the curve, so fast-turning samples count
most and curve entries/exits hardly at all, minus the straight's baseline to
cancel floor tilt. On real cars it reads high (they lean out in curves:
run_004 at 0.8 m/s gave R40 41 cm / R56 60 cm, run_006 at 0.5 m/s 48 / 55),
so the tag is relative: when the valid curves of the last 40 s spread by more
than 10 %, the lower group is R40 and each curve pools with its own group. With
only one radius in that window it falls back to the 38 cm split (R40 = 32 cm,
R56 = 44.8 cm), corrected by the scale learned from the last two-radius
stretch, and shows `?` unless clearly away from it. So the first R40 curves of a
run before any R56 one may be wrong. SEGS shows the pooled value in cm (white;
grey = too slow to trust, then the turn-rate comparison decides). Needs speed:
reliable from about 0.3 m/s in the simulator, off below 20 deg/s turn rate.

A curve also ends when the turn rate dips below 20 % of its own mean, since
the short straight between two curves often never gets below the exit
threshold at speed. A single straight piece between two curves the same way is
shorter than the car, so there the rate only dips to ~20 % of the curve's peak:
falling below 30 % of the peak and climbing back above 60 % splits the curve at
the lowest point. One-piece curves (switch kinks) are too short for a steady
radius fit, so they never set the R40/R56 split. Recordings carry a `#cal,` line (gyro bias + gravity at REC
time), so a replay of a run that starts moving at once still calibrates. The
regression tests replay `test/data/run_004.csv` and `run_006.csv` (the layout
180 deg R56, S, 90 deg R40, S, 90 deg R40, S, left turns) and `run_016.csv` /
`run_017.csv` (the same layout the other way round, 0.35 / 0.65 m/s), and
`run_018.csv` (90 deg R40, one straight piece, 90 deg R40, S, 180 deg R56, S,
through a switch's diverging branch, an R40 piece straightening it, one
straight piece) and `run_019.csv` (the straight piece before the straightening
R40 instead), and check every curve.

Sequence notation: `S` straight, `L4` = left curve of 4 pieces (4 x 22.5 deg),
`R1k` = right curve of 1 piece flagged as a possible switch kink, `w` suffix =
wide (R56), e.g. `S L8 S R1k L7w`.

## Phase 1 test runs

Mount the device (see below), power it, **hold the train still for ~1.5 s**
until LIVE says STATIONARY (the gyro bias is measured then; nothing is
integrated before that). Then, for each of these layouts, at **three speeds**
(slow, medium, fast; note them), record a run:

1. R40 oval (only LEGO R40 curves)
2. R56 oval (only BlueBrixx R56 curves)
3. mixed lap (R40 and R56 curves in one lap)
4. a switch in both positions (straight and diverging), several passes each

Procedure per run: REC > start, tap LAP MARK at one fixed reference point on
the track each time the train passes it (the first tap starts lap 1), at least
5 laps, then stop REC. Set the expected number of kinks per lap on the LAP
screen first (for a lap through a switch that takes the diverging branch: 1).
You can also evaluate live without recording, and later replay the files at 4x
or 16x to try other thresholds without driving again.

## Reading the go / no-go numbers (LAP screen)

- **Kinks %** = detected kinks / expected kinks over all closed laps (a lap with
  more detections than expected does not raise it). Go: **> 95 %**.
- **Hdg err** = mean over laps of the distance of the lap's accumulated heading
  from the nearest multiple of 360 deg. Go: **< 10 deg per lap**. This number is
  only meaningful with manual lap marks: in AUTO mode the lap ends at 360 deg by
  construction, so there it shows how far the pieces' raw angles are from whole
  22.5 deg steps instead.
- Also check on SEGS: curves come out as whole pieces (8 per half oval...),
  R40 and R56 curves get different tags in the mixed lap (ratio ~1.4 in turn
  rate at equal speed), and the switch's diverging branch shows a 1-piece KINK.
- The radius tag compares a curve's mean rate with the other curves of the last
  ~40 s, so it needs both radii in that window and a roughly constant speed.

If the numbers are bad, first try the thresholds on REC (replay again after each
change), then the mounting, before giving up on the approach.

## Mounting

- Flat (screen up or down is fine, the yaw axis is picked from gravity at
  standstill, but it must not tilt while driving) and **stiff**: a wobbling
  mount smears the yaw rate and adds noise. Tape/clamp rather than rubber.
- As far as practical away from the motors' vibration; the train must be
  parked (motors off) for the first calibration second.
- Re-calibration happens automatically every time the train stands still for 1 s.

## Not verified on hardware yet

The firmware has been compiled and the algorithms unit-tested, but not run on a
CoreS3: the BMI270 rate registers written in `imu_task.cpp` (200 Hz, performance
mode), the `M5.Imu` units (g, deg/s), SD + LCD sharing SPI pins (guarded by one
mutex), touch coordinates and the screen layouts. Check that LIVE shows ~200 Hz,
that standing still reads STATIONARY with a small bias, and that turning the
device by hand by 90 deg reads 90 deg +-3.
