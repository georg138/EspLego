# train-tracker

Firmware for an **M5Stack CoreS3** that rides on a LEGO train and watches its
own gyro. The long-term goal is to learn the track layout from the pattern of
curves (LEGO R40 and BlueBrixx R56 curve pieces, both 22.5 deg; manual switches
whose diverging branch starts with a 22.5 deg R40 kink; no magnets or markers)
and to tell where the train is. Plain PlatformIO + Arduino + M5Unified, no
ESPHome, nothing shared with the rest of this repo. MIT licensed.

Setting up a new layout (which pieces and shapes work): [HOWTO.md](HOWTO.md).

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
curl http://esplego-tracker-1.local/layout.txt          # the saved map (read-only)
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

### Driving the train (MAP, knob controller over ESP-NOW)

With `include/secrets.h` (Wi-Fi), MAP gets a strip above its footer that drives
this train through the knob controller (`../controller`, the ESPHome-free
firmware), over ESP-NOW on the Wi-Fi channel:

- **H2**: which hub this train is (tap cycles 1..5; saved).
- **AUTO**: the tracker drives, starting from the current speed; **-** / **+**
  change the target by 5, **STOP** sets 0 (all switch to AUTO).
- Text: `target>effective %` in AUTO, `knob N%` otherwise, the hub battery,
  `no controller` / `hub N off`.
- A knob turn or press on the controller takes the train back: AUTO drops,
  `KNOB` shows for a few seconds.
- If the tracker stops sending (switched off, out of range) for 1.5 s while in
  AUTO, the controller brakes the train. It does not sleep while in AUTO.

The controller is found from its status broadcast; nothing to pair.

**Station:** on a frozen layout, a **long press** on the map puts a station
(green square) on the nearest track; a long press on it removes it. It is saved
with the layout. In AUTO the train then runs a program: cruise at the cruise
speed (**-**/**+** change it, saved), slow to a crawl over the last 60 cm, cut
the power where it coasts to the station (learned from each stop: the error is
the distance left at standstill), wait 10 s (`WAIT 7s`), go on. Only while the
locator is sure (unsure while approaching: it cruises on and tries next lap).
At switches the nearest branch counts, so put the station away from switches.
**STOP** holds the train at 0; the AUTO button then reads **GO**: one press drives
on at the cruise speed (pressed while driving it switches AUTO off).

**AUTO screen (stops):** which stops the program makes, and how:
- **STATION** (greyed until one is set on MAP), **SPLIT** (before every switch
  the train enters at its points end, where the route divides), **TRAIL**
  (before every switch it enters at an exit, where routes merge). Saved.
- **speed** (cruise %), **gap** (how far before the switch end it stands,
  10 cm), **wait sw** (5 s), **wait st** (10 s).
- The state (`CRUISE`, `APPROACH`, `STOPPING`, `WAIT 3s`), the next stop
  (`sw2 split 84cm`, `station 120cm`), stops made, the last stop error and the
  learned coasting distance. The drive strip (H, -, STOP, +, AUTO) is the same
  as on MAP.
- **min**/**max**: the hub's motor power range (% of the full battery), the
  same the held knobs adjust. Sent to the controller and saved there.

**AUTO drives the motor power:** the controller reports the hub's min/max,
full-battery voltage and battery voltage, so the tracker maps its request
(speed %, the stop ramp) onto min..max and raises it as the battery drains,
exactly as the controller would for a knob, and sends the resulting motor
power (POWER mode); the controller applies it as is. The crawl before a stop
is the minimum power (request 1). With an older controller (no min/max) it
sends the request (AUTO) and crawls at 15 %.

**Speed model:** while the controller is linked, the tracker knows the
speed setting the hub runs at (AUTO's target, else the knob's effective
request). It knows the motor power for it (what it sends in AUTO, what the
controller reports otherwise) and the battery voltage, so it turns the
setting into the voltage at the motor (power x battery). Every curve driven at a steady setting (unchanged since a
second before it) pairs that voltage with the speed the curve gives (steady
turn rate x radius), and a fit v = k x voltage + c (recent curves weigh more)
learns the train. So a battery drained past what the controller's scaling
makes up for, or a changed min/max, is followed at once (with an older
controller, without min/max, the bare setting stands in). Once it has 3 curves the locator moves the train by the
setting at once (lagged 0.6 s, as the train speeds up and brakes), not by
the last curve's speed. So slowing, stopping and restarting on a straight
no longer put the train too far along the map (simulated: 1.8 cm off after a
slow-down and a 3 s stop, 39.7 cm with the last curve's speed). The AUTO
screen shows `speed 8.4cm/s/V -6 n7 5.1V in use` (cm/s per motor volt,
offset, curves, the motor voltage now). 

**Moved by hand:** when the hub is connected, the power is 0 and the train has
stood still, a longer movement (2.5 s) or a turn (5 deg) can only be a push by
hand. The position is then unsure, and nothing from the push goes into the map,
the laps or the speed model. When the motor runs again the train is looked for
on the whole track (simulated: sure again after 0.6-0.9 m, 1-4 cm off). With
the hub off or not linked the power is not known, so this cannot tell: press
FREEZE first. Choose the right hub (H#) too: another, standing hub's 0 would
make every lap look pushed.

**CAL** drives raw motor powers at
10, 40, 70 and 100 % of the way from min to max (not battery-scaled: the
model has the battery voltage; `CAL 52% power 1/2`; 25/40/55/70 % requests
with an older controller), stops paused, each until 2 curves were learned at it, then cruises
on (STOP, AUTO or a knob ends it); **CLR** (twice) forgets the model. It is
kept per hub in flash. Recordings carry the setting as
`#drv,<t>,<known>,<pct>,<level>` lines (level: motor voltage as % of 9 V), which replays (on the device and in the host tests) feed back.

All stops share the coasting learned at each stop. After a stop that stop is
skipped until the train is past it, so two stops close together both count.
Only while the locator is sure.

### Second train: StickS3 node (train B)

An **M5Stack StickS3** (ESP32-S3-PICO-1-N8R8, BMI270, 250 mAh) on a second
train streams its raw IMU over ESP-NOW; the CoreS3 keeps riding train A with
its own IMU and tracks **both** on one shared map (`Fleet` in `lib/tracking`:
one `TrackLayout`, a `Pipeline` per train; a lap found by either train
teaches both). The node runs no tracking, only `src/node/`. Written and
host-tested, **not run on hardware yet** (the StickS3 had not arrived).

- **Build:** `pio run -e sticks3` (generic `esp32-s3-devkitc-1` board with the
  StickS3's 8 MB flash; PlatformIO's espressif32 6.9.0 has no StickS3 board;
  PSRAM left off; M5Unified detects the StickS3 itself).
- **First flash (USB):** plug it in and `pio run -e sticks3 -t upload` (native USB:
  esptool resets it by itself); if no port shows up, put it into download mode the
  way M5Stack documents for the StickS3 (power button held ~2 s; not verified
  here) and retry. `pio device monitor` for the console.
- **OTA:** hold button A (M5Unified's BtnA, GPIO11, the front one) for 1.2 s, the node joins the
  Wi-Fi from `include/secrets.h` and shows `esplego-node-<mac4>.local`;
  `pio run -e sticks3-ota -t upload --upload-port esplego-node-<mac4>.local`
  (password: `OTA_PASSWORD`, as for the tracker). A click on A ends it.
- **secrets.h** (see `secrets.h.example`; everything optional): `NODE_ID`
  (default 1 = train B), `COORD_MAC` (the CoreS3's Wi-Fi MAC), and the Wi-Fi
  and OTA defines the tracker uses. The node builds without any of them.
- **Pairing:** the CoreS3 broadcasts a beacon every second. The node finds the
  AP's channel by a directed scan for `WIFI_SSID` (works for a hidden SSID) or,
  without credentials, by hopping channels 1..13 until it hears the beacon; the
  CoreS3 is the sender of the first beacon (kept in NVS) unless `COORD_MAC` is
  set. Hold button A while powering up to forget the pairing. The CoreS3
  accepts node 1 from the first MAC it hears (another one only after 30 s of
  silence). The node does not associate with the AP (only the channel matters).
- **Streaming:** BMI270 at 200 Hz, +-2000 dps, +-8 g (same registers as the
  CoreS3), 8 samples per packet, each packet repeats the previous batch (one
  lost packet costs nothing), about 25 packets/s of 243 bytes. `NodeStatus`
  every second: battery, rate, dropped/overflow counters, charging, and the
  stillness calibration (gyro bias, gravity) taken in the first still second
  after boot, which the CoreS3 applies to train B (it also calibrates itself
  from the stream).
- **Display:** off (heat shows up as gyro drift); a click on A shows the
  status for 5 s (battery, link, rate, drops, calibration). CPU 80 MHz.
- **Battery:** the 250 mAh cell: runtime unmeasured (80 MHz CPU, Wi-Fi radio on, display off; expect hours, not days). The node
  goes to deep sleep after 3 minutes standing still (not on the charger) or on
  a 1.5 s hold of button B (GPIO12); button A wakes it (a normal boot, calibrating again: put
  it down still). The PMIC keeps the cell charging over USB-C; the INFO screen
  shows its voltage.
- **On the CoreS3:** MAP draws train B in magenta with a "B" and a legend entry
  ("B off" in grey when no packet arrived for 2 s). The **INFO** screen (8th tab)
  shows `feed()` mean/max microseconds per train (the Phase 0 CPU numbers), the
  node link (packets/s, lost batches, recovered, restarts) and the node's
  battery; its hub number for train B (`drive_hub_b`, NVS) can be set there.
  Driving it: see "Two trains taking turns" below. If the node reboots, train B restarts
  (its map position is lost, the shared layout stays).
- **Recordings:** train B goes into the same `run_NNN.csv` as `#b,<same columns
  as a row>` lines (B's samples on the same clock as A's) and a `#calb,...`
  line next to `#cal`. Old readers skip them as comments (the web UI's
  replay and `replay_csv` read a file as train A alone); `replay_csv_fleet`
  and the device's replay feed both trains. A parallel file would need
  a second writer in the SD task and keep the pair in sync, the tag costs
  neither.
- **/api/state** keeps every field and adds `trains`: `[{"id":"A","online",
  "on","unsure","x","y","hdg","sure","stationary","speed","heading","route",
  "hubNo","batteryMv"}, {"id":"B",...}]` (display frame of `/api/geometry`,
  which is unchanged).

### Two trains taking turns at the crossing (AUTO screen, web UI)

Each train keeps to its own loop of the figure 8 and they meet the switches from
opposite ends. The two switches stand points to points, so both loops share that
stretch: one **crossing**. A train asks for it before it has to brake; while one
has it, the other stops with its nose 10 cm before it. The first to ask goes first.
The code (`lib/coord`) takes any number of trains and crossings (one train per
loop, crossings are found from the map); the hardware side is for two trains.

**Once:**
- Map with **both loops**, frozen (MAP: FREEZE).
- CAL for each train's hub (AUTO screen, `train A` / `train B` selects whose speed,
  min/max, CAL and drive strip are shown).
- Sensor to nose and to tail of each train: web UI, start value 15 cm each.
- **Switches:** each train runs out of one switch's branch or straight and into the
  other one's points. With the upper-loop train entering by switch 1: switch 2 on
  branch, switch 1 on straight; mirrored the other way round. Neither is moved while
  driving. Each train pushes through one switch set against it: check by hand that
  this switch **springs back**, or the other train ends up on the wrong loop.

**Start:**
1. Put train A on its loop just before its switch (nose about 10 cm away), facing
   it. Train B off the track or well clear of both loops' switches. Press **2 TRAINS**.
2. A drives slowly through the crossing, checks that it is on its loop and parks
   away from the switch. The text then asks for B: put it just before its switch,
   facing it, and press **GO** (the AUTO button, or the web UI's).
3. B does the same, then both run at their own cruise speed.

It has to start right before a switch because the loops are symmetric: from the
gyro alone, the two halves of the lower loop look the same.

**STOP** stops both, **GO** goes on, **END** ends it. Train A's station stop works,
the timed stops before switches are off. Without train B's node the button reads
**A + TEST B**: train A alone, waiting for an imagined train B at the crossing.

**What it does when something is wrong**

| Happens | Reaction |
|---|---|
| a train's place is lost | the other one finishes crossing and waits before the next; the lost one drives on until found, at most 60 s |
| both lost, a train on the wrong loop, or in the crossing while the other has it | both stop; the text says what to check; GO starts over from step 1 |
| train B's node silent for 0.5 s | B stops until it is back |
| a knob takes a train over, or its hub is off | the other one waits before the crossing; AUTO for that train gives it back |

A train on its **knob cannot be stopped** from here, also not when it drives into
an occupied crossing. Trains only drive forwards.

API: `pair start|virtual|go|stop|off`, `size NOSE TAIL`, and `b ` before a drive
command for train B (`b cruise 35`); `/api/state` has `pair` and each train's `drive`.
Recordings get `#drvb` (B's speed setting) and `#x,<t>,<state>,<holder>,<A>,<B>`
(`coord::RunTrains::State`, the train in the first crossing, `coord::Why` of each).

### A map from a photo (web UI, Map tab)

Instead of driving every loop until it is learned, take one photo of the layout and
let the web UI build the map from it: both loops of the figure 8 at once, with the
real geometry.

**Taking the photo:** the whole layout in the picture, from as high up as you can
(standing on a chair, phone held level), in even light without hard shadows, and
nothing lying on the track (trains, boxes, cables). A tilt of 10-15 deg is
corrected; much more costs accuracy.

**In the web UI** (Map tab, "From a photo"): choose the photo. The page shrinks it to
1600 px and the server finds the track, measures the tilt and the scale from the
track's width (8 studs, 6.4 cm), finds the switches and fits LEGO pieces to every
loop a train can drive. About a second later the photo shows what was found: the
track tinted blue, the fitted pieces in their colours (straight grey, R40 blue, R56
orange, switch yellow) and a dot at each switch's points. The list beside it gives
each loop's pieces and how far they are from the photo (under 1 cm is good).

**Corrections**, each one runs the search again:
- *Click: track* / *Click: floor*: when the track was mixed up with the floor, click
  a piece of track and a bit of floor (several of each if the light varies).
- *Brush: floor*: paint out what is not track (a train left on it, a box).
  *Brush: track*: paint over gaps (under a bridge, a dark shadow).
- *Click: turn a switch*: a switch whose points face the wrong way.
- *track width*: other track than LEGO's 8-stud one.
- *Undo* / *Reset*.

"Track ends" in the note means a loop does not close there (a gap, or something on
the track). When the pieces look right, give it a name and press **Save as layout**;
then **Push to device** in Saved layouts. The device loads it frozen, keeps its gyro
scale, and MAP reads **from photo** until a train has driven 3 m on it. Drive one lap
in AUTO and check that the train is found on its loop (MAP "on track") and stops
before the switches where it should.

Known limits: only LEGO straights, R40 and R56 curves and switches; no crossings or
flexible track (they show as a loop that does not close). Switches must not be
closer together than about a track width apart unless points to points, as in the
figure 8.

An iPhone's HEIC photo opens only in Safari; elsewhere save it as JPEG first (the page
says so).

Code: `lib/photo/` (pure C++, host-tested in `test/test_photo` with synthetic photos and
one real phone photo, `test/data/photo_fig8.jpg`; not in the firmware), `lib/tracking/piece_fit` (pieces from a drawn loop) and
`photo_layout` (the loops as a frozen layout); in the web UI `POST /api/photo/map`
(photo never stored) and `esp_photo_map` in the C ABI.

## What is where

- `lib/tracking/` pure C++17, no Arduino: `yaw_filter` (bias calibration while
  parked, smoothing, heading), `segmenter` (straight / left / right, 22.5 deg
  rounding, kink flag, R40 vs R56), `lap_stats` (per-lap sequence, heading error,
  kink counts), `lap_finder` (the repeating lap in the curve sequence, see
  below), `track_map` (that lap as track pieces for MAP), `track_layout` (every lap
  found, combined into one layout where they share curves), `track_graph` (that
  layout as switches and the runs of track between them), `pipeline` (the chain of them, used for live **and** replay),
  `fleet` (two trains on one layout), `piece_fit` + `photo_layout` (the map from a
  photo, see above), `spsc_ring`. Unit-tested on the host with simulated ovals, the recorded
  runs, and a geometric car simulation (`test/test_tracking/car_sim.h`: track
  pieces, a car with two bogies 12 cm apart, the gyro reading the body's
  heading; it reproduces runs 18/19 through the switch to ~1 deg and covers
  the figure 8 with two switches).
- `lib/coord/` pure C++17: `zones` (the crossings of given loops), `crossing` (who may
  enter), `run_trains` (start, run, faults). `test/test_coord` drives two simulated trains
  with it and compares with where they really are.
- `lib/node/` the node's pure parts (batching, stillness calibration, sleep clock), `src/node/` its
  firmware (env `sticks3`), `src/nodes` the CoreS3's receiver for train B.
- `src/imu_task` BMI270 sampling at 200 Hz in its own task; `src/sdlog` CSV
  recording and replay; `src/ui` the screens; `src/settings` NVS-stored thresholds; `src/net` Wi-Fi + OTA
  (ESP-NOW reporting to the controller comes here in phase 4).

## Screens

Eight buttons along the bottom edge (AUTO: see Driving the train above; INFO: see Second train).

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
- **MAP** the found lap laid out as track pieces (`lib/tracking/track_map`),
  or, once the lap being driven has been joined with others, the whole
  combined layout (`lib/tracking/track_layout`, footer "N routes"), the train
  on the route it is on (header "x3" while a lap repeats, "on route" while
  the recent curves place it on a known route, e.g. right after a switch was
  thrown, "off lap" when neither):
  straights white, R40 cyan, R56 orange, switches yellow, drawn as the diverging
  route's R40 S-bend (36.87 deg out, 14.37 back, ending 26.2 cm along and
  10.4 cm sideways; a lone R40 piece also reads as a one-piece kink and
  stays cyan), dark dots at the piece joints, the train as a red
  dot with its heading; a legend under the header. The drawing is turned so
  the track's diameter (its two furthest-apart points) is horizontal. Footer: overall size
  (width along the diameter x height across it), lap length,
  straight pieces, and the gap left where the drawn lap does not quite meet
  its start. "off lap" (no dot) when something else is driven; the old map
  stays until a new lap is found.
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
R40 instead), and check every curve. `run_022.csv` is the figure 8 (two loops
joined by two switches point to point): upper loop only, lower loop only,
then switching loops every lap; each phase's lap must be found and mapped.

**Lap finder** (first step of phase 3): the shortest run of curves that
repeats exactly (same direction, pieces and kink flag; not the R40/R56 tag,
which flips between laps when only one radius is driven) and turns by a
whole 360 deg is taken as the lap, once it has been driven twice in a row.
Straights are left out, since short ones are often not seen. Anything else
driven (switch thrown, track changed) drops it, and it is found again after two
laps of the new route. The LAP screen's top line shows it in cyan, e.g.
`x3 gyro-0.7% L4 L4 L8w L1k R1k` (laps in a row, gyro correction, the lap).
Each found lap's measured angle (the BMI270 reads ~0.5-1 % high: 361-363 deg
per lap) also corrects the gyro scale, within +-3 % of the gyro's own
reading (a lap read wrong is further off and ignored); it is relearned after
every boot. (Until 2026-12-09 the +-2 % was checked against the scale in use,
so a scale that had drifted 2 % off could never come back and kept misreading
the curves.)

The map: each curve is pieces x 22.5 deg of R40 (32 cm) or R56 (44.8 cm).
R40 or R56 is decided per lap position from its accel radius averaged over
the laps (two radii when the means have a gap of 15 % or more, else one,
against 41.6 cm). The pieces must add up to 16 per turn of the lap; where
they do not, the curve whose measured angle fits its count worst is
corrected (a figure 8 driven through both switches' diverging routes turns
45 deg there but reads ~61, the switches' small opposite bends being shorter
than the car). A
switch is drawn as its diverging route, an R40 S-bend (36.87 out, 14.37 back,
22.5 net; per transponderings.blog). Which one-piece kink is a switch goes by
its reading: the S-bend reads 29-30 deg (its 36.87 out, smeared by the car),
a lone R40 piece 21-23.5; only an R40 piece running straight into a switch's
back-bend reads ~30 too (run 18), and that one directly follows the switch.
Both switches' diverging routes in a row (the figure 8's junction) read as
one curve of ~59 deg, 3 pieces; the piece count corrects it to 45 deg and it
is drawn as both S-bends (yellow). The gyro cannot tell a trailing switch
from a facing one, but the order can: driven at its points, a switch is
followed by the R40 piece that straightens its branch; driven from the
branch, it comes right after that piece; trailing ones are drawn with the
S-bend reversed. Run 22 confirms these shapes: the upper loop closes exactly
with the counted pieces (as a plain 45 deg arc it would miss by 2-40 cm).
A straight's length is its time x the train's speed x 1.12. The speed comes
from the neighbouring curves, as the mean of two measurements: the steady
part of the turn rate (|rate| weighted by rate^2, so the entry/exit ramps
hardly count) x the piece's radius, and the centripetal acceleration / turn
rate, corrected for the car's lean (the same factor the measured radius
reads high by over the lap). The 1.12: the train is faster on straights than
in the curves (they brake it), straights read ~12 % short (run 22: 78 cm for
89.6, 41-44 for 51.2, 22 for 25.6). The time is not taken between the
curves' start/end thresholds, which eat 0.2-0.3 s of every straight: the car
smears a curve out symmetrically (it turns from when its front reaches the
curve until its back leaves), so each curve's rate-weighted centre stays put
and the straight runs between the curves' true ends, centre +- half the true
duration: angle / steady rate, or for switches, the junction and lone R40
pieces their path length / speed (a switch's S-bend is 28.6 cm for its net
22.5 deg). A curve split at a valley gets exactly one straight piece before
it. Where two curves turning opposite ways meet, a straight is offered too
(the car spans one without a trace). Then the straights are changed as
little as possible (least squares) so the lap closes, and rounded to whole
16-stud pieces, trying up/down for each to close best. Next to R40 pieces
and switches the timing is only good to ~+-0.8 piece, so two straights in the
same direction can come out swapped (run 22's switching lap: 1 / 1 for 0 / 2;
the totals are right). Runs 14-17 come out as 180 R56, 3, 90 R40, 2, 90 R40,
3; run 22 as counted (upper 7 / 2, lower 4 / 4), all closing to 0 cm.
Combining laps: every lap found (a route, up to 6) is kept by its curve
sequence. A route is placed onto the routes already placed through the
longest run of curves they share (same direction, pieces, kink flag; at
least 2, their points spread over 30 cm): the start and end points of the
matched curves give the best-fit rotation and shift (rms misfit at most 15
cm, else it is not the same track). A route sharing nothing with them is
placed by where it was drawn: when the train left the known track and
drove round a loop, the new-track loop (below) is where that route lies. Its
pieces are fitted onto the drawn loop (25 cm rms at most), then snapped
onto the switch it passes straight (turned and shifted onto its axis, and
slid along so its straight covers every switch on that line: the figure
8's junction is two switches toe to toe). A loop passing no switch of the
layout is not placed (a rebuilt track: MAP says "layout changed?"). The
drawn points are kept with the route (saved), so it is placed the same way
after every rebuild and reboot. Otherwise it waits until a route that links
them is found. On run 22's and run 27's figure 8 the lower loop is placed
this way as soon as its lap is found; on run 22 the switching lap (sharing
5 curves with the upper loop and both half circles with the lower one) then
confirms it: one 1.9 x 1.8 m layout. The whole layout is turned so its diameter is
horizontal. MAP draws it merged: the routes one after the other, routes with
fewer switches first, each only where it is not on track already drawn
(within 8 cm, same direction, sampled every 3 cm). So every piece of track
appears once (run 22: 7.3 m of the 15.1 m the three routes add up to), the
lower loop whole, and the switch routes only as the branches they add. A
switch's diverging route shares its points with the straight route; drawn
first it would hide part of the straight track, hence the order.
Following the train on the graph (`graph_locator`): a handful of hypotheses
(segment of the graph, direction, position) advance with the train's speed
(from the steady turn rate x radius of the curves driven, x1.12 on
straights); at a switch's points end one splits into both routes, a switch
end nobody drove ends it. Each compares the gyro heading with the track's
heading where it is: in curves the difference moves it along the track (the
heading fixes the position there, at most 1 m/s), on straights it slowly
settles its own heading offset (gyro zero and drift; slow, or wrong places
such as the other loop driven backwards fit too). Their squared heading
error over ~3 s ranks them. Sure: the best under 15 deg rms and every
hypothesis elsewhere worse by 1.4x (real runs: the right place 8-13 deg,
the next one ~20). When the graph is rebuilt (after every lap) they are
carried over to the nearest point of the new graph; when all are far off for
2 s, fresh ones are seeded everywhere next to them. MAP puts the dot there
when sure (header "on track"), for any setting of the switches, also
combinations never driven as a lap. Simulated figure 8 learned from the
switching lap only, then driven in any order: sure and right throughout.
Run 22 replayed twice (the graph known in the second pass): sure 99 % of
the time, on the right loop in every big curve.
A lap read differently from every route known is not taken as a new one
at once: read reversed (turns mirrored, order reversed, switches facing <->
trailing) it may be a known route driven the other way round, and placed
onto each route in turn it may lie on that route's track (95 % of it within
15 cm, the same way): a misread (a one-piece curve read as a kink or not, a
straight a piece off). Either only counts as that route seen again; the
map stays. The same goes for a lap with the same left/right curve pattern
lying mostly on a route's track (80 % within 30 cm): the same loop read
another way (a curve piece moved from one curve to the next). But when 3 laps
in a row read a route the same other way, that reading replaces it, so a
route learned wrong (e.g. the figure 8's toe-to-toe switches read 61 cm
apart) corrects itself. A new route is kept in whichever direction places it.
Up to 6 routes; when full, the unplaced route found longest ago makes room,
placed ones never do (the graph is built from them): with all placed, a new
route is not added and MAP says "layout full". On a loaded layout, two laps
in a row that do not place onto it mean the track was probably rebuilt: MAP
says "layout changed? RESET" instead of quietly growing a second layout
(the oval of run 16 driven on the figure 8's saved layout).
FREEZE (MAP, top right, once there is a layout) fixes the layout: laps
found change nothing, no new track is drawn, no warnings; the train is taken
to be on it, so the dot is always the graph locator's best place (a ring
while it is not sure yet, header "frozen, finding..." / "frozen, on
track"). Saved with the layout; RESET unfreezes. A replay started while
frozen runs on the frozen layout (to test the locating with recordings).
CLEAR (MAP, under FREEZE) deletes everything the map learned: laps,
routes, layout, drawn new track, station, freeze, also the saved
`/layout.txt`. Tap it, then again within 3 s (it reads `SURE?`). Unlike
RESET it keeps the gyro calibration and the learned gyro scale, so a new
layout is learned right away.
The layout survives sleep and reboots: after every change it is written to
`/layout.txt` on the SD card (text: the learned gyro scale, then every
route's pieces; placement and graph are rebuilt on load), and loaded at
boot (and after a replay ends). MAP then shows it at once, header
"finding..." until the graph locator is sure where the train is: put down
anywhere, either way round, it needs no lap (run 22 on its saved layout:
found after 3.6 s, then sure 91 % of the time and right whenever sure).
The gyro scale is saved with it because a fresh one lets the heading drift
~0.2 deg/s, enough to keep the locator unsure for the first laps. RESET
forgets the layout (the file keeps only the gyro scale). The locator also
reseeds when it has not been sure for 3 s with the best worse than 15 deg
(not only when all are off by 25), and a fresh hypothesis's heading offset
settles fast for its first ~4 s (0.5/s), then slowly (0.05/s).
New track, drawn as soon as the train leaves the known track
(`lib/tracking/new_track`), long before a lap through it is found and placed
(run 22: the lower loop shares no curve with the upper one, so no shared
curves place it; its drawn loop does, once its lap is found). One pose by dead reckoning (gyro heading minus
the locator's offset, the speed in curves, x1.12 on straights), held on
track: on the graph's track it is put back onto the nearest track running
its way each step, and in curves the heading moves it along, so it stays
right where the locator, after a reseed, is not sure yet; when the locator is
sure and agrees (smoothed heading within 16 deg) its pose is taken. A heading
that stays off the track's (a switch's other route: 20-40 deg) starts a
trail of points, free dead reckoning. It ends back on known track (60 cm
near it, its way) or comes round to its own start: an unknown loop, followed
from then on like track (its straights also correct the heading offset, laps
one way round let the gyro drift). Leaving known track the drawn loops are
tried first and the other way round, so the figure 8 with one loop known is
followed lap after lap and the other loop drawn once. Trails under 60 cm are
noise; one neither closing nor rejoining within 6 m is dropped (dead
reckoning lost). After a graph rebuild a trail is dropped when 80 % of its
points lie within 30 cm of the graph's track (dead reckoning leaves it
10-25 cm off the placed track). MAP
draws them thin (header "new track", the dot on them). Run 22: the lower
loop drawn from 1 s after the train left the upper loop, 54 of its 57 points within
25 cm of where the switching laps later place it.
Following the train across switches: after every curve the last up to 24
curves driven are matched against every known route (cyclic, backwards from
the newest; the pipeline keeps them itself, the lap finder drops its own on
a route change). The route and place with the longest match (at least 3) is
where the train is. Equally long matches must be one place on shared track,
or the one whose previous curve ended where the train was last placed (a
loop of two equal R8 halves); otherwise it is unknown. A switch shows within
a curve or two (both diverging ~59 deg, one ~30, straight through nothing),
so the train is on the right route again right after a junction instead of
two laps later.
The track graph: the layout as switches and runs of track between their
ends. Every switch a route drives through its diverging route is a switch
(points end, axis, side); seen in several routes, merged by place; two whose
points ends are close with opposite axes are joined points to points (the
figure 8's junction). Each route is cut wherever it passes a switch: through
its diverging route, or straight through (found by geometry: it passes the
points end in line with the axis, outside any S-bend, cut where its straight
track ends if the route's straights came out short). The pieces between two
cuts are a run; a run seen in several routes is kept once with its straights
averaged, then fitted (least squares, whole pieces) so it ends exactly at the
switch end it leads to. A route passing no switch is a loop of its own.
Switch ends never left by a route are drawn as grey stubs. Run 22 gives 2
switches points to points, the upper loop between their diverging exits,
the lower loop (R180, 4, R180) between their straight exits, every end
connected and every run closing to 0 cm; the switching lap alone gives the
same. MAP draws the graph: each piece once, each switch with both its
routes and a dot on its points end.
The train's place: which curve of the lap comes next, how far into the
current curve, or how far along the straight at the measured speed.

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
