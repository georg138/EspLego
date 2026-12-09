# controller: the knob controller without ESPHome

Plain PlatformIO/Arduino firmware for the same D1 mini ESP32 board and wiring as
the ESPHome configs (`../docs/gpio_pinout.md`). It drives up to 5 LEGO hubs over
BLE (NimBLE) with the 4 knobs, and takes speed commands from the CoreS3
coordinator over ESP-NOW (`../train-tracker/lib/trainlink`). No Home Assistant,
no web UI. The ESPHome configs stay as the fallback until this one has proven
itself on the board.

## Build, test, flash

```sh
pio test -e native                 # lib/control, lib/lwp3 on the host
pio run -e esp32dev -t upload      # first time: over USB (the ESPHome OTA can't take it)
```

`include/secrets.h` (gitignored, see `secrets.h.example`): Wi-Fi, OTA password,
hub MACs, optionally the coordinator's MAC.

**OTA:** hold the **Knob 4 button for 3 s** (the trains stop and the hub links drop, so Wi-Fi has the radio) (or Couple +
Stop All together, if wired, or type `ota` on the serial console). The status LED flickers red/blue, the board joins Wi-Fi, then
`pio run -e esp32dev-ota -t upload --upload-port <ip or esplego-controller.local>`.
Normally the board stays off the Wi-Fi network: it only sits on the AP's
channel for ESP-NOW (joined, Wi-Fi would have to use modem sleep next to BLE and
miss ESP-NOW frames). It finds the channel with an active scan probing for
`WIFI_SSID`, so a hidden SSID works too (a plain scan doesn't list it).

## What it does (same as the ESPHome version)

- Knob N drives hub N (knob 1 drives hub 5 while only hub 5 is connected); absolute
  knob: ±2 detents dead zone, then the motor's min power on the first detent and
  5 % more per detent up to its max; a hub connecting re-zeroes it.
- The knob's value is the motor power itself, held within min..max (% of the
  full-battery voltage, scaled up as the hub's battery drains); port B is the
  headlight (on while moving). (ESPHome: a request 1..100 mapped onto min..max.)
- Knob click (50–350 ms) brakes its hub(s) and puts the headlight back to automatic;
  coupled: stops all.
- Hold a knob's button and turn: knob 1 = headlight brightness, knob 2 = min
  power, knob 3 = max power of the held knob's train (5 % steps, felt while
  adjusting, saved to flash, kept until the configured value changes).
- Long press 3 s: knob 1 = couple/uncouple, knob 2 = stop all, knob 4 = OTA mode. Couple and Stop
  All buttons (GPIO18/19).
- Hub 1 (Duplo Train Base): stall reset from its speedometer.
- LEDs: hub LEDs on = connected, 1 Hz blink = coupled, three dips = hub battery
  low; status blue = a hub connected, magenta = none, alternating red = battery
  low, blinking = sleep warning.
- Deep sleep after 2 min with every motor at 0 (10 min while any runs), after
  braking everything; any knob wakes it.

## New: the coordinator (CoreS3) over ESP-NOW

- `Speed` (to a hub): AUTO + target (a request, like a knob) drives that hub; a
  cap limits it in either mode. POWER + target: the motor power %, applied as
  is (the CoreS3 mapped it onto min..max and scaled it for the battery itself);
  a knob taking over continues from the request that power stands for.
- `Limits` (to a hub): sets its motor min/max power, saved like a held-knob
  adjustment.
- A knob turn or press takes the hub back (it continues from the current speed);
  the controller keeps ignoring AUTO for that hub until the coordinator has sent
  MANUAL once (it sees `knob_took_over` in the status).
- AUTO/POWER or a cap, and no packet for 1.5 s: the hub brakes.
- No deep sleep while any hub is in AUTO/POWER.
- `HubStatus` broadcast every 500 ms: connected, mode, knob request, effective
  speed, power, battery voltage, and the motor's min/max power and the
  full-battery voltage, so the CoreS3 can map and scale like the controller.
- The coordinator is `COORDINATOR_MAC`, or the first one that sends (remembered).

## Not (yet) ported

Home Assistant / web UI, the Duplo sound buttons (HA only), the per-hub BLE
enable switches, the LEGO remotes (disabled in the ESPHome dev config anyway).
