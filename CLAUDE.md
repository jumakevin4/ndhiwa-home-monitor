# Utility Dashboard (Home Monitor) — Project Context

ESP32-based home resource monitor. Fully local: web dashboard served off an SD card,
monitors a MUST PV18-3024 VPM solar inverter (Modbus RTU) + water tanks, controls 4 relays.
Owner: Juma. Device hostname: `must.local` (currently 192.168.1.7).
Public repo (canonical source): https://github.com/jumakevin4/ndhiwa-home-monitor — published 2026-12-06,
sanitized: committed config.h holds placeholders; real Wi-Fi/OTA values live only in local working
copies and are never committed. Older `~/must-monitor` folders on Juma's Macs are stale — clone this
repo instead, and push every accepted change so it stays canonical.

## Layout
- `src/main.cpp` — all firmware (ESPAsyncWebServer, WS push, automation, OTA, portal)
- `src/config.h` — pins, Wi-Fi defaults, feature switches. **Pin map lives here; trust it over memory**
- `src/modbus_rtu.h`, `src/must_registers.h` — Modbus RTU layer + PV18 register map (19200 8N1, addr 0x04)
- `sdcard/index.html` — the entire dashboard: single page (no tabs) — battery + water instrument bands, energy chart, switch tiles; instrument-board design, zero external deps (must work offline). Single file; lives on the device's SD card, NOT flashed
- `platformio.ini` — env `esp32-relay-x4`, board `esp32dev`, espota upload enabled

## Deploy commands (all over Wi-Fi; device must be powered + on LAN)
- Firmware: `pio run -t upload --upload-port must.local` (OTA password from config.h via upload_flags)
- Dashboard: `curl -F "file=@sdcard/index.html" "http://must.local/api/upload"` (atomic swap)
- Purge history: `curl -X POST "http://must.local/api/purge"`
- Live state: `curl http://must.local/api/live` · Settings: `curl http://must.local/api/settings`
- Modbus probe: `curl "http://must.local/api/mbtest"` (`?scan=1`, `?addr=N`, `?baud=9600`)
- Serial (USB flasher, GND/TX/RX only): `pio device monitor -b 115200 --port /dev/cu.usbserial-*`

## Hardware (ESP32_Relay X4 board, ESP32-WROOM-32E)
- Relays GPIO 32/33/25/26 = RY1–RY4, ACTIVE-HIGH (click-test confirmed). 10 A contacts.
- SD-SPI: CS 13, CLK 27, MOSI 14, MISO 35, 3V3. FAT32 card, dashboard + /logs CSVs.
- Water: RCWL-1670 (HC-SR04-compatible): ECHO("TX" label)→G16 (INPUT_PULLDOWN), TRIG("RX")→G15, 3V3.
  A02YYUW profile exists behind `WATER_SENSOR_TYPE`.
- RS485: DI←G19, RO→G21, DE→G5, RE→GND. G23 = onboard LED, kept free (may be jumpered to GND).
- GPIO 0/2/12/15 are boot straps — never hang peripherals on 0; 12 avoided for SD on purpose.
- Board self-powered (5V terminal). USB flasher 5V caused brownouts — never dual-power.

## Firmware behaviors worth knowing
- Water filtering: median-of-5 → 2-min rolling average (`WATER_AVG_*`) → 10 mm hysteresis.
- Wi-Fi: escalating recovery (reconnect → full rejoin ~1 min → reboot at 5 min), mDNS restarted
  on recovery, AP fallback (`HRM-Setup`, /setup) runs AP+STA and auto-exits when the LAN returns.
  `diag.wifi_drops` in /api/live counts drops since boot.
- Automation per relay: mode 0 manual / 1 time (edge-triggered) / 2 battery SOC / 3 both
  (modes 2–3 level-enforced every 10 s, hold state when inverter offline). NVS keys am/so/sf/bo/bf.
- Countdown: POST /api/control with `for_min`. Heater (ch3) default auto-off from settings.
- `API_TOKEN` in config.h gates all mutating endpoints when non-empty (currently "").
- Settings/relay names/rules live in NVS; SD holds only dashboard + logs. One CSV/day in /logs.

## Conventions
- **Always compile (`pio run`) before handing over firmware changes**; verify dashboard edits
  with `node --check` on the extracted script + a headless-browser render where possible.
- Dashboard is intentionally single-file, no external deps, pure-black theme, no-store cached.
- After editing sdcard/index.html always push via /api/upload — the SD card is never removed.
- Classic past failure: stale local file flashed/uploaded (old config.h, old index.html).
  Grep the local file for the expected change before deploying.
- Work from a clone of the GitHub repo, commit changes, and push — the repo is the single
  source of truth; never publish real credentials in it.

## Open items
1. **Inverter link is DOWN** (`online:false`). Blue MAX485 module's driver is dead even at 5 V
   (fails self-echo via /api/mbtest). A 3.3 V MAX3485/SP3485 is on order. When it arrives:
   VCC→3V3, RO→G21 DIRECT (remove the 10k/20k divider), DI←G19, DE→G5, RE→GND.
   Target port: inverter's COM RJ45 (pin1=B, pin2=A, pin3=GND). If silent, swap A/B once,
   then scan addresses (`/api/mbtest?scan=1`) and try 9600 baud. The "WIFI" USB-A port is a
   proven-live serial source (Bluetooth dongle works there) — multimeter-classify it
   (TTL vs RS485) if COM stays dead. The "USB" port is true USB — useless.
2. **Water calibration unfinished**: settings held test values (height 400 / offset 180) causing 0%.
   Correct = full-water column height (~1000–1100 mm for 1000 L tanks) and
   offset = sensor face→full line; calibrate via offset = dist − height×(1−fill).
   Two interconnected 1000 L tanks = one sensor, capacity 2000 L.
3. Condensation on the sensor face causes wrong (not jittery) readings — physical fix is a
   level mount + short wide drip hood. A fill-rate plausibility clamp is a candidate feature.
