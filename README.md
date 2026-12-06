# Utility Dashboard — ESP32 home resource monitor

Standalone, local-only home monitor on an **ESP32_Relay X4** board. It watches a
**MUST PV18-3024 VPM** hybrid solar inverter over RS485 (Modbus RTU), measures the
water level of two linked tanks with an ultrasonic sensor, switches four mains
relays (pump, lights, heater, spare), logs history to an SD card, and serves a
single-page dashboard + JSON/WebSocket API on your LAN.

No cloud, no broker, no Home Assistant — a browser and the board.

```
MUST inverter ──RS485 (Modbus RTU 19200 8N1, addr 0x04)──▶ ESP32_Relay X4
RCWL-1670 ultrasonic ──▶ water level (2×1000 L linked tanks)     │
4× mains relays ◀── manual / countdown / schedule / battery-SOC rules
                                                                  │
   live snapshot ──▶ WebSocket /ws + /api/live                    │
   1 row/min ──────▶ SD /logs/YYYYMMDD.csv ──▶ /api/history       │
   dashboard (index.html on SD) ──▶ http://must.local/
```

## Dashboard

One page, no tabs, no external dependencies (works with the internet down):

- **Battery** — SOC %, voltage, stored kWh (state-colored: green/amber/red)
- **Water** — fill %, litres remaining, low-water flag
- **Energy today** — kWh generated / consumed, integrated from the minute log
- **Switches** — four labeled rocker toggles with per-channel automation:
  countdown ("on for 2 h"), daily time window, battery-SOC hysteresis, or both

## Hardware

| Function | Pins |
|---|---|
| Relays RY1–RY4 (active-high) | GPIO 32, 33, 25, 26 |
| SD card (SPI) | CS 13, CLK 27, MOSI 14, MISO 35 |
| Water sensor RCWL-1670 (HC-SR04 type) | TRIG 15, ECHO 16 (label quirk: "TX"=ECHO, "RX"=TRIG) |
| RS485 transceiver | DI 19, RO 21, DE 5, RE→GND |

Notes from the build:
- The board has no USB — first flash via the Burn header (GND/RX/TX) with an
  external USB-TTL adapter, IO0→GND during reset. Power the board from its own
  supply; a CP2102's 5 V browns out the relays.
- Use a **3.3 V RS485 transceiver** (MAX3485/SP3485). The common blue MAX485
  module is a 5 V part and will transmit nothing at 3.3 V.
- On PV18 **VPM** models the USB-A socket is real USB, not serial — the RS485
  lives on the RJ45 **COM** port (pin 1 = B, pin 2 = A, pin 3 = GND).
- GPIO 0/2/12/15 are boot straps; leave them alone.

## Configure

Everything board-specific lives in `src/config.h`:

- `WIFI_SSID` / `WIFI_PASSWORD` — or leave them and use the **HRM-Setup**
  captive portal (`http://192.168.4.1/setup`) that appears when no network joins
- `OTA_PASSWORD` — **change it**, and mirror it in `platformio.ini`'s
  `upload_flags`
- `API_TOKEN` — optional; when set, all mutating endpoints require it
- Tank geometry (capacity, full-water height, sensor offset) is set live from
  the dashboard's Settings panel, not in code

## Build & deploy

```bash
pio run                                        # compile
pio run -t upload                              # first flash (USB-TTL)
# after that, everything is over Wi-Fi:
pio run -t upload --upload-port must.local     # firmware OTA (espota lines in platformio.ini)
curl -F "file=@sdcard/index.html" http://must.local/api/upload   # dashboard update
```

Copy `sdcard/index.html` onto a FAT32 microSD for the first boot; afterwards the
upload endpoint replaces it in place (atomic swap), so the card never comes out.

## API

| Endpoint | Does |
|---|---|
| `GET /api/live` | full live snapshot (inverter, water, relays, diagnostics) |
| `GET /api/history?date=YYYYMMDD` | one day's CSV log |
| `GET /api/days` | list of logged days |
| `POST /api/control` | relay on/off, optional `for_min` countdown |
| `GET/POST /api/auto` | per-channel automation rules (time / SOC / both) |
| `GET/POST /api/settings` | tank geometry, capacities, relay names, thresholds |
| `POST /api/upload` | replace the dashboard on the SD card |
| `POST /api/purge` | delete all history logs |
| `GET /api/mbtest` | raw Modbus probe / address scan (RS485 debugging) |

WebSocket `/ws` pushes the live snapshot every 3 s; the dashboard falls back to
polling if the socket goes quiet.

## Reliability

- Water reading: median-of-5 → 2-minute rolling average → 10 mm hysteresis
- Wi-Fi: escalating recovery (reconnect → full rejoin → reboot at 5 min offline),
  mDNS restarted after drops, setup-AP fallback that keeps retrying the network
  and exits by itself when the router comes back (survives power cuts)
- SD write failures self-heal; Modbus backs off when the inverter is offline
- Relays are forced off during OTA; battery rules re-assert within 10 s

## License

MIT
