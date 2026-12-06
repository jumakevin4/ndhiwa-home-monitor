#pragma once
// =============================================================================
//  Home Monitor — board & network configuration
//  Target board: ESP32_Relay X4 (303E32AC411) — ESP32-WROOM-32E, 4x relay.
//  Flash via external USB-TTL on the "Burn" header (GND/RX/TX/5V); hold IO0->GND
//  while uploading, release after. EDIT THIS FILE to match your wiring.
// =============================================================================

// ---- Wi-Fi (station mode: joins your existing LAN) --------------------------
#define WIFI_SSID       "YOUR_SSID"
#define WIFI_PASSWORD   "YOUR_PASSWORD"
#define MDNS_HOSTNAME   "must"          // reachable at http://must.local/

// ---- RS485 / Modbus link to the inverter ------------------------------------
// These are the ONLY values that vary by inverter — defaults are correct for
// MUST PV18 / PH18 / PV19 series. Don't change unless you know yours differ.
#define MB_BAUD         19200           // confirmed for PV18/PV19 (NOT 9600)
#define MB_SLAVE_ADDR   0x04            // confirmed device address (NOT 1)
#define MB_UART_NUM     1               // hardware UART1

// RS485 transceiver pins on the IO header. USE A 3.3V-LOGIC MODULE (MAX3485),
// not a 5V MAX485 — a 5V module's RO overshoots the ESP32's 3.3V input.
#define PIN_RS485_TX    19              // -> transceiver DI
#define PIN_RS485_RX    21              // <- transceiver RO
// Direction-control pin (DE+RE tied). Set -1 if the module is auto-direction.
#define PIN_RS485_DE    5    // DE+RE tied. G23 left free (onboard LED / may be jumpered to GND).

// ---- SD card (external microSD-SPI module on the IO header) ------------------
// Wire the module: CS->13, CLK->27, MOSI->14, MISO->35, VCC->3V3, GND.
// GPIO12 deliberately avoided (boot-strap pin; SD's CS pull-up would break boot).
#define SD_USE_SDMMC    0
#define PIN_SD_CS       13
#define PIN_SD_SCK      27   // CLK
#define PIN_SD_MOSI     14
#define PIN_SD_MISO     35   // input-only pin — fine for MISO
// SDMMC pins (unused when SD_USE_SDMMC == 0)
#define PIN_SDMMC_CLK   14
#define PIN_SDMMC_CMD   13
#define PIN_SDMMC_D0    27

// ---- Water level sensor ------------------------------------------------------
// Pick which ultrasonic sensor is wired. Both feed the same volume math.
#define WATER_SENSOR_A02      0    // A02YYUW — UART, streams distance frames
#define WATER_SENSOR_HCSR04   1    // RCWL-1670 / HC-SR04 — trigger/echo pulse
#define WATER_SENSOR_TYPE     WATER_SENSOR_HCSR04   // RCWL-1670 wired (A02 profile kept below if you swap)

// --- A02YYUW (UART) pins — used when WATER_SENSOR_TYPE == WATER_SENSOR_A02 ---
// Streams 4-byte frames [0xFF, distH, distL, checksum] at 9600 8N1. Mount at the
// top of the tank pointing down. GPIO34 is input-only — fine (sensor only sends).
#define A02_UART_NUM    2
#define A02_BAUD        9600
#define PIN_A02_RX      34      // sensor TX -> ESP RX (input-only pin, OK)
#define PIN_A02_TX      -1      // not wired (sensor free-runs)

// --- RCWL-1670 / HC-SR04 (trig/echo) pins — used when WATER_SENSOR_TYPE == HCSR04 ---
// NOTE the RCWL-1670's confusing labels: its "TX" pin is ECHO, its "RX" pin is TRIG.
// Power it at 3.3V so the ECHO level is ESP-safe (a 5V ECHO would need a divider).
// ECHO must be an input (GPIO34 input-only is fine); TRIG a normal output GPIO.
#define PIN_HCSR04_ECHO  16     // sensor ECHO ("TX" label) -> ESP input
#define PIN_HCSR04_TRIG  15     // ESP output -> sensor TRIG ("RX" label)

// ---- Water tank geometry (turns measured distance into % full + litres) -----
// distance(full) = TANK_SENSOR_OFFSET_MM ; distance(empty) = OFFSET + FULL_HEIGHT.
#define TANK_CAPACITY_L        5000   // full tank volume, litres
#define TANK_FULL_HEIGHT_MM    1800   // water-column height (mm) at 100%
#define TANK_SENSOR_OFFSET_MM  200    // distance (mm) from sensor face to the FULL water line

// ---- Battery (for the gauge's "remaining kWh") ------------------------------
#define BATTERY_CAPACITY_KWH   5.12f  // usable pack capacity; e.g. 48V 100Ah ≈ 5.12 kWh

// ---- Relay outputs (ESP32_Relay X4) -----------------------------------------
// VERIFY these two things on the bench with a quick GPIO-toggle sketch:
//   1) which GPIO drives RY1..RY4 (set below), and
//   2) whether a relay turns ON at HIGH (active-high) or LOW (active-low).
// Most of these boards are ACTIVE-HIGH (relays stay OFF at boot) — the safe case.
#define RELAY_ACTIVE_HIGH    1        // 1 = GPIO HIGH energises the relay; 0 = active-low
#define PIN_RELAY_1          32       // RY1 (confirmed by click test)
#define PIN_RELAY_2          33       // RY2 (confirmed)
#define PIN_RELAY_3          25       // RY3 (confirmed)
#define PIN_RELAY_4          26       // RY4 (confirmed)
// On boot: 0 = force all relays OFF (safe, recommended), 1 = restore last state.
#define RELAY_RESTORE_ON_BOOT 0
// Device names shown in the UI, in RY1..RY4 order.
#define RELAY_NAME_1   "Pressure Pump"
#define RELAY_NAME_2   "Security Lights"
#define RELAY_NAME_3   "Water Heater"
#define RELAY_NAME_4   "Spare"
// NOTE: relay contacts are rated 10A/250V. Keep each load within that — the
// 1.2kW (~5A) water heater switches directly. Anything above ~10A needs a contactor.

// ---- Timing -----------------------------------------------------------------
#define POLL_INTERVAL_MS    3000        // how often we read the inverter / push live UI
#define LOG_INTERVAL_MS     60000       // how often a row is appended to the SD CSV
#define MB_RESPONSE_TIMEOUT 600         // ms to wait for a Modbus reply
#define MB_INTERFRAME_MS    60          // gap between Modbus transactions

// ---- Time (for log timestamps) ----------------------------------------------
// NTP is attempted when the LAN has internet. If it fails, rows are logged with
// uptime seconds and ntp_ok=false so you can tell them apart.
#define NTP_SERVER      "pool.ntp.org"
#define TZ_STRING       "EAT-3"         // Nairobi (UTC+3, no DST). e.g. "GMT0" / "CET-1CEST,M3.5.0,M10.5.0/3"

// ---- Sign conventions (flip if your readings look inverted) -----------------
// Battery power (reg 25273) and grid power (reg 25214) are signed. The MUST
// firmware's sign convention varies a little by model/BMS. These let you flip
// the polarity in the UI without touching anything else.
#define BATTERY_POWER_SIGN   (+1)       // +1: positive = discharging (battery supplying)
#define GRID_POWER_SIGN      (+1)       // +1: positive = importing (buying from grid)

// ---- Firmware version (shown in diagnostics) ---------------------------------
#define FW_VERSION          "1.1.0"

// ---- Security -----------------------------------------------------------------
// If non-empty, POSTs to /api/control and /api/settings must include this token
// (the dashboard stores it locally after you enter it once in Settings).
// Reads (dashboard, history) stay open. Leave "" to disable.
#define API_TOKEN           ""

// ---- OTA updates ----------------------------------------------------------------
// Flash over Wi-Fi from PlatformIO — no USB-TTL / IO0 jumper once installed:
//   pio run -t upload --upload-port must.local
// with these lines in platformio.ini (already there, commented):
//   upload_protocol = espota
//   upload_flags = --auth=<your OTA password>
#define OTA_ENABLE          1
#define OTA_PASSWORD        "change-me"    // CHANGE THIS before deploying

// ---- Wi-Fi setup portal --------------------------------------------------------
// If Wi-Fi can't connect at boot, the device starts an access point so you can
// configure credentials from a phone (they persist in NVS and override the
// WIFI_SSID/WIFI_PASSWORD defaults above). Also available anytime at /setup.
#define WIFI_PORTAL_ENABLE  1
#define WIFI_AP_NAME        "HRM-Setup"     // open AP; browse to http://192.168.4.1/setup
#define WIFI_CONNECT_TIMEOUT_MS 20000

// ---- Water reading filter -------------------------------------------------------
// Median-of-N + hysteresis: kills sensor jitter so the gauge is steady and the
// "used today" sum doesn't accumulate noise as phantom consumption.
#define WATER_MEDIAN_N      5      // median window (odd, 3..9)
#define WATER_HYST_MM       10     // ignore level changes smaller than this

// ---- Heater auto-off -------------------------------------------------------------
// Which relay channel (1..4) the auto-off timer applies to; 0 disables the feature.
// The duration (minutes) is set from the dashboard Settings and stored in NVS.
#define HEATER_CHANNEL      3

// ---- SD SPI clock -----------------------------------------------------------------
#define SD_SPI_HZ           20000000  // 20 MHz; drop to 4000000 if a cheap module misbehaves

// ---- Water rolling average -----------------------------------------------------
// The displayed level is the mean of the last WATER_AVG_WINDOW_S seconds
// (sampled from the median-filtered stream). Smooths ripple, sloshing and
// condensation flicker; the cost is ~2 min of lag on real level changes.
#define WATER_AVG_WINDOW_S   120
#define WATER_AVG_SLOTS      60      // one slot every WINDOW/SLOTS = 2 s
