#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <SPI.h>
#include <time.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <ESPAsyncWebServer.h>

#include "config.h"
#include "modbus_rtu.h"
#include "must_registers.h"

#if SD_USE_SDMMC
  #include <SD_MMC.h>
  #define SDFS SD_MMC
#else
  #include <SD.h>
  #define SDFS SD
#endif

HardwareSerial RS485(MB_UART_NUM);
HardwareSerial A02(A02_UART_NUM);
ModbusRTU      mb;
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
Preferences    prefs;

// user-adjustable settings (persisted in NVS; seeded from config.h defaults)
struct Settings {
  int    tankCapacityL    = TANK_CAPACITY_L;
  int    tankFullHeightMm = TANK_FULL_HEIGHT_MM;
  int    tankSensorOffMm  = TANK_SENSOR_OFFSET_MM;
  float  battCapacityKwh  = BATTERY_CAPACITY_KWH;
  int    waterLowPct      = 20;                 // low-water warning threshold (%)
  int    heaterAutoOffMin = 0;                  // 0 = disabled
  String relayName[4]     = { RELAY_NAME_1, RELAY_NAME_2, RELAY_NAME_3, RELAY_NAME_4 };
  String wifiSsid         = WIFI_SSID;          // NVS override via /setup portal
  String wifiPass         = WIFI_PASSWORD;
} cfg;

static void loadSettings() {
  prefs.begin("hrm", false);
  cfg.tankCapacityL    = prefs.getInt("tcap",  TANK_CAPACITY_L);
  cfg.tankFullHeightMm = prefs.getInt("tfh",   TANK_FULL_HEIGHT_MM);
  cfg.tankSensorOffMm  = prefs.getInt("tso",   TANK_SENSOR_OFFSET_MM);
  cfg.battCapacityKwh  = prefs.getFloat("bcap", BATTERY_CAPACITY_KWH);
  cfg.waterLowPct      = prefs.getInt("wlow",  20);
  cfg.heaterAutoOffMin = prefs.getInt("haoff", 0);
  const char* defName[4] = { RELAY_NAME_1, RELAY_NAME_2, RELAY_NAME_3, RELAY_NAME_4 };
  for (int i = 0; i < 4; i++)
    cfg.relayName[i] = prefs.getString((String("n") + i).c_str(), defName[i]);
  cfg.wifiSsid = prefs.getString("wssid", WIFI_SSID);
  cfg.wifiPass = prefs.getString("wpass", WIFI_PASSWORD);
}
static void saveSettings() {
  prefs.putInt("tcap",  cfg.tankCapacityL);
  prefs.putInt("tfh",   cfg.tankFullHeightMm);
  prefs.putInt("tso",   cfg.tankSensorOffMm);
  prefs.putFloat("bcap", cfg.battCapacityKwh);
  prefs.putInt("wlow",  cfg.waterLowPct);
  prefs.putInt("haoff", cfg.heaterAutoOffMin);
  for (int i = 0; i < 4; i++)
    prefs.putString((String("n") + i).c_str(), cfg.relayName[i]);
}

// If non-empty, POST endpoints require this token (form param "token")
static bool authed(AsyncWebServerRequest* req) {
  if (strlen(API_TOKEN) == 0) return true;
  return req->hasParam("token", true) && req->getParam("token", true)->value() == API_TOKEN;
}

// ---- relays -----------------------------------------------------------------
const int RELAY_PIN[4] = { PIN_RELAY_1, PIN_RELAY_2, PIN_RELAY_3, PIN_RELAY_4 };
bool      gRelay[4]    = { false, false, false, false };
uint32_t  gRelayOnAt[4]= { 0, 0, 0, 0 };              // millis() when switched on
uint32_t  gOffDeadline[4] = { 0, 0, 0, 0 };           // countdown auto-off deadline (0 = none)

// Automation rule per channel. mode: 0=manual, 1=time schedule, 2=battery level,
// 3=time+battery. Time is minutes since local midnight (overnight spans OK).
// Battery: ON when SOC >= socOn, OFF when SOC <= socOff (socOn > socOff = hysteresis).
struct AutoRule { uint8_t mode = 0; uint16_t onMin = 0; uint16_t offMin = 0;
                  uint8_t socOn = 80; uint8_t socOff = 50; };
AutoRule gAuto[4];

static void loadAuto() {
  for (int i = 0; i < 4; i++) {
    uint8_t legacy = prefs.getUChar((String("se") + i).c_str(), 0);   // pre-automation schedules
    gAuto[i].mode   = prefs.getUChar ((String("am") + i).c_str(), legacy ? 1 : 0);
    gAuto[i].onMin  = prefs.getUShort((String("so") + i).c_str(), 0);
    gAuto[i].offMin = prefs.getUShort((String("sf") + i).c_str(), 0);
    gAuto[i].socOn  = prefs.getUChar ((String("bo") + i).c_str(), 80);
    gAuto[i].socOff = prefs.getUChar ((String("bf") + i).c_str(), 50);
  }
}
static void saveAuto() {
  for (int i = 0; i < 4; i++) {
    prefs.putUChar ((String("am") + i).c_str(), gAuto[i].mode);
    prefs.putUShort((String("so") + i).c_str(), gAuto[i].onMin);
    prefs.putUShort((String("sf") + i).c_str(), gAuto[i].offMin);
    prefs.putUChar ((String("bo") + i).c_str(), gAuto[i].socOn);
    prefs.putUChar ((String("bf") + i).c_str(), gAuto[i].socOff);
  }
}
// Is `m` (minutes since midnight) inside the rule's time window? Handles overnight.
static bool windowActive(const AutoRule& s, int m) {
  if (s.onMin == s.offMin) return false;
  return s.onMin < s.offMin ? (m >= s.onMin && m < s.offMin)
                            : (m >= s.onMin || m < s.offMin);
}

static inline void driveRelay(int i, bool on) {       // map logical on/off -> GPIO level
  bool level = RELAY_ACTIVE_HIGH ? on : !on;
  digitalWrite(RELAY_PIN[i], level ? HIGH : LOW);
}
// forMin > 0: auto-off after that many minutes. forMin == 0: default behaviour
// (heater channel picks up its configured auto-off). forMin < 0: no countdown.
static void setRelay(int i, bool on, int forMin = 0) {
  if (i < 0 || i > 3) return;
  gRelay[i] = on;
  gRelayOnAt[i] = on ? millis() : 0;
  if (!on)                gOffDeadline[i] = 0;
  else if (forMin > 0)    gOffDeadline[i] = millis() + (uint32_t)forMin * 60000UL;
  else if (forMin == 0 && HEATER_CHANNEL == i + 1 && cfg.heaterAutoOffMin > 0)
                          gOffDeadline[i] = millis() + (uint32_t)cfg.heaterAutoOffMin * 60000UL;
  else                    gOffDeadline[i] = 0;
  driveRelay(i, on);
  prefs.putUChar((String("r") + i).c_str(), on ? 1 : 0);   // persist intent
}
static void initRelays() {
  for (int i = 0; i < 4; i++) {                       // SAFETY: force OFF before anything else
    pinMode(RELAY_PIN[i], OUTPUT);
    driveRelay(i, false);
    gRelay[i] = false;
  }
  if (RELAY_RESTORE_ON_BOOT) {                         // optionally restore last state
    for (int i = 0; i < 4; i++) {
      bool on = prefs.getUChar((String("r") + i).c_str(), 0) != 0;
      gRelay[i] = on; gRelayOnAt[i] = on ? millis() : 0; driveRelay(i, on);
    }
  }
}
// Seconds until this channel's countdown fires (0 = no countdown armed)
static uint32_t relayOffInS(int i) {
  if (!gRelay[i] || gOffDeadline[i] == 0) return 0;
  uint32_t now = millis();
  return (int32_t)(gOffDeadline[i] - now) <= 0 ? 1 : (gOffDeadline[i] - now) / 1000UL + 1;
}

InverterData   gData;
portMUX_TYPE   gMux = portMUX_INITIALIZER_UNLOCKED;   // guards shared snapshots
bool           gSdReady = false;
bool           gNtpOk   = false;

// water tank (from A02YYUW ultrasonic sensor)
volatile float    gWaterPct  = NAN;   // % full
volatile float    gWaterL    = NAN;   // litres remaining
volatile uint16_t gWaterDist = 0;     // raw distance to surface, mm
volatile bool     gWaterOk   = false;

// ---- Modbus raw probe (diagnostics: /api/mbtest) ----------------------------
volatile bool gMbBusy = false;                 // serializes probe vs. normal poll
uint32_t gWifiDrops = 0;                       // observability: drops since boot
static uint16_t crc16mb(const uint8_t* d, int n) {
  uint16_t c = 0xFFFF;
  for (int i = 0; i < n; i++) { c ^= d[i];
    for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1; }
  return c;
}
static String hexs(const uint8_t* d, int n) {
  String s; char b[4];
  for (int i = 0; i < n; i++) { sprintf(b, "%02X", d[i]); s += b; if (i < n - 1) s += " "; }
  return s;
}
// One raw read-holding transaction; returns byte count received, fills rx/sentHex.
static int mbProbe(uint8_t addr, uint16_t reg, uint16_t cnt, uint8_t* rx, int rxmax,
                   String& sentHex, uint32_t tmo = 400) {
  uint8_t tx[8] = { addr, 3, (uint8_t)(reg >> 8), (uint8_t)reg,
                    (uint8_t)(cnt >> 8), (uint8_t)cnt, 0, 0 };
  uint16_t c = crc16mb(tx, 6); tx[6] = c & 0xFF; tx[7] = c >> 8;
  sentHex = hexs(tx, 8);
  while (RS485.available()) RS485.read();      // drain stale bytes
  if (PIN_RS485_DE >= 0) digitalWrite(PIN_RS485_DE, HIGH);
  delayMicroseconds(50);
  RS485.write(tx, 8); RS485.flush();
  delayMicroseconds(50);
  if (PIN_RS485_DE >= 0) digitalWrite(PIN_RS485_DE, LOW);
  int n = 0; uint32_t t0 = millis(), last = millis();
  while (millis() - t0 < tmo) {
    if (RS485.available()) {
      uint8_t b = RS485.read();
      if (n < rxmax) rx[n++] = b;
      last = millis();
    } else if (n > 0 && millis() - last > 20) break;   // inter-frame gap = done
  }
  return n;
}


File     gUpFile;
bool     gUpOk = false;

uint32_t lastPoll = 0;
uint32_t lastLog  = 0;

// ----------------------------------------------------------------------------
// Water sensor readers. Two supported sensor types (selected in config.h):
//   - A02YYUW: streams 4-byte UART frames, ESP only listens.
//   - RCWL-1670 / HC-SR04: trigger/echo, ESP pulses TRIG then times ECHO.
// Both feed the same distance -> % full + litres math.
// ----------------------------------------------------------------------------
static void updateWaterFromDistance(uint16_t rawDist) {
  if (rawDist < 20 || rawDist > 4500) return;                    // out of sensible range

  // median-of-N to kill single-sample spikes
  static uint16_t win[WATER_MEDIAN_N]; static uint8_t n = 0, wi = 0;
  win[wi] = rawDist; wi = (wi + 1) % WATER_MEDIAN_N; if (n < WATER_MEDIAN_N) n++;
  uint16_t s[WATER_MEDIAN_N];
  memcpy(s, win, n * sizeof(uint16_t));
  for (uint8_t a = 1; a < n; a++) { uint16_t v = s[a]; int8_t b = a - 1;
    while (b >= 0 && s[b] > v) { s[b + 1] = s[b]; b--; } s[b + 1] = v; }
  uint16_t dist = s[n / 2];

  // rolling average: one slot every WINDOW/SLOTS seconds; published level is the
  // mean of the window (seeded instantly at boot so startup isn't blind).
  static uint16_t ring[WATER_AVG_SLOTS]; static uint8_t rn = 0, ri = 0;
  static uint32_t lastSlot = 0;
  uint32_t nowMs = millis();
  const uint32_t slotMs = (uint32_t)WATER_AVG_WINDOW_S * 1000UL / WATER_AVG_SLOTS;
  if (rn == 0 || nowMs - lastSlot >= slotMs) {
    lastSlot = nowMs;
    ring[ri] = dist; ri = (ri + 1) % WATER_AVG_SLOTS;
    if (rn < WATER_AVG_SLOTS) rn++;
  }
  uint32_t sum = 0;
  for (uint8_t k = 0; k < rn; k++) sum += ring[k];
  dist = (uint16_t)(sum / rn);

  // hysteresis: hold the published value until the average moves >= WATER_HYST_MM.
  // Slow drains still register — small changes accumulate until they cross the band.
  static uint16_t published = 0;
  if (published != 0 && (uint16_t)abs((int)dist - (int)published) < WATER_HYST_MM) dist = published;
  else published = dist;

  float col = cfg.tankFullHeightMm - ((float)dist - cfg.tankSensorOffMm);
  if (col < 0) col = 0;
  if (col > cfg.tankFullHeightMm) col = cfg.tankFullHeightMm;
  float pct = col / (float)cfg.tankFullHeightMm * 100.0f;
  portENTER_CRITICAL(&gMux);
  gWaterDist = dist; gWaterPct = pct; gWaterL = pct / 100.0f * cfg.tankCapacityL; gWaterOk = true;
  portEXIT_CRITICAL(&gMux);
}

static void readWaterA02() {                                     // UART frame parser
  static uint8_t buf[4], idx = 0;
  while (A02.available()) {
    uint8_t b = A02.read();
    if (idx == 0) { if (b == 0xFF) { buf[0] = b; idx = 1; } continue; }
    buf[idx++] = b;
    if (idx < 4) continue;
    idx = 0;
    if (((buf[0] + buf[1] + buf[2]) & 0xFF) != buf[3]) continue; // checksum
    updateWaterFromDistance((uint16_t)buf[1] << 8 | buf[2]);     // distance in mm
  }
}

static void readWaterHCSR04() {                                  // trigger/echo (RCWL-1670)
  static uint32_t last = 0;
  uint32_t now = millis();
  if (now - last < 200) return;                                  // ~5 Hz (sensor cycle is 50ms)
  last = now;
  digitalWrite(PIN_HCSR04_TRIG, LOW);  delayMicroseconds(3);
  digitalWrite(PIN_HCSR04_TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  unsigned long us = pulseIn(PIN_HCSR04_ECHO, HIGH, 30000UL);    // timeout ~5 m round trip
  if (us == 0) return;                                           // no echo this cycle
  updateWaterFromDistance((uint16_t)((float)us * 0.343f / 2.0f)); // mm = us * c / 2, c≈0.343 mm/us
}

static void readWater() {
#if WATER_SENSOR_TYPE == WATER_SENSOR_HCSR04
  readWaterHCSR04();
#else
  readWaterA02();
#endif
}

// ----------------------------------------------------------------------------
// JSON snapshot of the latest reading
// ----------------------------------------------------------------------------
static void buildLiveJson(String& out) {
  InverterData d; float wp, wl; uint16_t wd; bool wok;
  portENTER_CRITICAL(&gMux); d = gData; wp = gWaterPct; wl = gWaterL; wd = gWaterDist; wok = gWaterOk; portEXIT_CRITICAL(&gMux);

  JsonDocument doc;
  doc["online"]   = d.online;
  doc["epoch"]    = d.epoch;
  doc["ntp_ok"]   = gNtpOk;
  doc["pv_state"] = pvWorkstateStr(d.pv_workstate);

  auto put = [&](const char* k, float v) { if (!isnan(v)) doc[k] = serialized(String(v, 1)); };
  put("pv_voltage", d.pv_voltage);   put("pv_current", d.pv_current);   put("pv_power", d.pv_power);
  put("batt_voltage", d.batt_voltage); put("batt_current", d.batt_current); put("batt_power", d.batt_power);
  put("inv_voltage", d.inv_voltage); put("inv_current", d.inv_current); put("inv_power", d.inv_power);
  put("grid_voltage", d.grid_voltage); put("grid_current", d.grid_current); put("grid_power", d.grid_power);
  put("load_power", d.load_power);   put("load_current", d.load_current); put("system_load", d.system_load);
  put("bus_voltage", d.bus_voltage);
  put("ac_radiator_temp", d.ac_radiator_temp);
  put("transformer_temp", d.transformer_temp);
  put("dc_radiator_temp", d.dc_radiator_temp);
  put("rated_power", d.rated_power);
  put("total_charge_kwh", d.total_charge_kwh);
  put("total_discharge_kwh", d.total_discharge_kwh);
  put("total_buy_kwh", d.total_buy_kwh);
  put("total_sell_kwh", d.total_sell_kwh);
  put("total_load_kwh", d.total_load_kwh);
  if (d.soc >= 0) doc["soc"] = d.soc;

  // water tank
  if (wok) {
    doc["water_pct"]        = serialized(String(wp, 1));
    doc["water_litres"]     = serialized(String(wl, 0));
    doc["water_dist_mm"]    = wd;
  }
  doc["water_capacity_l"]    = cfg.tankCapacityL;
  doc["water_low_pct"]       = cfg.waterLowPct;
  doc["battery_capacity_kwh"] = serialized(String(cfg.battCapacityKwh, 2));

  JsonArray relays = doc["relays"].to<JsonArray>();
  for (int i = 0; i < 4; i++) {
    JsonObject r = relays.add<JsonObject>();
    r["ch"]   = i + 1;
    r["name"] = cfg.relayName[i];
    r["on"]   = gRelay[i];
    uint32_t offin = relayOffInS(i);
    if (offin) r["off_in_s"] = offin;
    if (gAuto[i].mode) {
      r["mode"] = gAuto[i].mode;
      if (gAuto[i].mode & 1) { r["sch_on"] = gAuto[i].onMin; r["sch_off"] = gAuto[i].offMin; }
      if (gAuto[i].mode & 2) { r["soc_on"] = gAuto[i].socOn; r["soc_off"] = gAuto[i].socOff; }
    }
  }

  JsonObject diag = doc["diag"].to<JsonObject>();
  diag["fw"]       = FW_VERSION;
  diag["rssi"]     = WiFi.isConnected() ? WiFi.RSSI() : 0;
  diag["ip"]       = WiFi.isConnected() ? WiFi.localIP().toString() : "";
  diag["heap"]     = ESP.getFreeHeap();
  diag["uptime_s"] = millis() / 1000;
  diag["sd_ok"]    = gSdReady;
  diag["wifi_drops"] = gWifiDrops;

  serializeJson(doc, out);
}

// ----------------------------------------------------------------------------
// SD logging — one CSV per day at /logs/YYYYMMDD.csv (or uptime-named if no NTP)
// ----------------------------------------------------------------------------
static const char* CSV_HEADER =
  "epoch,soc,pv_power,batt_power,batt_voltage,inv_power,load_power,grid_power,"
  "pv_voltage,grid_voltage,system_load,ac_temp,water_pct,water_litres\n";

static void logFileName(char* buf, size_t n, time_t t) {
  if (gNtpOk) { struct tm tm; localtime_r(&t, &tm); strftime(buf, n, "/logs/%Y%m%d.csv", &tm); }
  else        { snprintf(buf, n, "/logs/uptime.csv"); }
}

// Re-init the SD after a failed write (card glitch / reseat), throttled to 10s.
static void sdReinitIfNeeded() {
  static uint32_t lastTry = 0;
  if (millis() - lastTry < 10000) return;
  lastTry = millis();
#if SD_USE_SDMMC
  SD_MMC.end();
  gSdReady = SD_MMC.begin("/sdcard", true);
#else
  SD.end();
  gSdReady = SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ);
#endif
  Serial.printf("[SD] reinit %s\n", gSdReady ? "ok" : "failed");
  if (gSdReady && !SDFS.exists("/logs")) SDFS.mkdir("/logs");
}

static void logRow() {
  if (!gSdReady) { sdReinitIfNeeded(); if (!gSdReady) return; }
  InverterData d; float wp, wl; bool wok;
  portENTER_CRITICAL(&gMux); d = gData; wp = gWaterPct; wl = gWaterL; wok = gWaterOk; portEXIT_CRITICAL(&gMux);
  if (!d.online && !wok) return;                 // nothing worth logging

  char path[40];
  logFileName(path, sizeof(path), d.epoch);
  bool isNew = !SDFS.exists(path);
  File f = SDFS.open(path, FILE_APPEND);
  if (!f) { gSdReady = false; sdReinitIfNeeded(); return; }
  if (isNew) f.print(CSV_HEADER);

  char row[220];
  snprintf(row, sizeof(row),
    "%lu,%d,%.0f,%.0f,%.1f,%.0f,%.0f,%.0f,%.1f,%.1f,%.0f,%.0f,%.1f,%.0f\n",
    (unsigned long)(gNtpOk ? d.epoch : millis() / 1000),
    d.soc,
    isnan(d.pv_power) ? 0 : d.pv_power,
    isnan(d.batt_power) ? 0 : d.batt_power,
    isnan(d.batt_voltage) ? 0 : d.batt_voltage,
    isnan(d.inv_power) ? 0 : d.inv_power,
    isnan(d.load_power) ? 0 : d.load_power,
    isnan(d.grid_power) ? 0 : d.grid_power,
    isnan(d.pv_voltage) ? 0 : d.pv_voltage,
    isnan(d.grid_voltage) ? 0 : d.grid_voltage,
    isnan(d.system_load) ? 0 : d.system_load,
    isnan(d.ac_radiator_temp) ? 0 : d.ac_radiator_temp,
    wok ? wp : 0.0f,
    wok ? wl : 0.0f);
  if (f.print(row) == 0) { f.close(); gSdReady = false; sdReinitIfNeeded(); return; }
  f.close();
}

// ----------------------------------------------------------------------------
// Web routes
// ----------------------------------------------------------------------------
static void setupRoutes() {
  // Live snapshot
  server.on("/api/live", HTTP_GET, [](AsyncWebServerRequest* req) {
    String json; buildLiveJson(json);
    req->send(200, "application/json", json);
  });

  // Relay control — read all channels
  server.on("/api/control", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument d; JsonArray a = d.to<JsonArray>();
    for (int i = 0; i < 4; i++) { JsonObject r = a.add<JsonObject>();
      r["ch"] = i + 1; r["name"] = cfg.relayName[i]; r["on"] = gRelay[i];
      uint32_t offin = relayOffInS(i); if (offin) r["off_in_s"] = offin; }
    String s; serializeJson(d, s);
    req->send(200, "application/json", s);
  });

  // Relay control — set one channel: POST /api/control?ch=1..4&on=0|1 [&for_min=N] [&token=...]
  // for_min: switch on with a countdown; the relay turns itself off after N minutes.
  server.on("/api/control", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!authed(req)) { req->send(401, "application/json", "{\"error\":\"bad token\"}"); return; }
    if (!req->hasParam("ch", true) || !req->hasParam("on", true)) {
      req->send(400, "application/json", "{\"error\":\"need ch and on\"}"); return; }
    int  ch = req->getParam("ch", true)->value().toInt();
    bool on = req->getParam("on", true)->value().toInt() != 0;
    int  forMin = req->hasParam("for_min", true) ? req->getParam("for_min", true)->value().toInt() : 0;
    if (forMin < 0) forMin = 0; if (forMin > 1440) forMin = 1440;
    if (ch < 1 || ch > 4) { req->send(400, "application/json", "{\"error\":\"ch 1..4\"}"); return; }
    setRelay(ch - 1, on, forMin);
    String json; buildLiveJson(json);
    ws.textAll(json);                                  // sync every open dashboard
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // Automation rules — read all
  server.on("/api/auto", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument d; JsonArray a = d.to<JsonArray>();
    for (int i = 0; i < 4; i++) { JsonObject s = a.add<JsonObject>();
      s["ch"] = i + 1; s["mode"] = gAuto[i].mode;
      s["on_min"] = gAuto[i].onMin; s["off_min"] = gAuto[i].offMin;
      s["soc_on"] = gAuto[i].socOn; s["soc_off"] = gAuto[i].socOff; }
    String s; serializeJson(d, s);
    req->send(200, "application/json", s);
  });

  // Automation rules — set one:
  // POST ch=1..4&mode=0..3&on_min=..&off_min=..&soc_on=..&soc_off=.. [&token=...]
  // Enabling a rule applies the expected state immediately where determinable.
  server.on("/api/auto", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!authed(req)) { req->send(401, "application/json", "{\"error\":\"bad token\"}"); return; }
    if (!req->hasParam("ch", true)) { req->send(400, "application/json", "{\"error\":\"need ch\"}"); return; }
    int ch = req->getParam("ch", true)->value().toInt();
    if (ch < 1 || ch > 4) { req->send(400, "application/json", "{\"error\":\"ch 1..4\"}"); return; }
    int i = ch - 1;
    auto num = [&](const char* k, int def) {
      return req->hasParam(k, true) ? req->getParam(k, true)->value().toInt() : def; };
    int mode = num("mode",   gAuto[i].mode);
    int onM  = num("on_min", gAuto[i].onMin);
    int offM = num("off_min",gAuto[i].offMin);
    int sOn  = num("soc_on", gAuto[i].socOn);
    int sOff = num("soc_off",gAuto[i].socOff);
    if (mode < 0 || mode > 3 ||
        onM < 0 || onM > 1439 || offM < 0 || offM > 1439 ||
        sOn < 1 || sOn > 100 || sOff < 0 || sOff >= sOn ||
        ((mode & 1) && onM == offM)) {
      req->send(400, "application/json", "{\"error\":\"bad rule\"}"); return; }
    gAuto[i].mode = (uint8_t)mode; gAuto[i].onMin = (uint16_t)onM; gAuto[i].offMin = (uint16_t)offM;
    gAuto[i].socOn = (uint8_t)sOn; gAuto[i].socOff = (uint8_t)sOff;
    saveAuto();
    // Apply expected state now, where the rule fully determines it
    if (mode == 1 && gNtpOk) {
      time_t t = time(nullptr); struct tm tm; localtime_r(&t, &tm);
      bool want = windowActive(gAuto[i], tm.tm_hour * 60 + tm.tm_min);
      if (want != gRelay[i]) setRelay(i, want, -1);
    }
    // battery modes get applied by the periodic evaluator within ~10s
    String json; buildLiveJson(json);
    ws.textAll(json);
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // Settings — read
  server.on("/api/settings", HTTP_GET, [](AsyncWebServerRequest* req) {
    JsonDocument d;
    d["tank_capacity_l"]      = cfg.tankCapacityL;
    d["tank_full_height_mm"]  = cfg.tankFullHeightMm;
    d["tank_sensor_offset_mm"]= cfg.tankSensorOffMm;
    d["battery_capacity_kwh"] = serialized(String(cfg.battCapacityKwh, 2));
    d["water_low_pct"]        = cfg.waterLowPct;
    d["heater_autooff_min"]   = cfg.heaterAutoOffMin;
    d["heater_channel"]       = HEATER_CHANNEL;
    d["token_required"]       = strlen(API_TOKEN) > 0;
    JsonArray names = d["relay_names"].to<JsonArray>();
    for (int i = 0; i < 4; i++) names.add(cfg.relayName[i]);
    String s; serializeJson(d, s);
    req->send(200, "application/json", s);
  });

  // Settings — write (form-encoded POST [&token=...]). Missing fields keep current values.
  server.on("/api/settings", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!authed(req)) { req->send(401, "application/json", "{\"error\":\"bad token\"}"); return; }
    auto num = [&](const char* k, float def) {
      return req->hasParam(k, true) ? req->getParam(k, true)->value().toFloat() : def;
    };
    cfg.tankCapacityL    = (int)num("tank_capacity_l",       cfg.tankCapacityL);
    cfg.tankFullHeightMm = (int)num("tank_full_height_mm",   cfg.tankFullHeightMm);
    cfg.tankSensorOffMm  = (int)num("tank_sensor_offset_mm", cfg.tankSensorOffMm);
    cfg.battCapacityKwh  =      num("battery_capacity_kwh",  cfg.battCapacityKwh);
    cfg.waterLowPct      = (int)num("water_low_pct",         cfg.waterLowPct);
    cfg.heaterAutoOffMin = (int)num("heater_autooff_min",    cfg.heaterAutoOffMin);
    for (int i = 0; i < 4; i++) {
      String key = String("relay_name_") + (i + 1);
      if (req->hasParam(key, true)) {
        String v = req->getParam(key, true)->value(); v.trim();
        if (v.length() > 0 && v.length() <= 24) cfg.relayName[i] = v;
      }
    }
    if (cfg.tankCapacityL    < 1) cfg.tankCapacityL    = 1;     // guard against /0 and nonsense
    if (cfg.tankFullHeightMm < 1) cfg.tankFullHeightMm = 1;
    if (cfg.tankSensorOffMm  < 0) cfg.tankSensorOffMm  = 0;
    if (cfg.battCapacityKwh  < 0) cfg.battCapacityKwh  = 0;
    if (cfg.waterLowPct < 0)  cfg.waterLowPct = 0;
    if (cfg.waterLowPct > 90) cfg.waterLowPct = 90;
    if (cfg.heaterAutoOffMin < 0)    cfg.heaterAutoOffMin = 0;
    if (cfg.heaterAutoOffMin > 1440) cfg.heaterAutoOffMin = 1440;
    saveSettings();
    String json; buildLiveJson(json);
    ws.textAll(json);                                  // new names/thresholds everywhere
    req->send(200, "application/json", "{\"ok\":true}");
  });

  // List available log files
  server.on("/api/days", HTTP_GET, [](AsyncWebServerRequest* req) {
    String json = "[";
    if (gSdReady) {
      File dir = SDFS.open("/logs");
      if (dir) {
        File e = dir.openNextFile();
        bool first = true;
        while (e) {
          if (!e.isDirectory()) {
            if (!first) json += ",";
            json += "\""; json += e.name(); json += "\"";
            first = false;
          }
          e = dir.openNextFile();
        }
      }
    }
    json += "]";
    req->send(200, "application/json", json);
  });

  // Raw CSV history for a given day: /api/history?date=YYYYMMDD
  server.on("/api/history", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (!gSdReady) { req->send(503, "text/plain", "SD not available"); return; }
    String date = req->hasParam("date") ? req->getParam("date")->value() : "";
    char path[40];
    if (date.length()) snprintf(path, sizeof(path), "/logs/%s.csv", date.c_str());
    else               snprintf(path, sizeof(path), "/logs/uptime.csv");
    if (!SDFS.exists(path)) { req->send(404, "text/plain", "no data for that day"); return; }
    req->send(SDFS, path, "text/csv");
  });

  // Modbus diagnostics — raw probe / address scan (read-only bus transactions):
  //   /api/mbtest                      one read, addr 4, reg 15201
  //   /api/mbtest?addr=1&reg=15201     custom address/register
  //   /api/mbtest?scan=1               try addresses 1..8, report any reply
  //   /api/mbtest?scan=1&baud=9600     scan at another baud (restored after)
  server.on("/api/mbtest", HTTP_GET, [](AsyncWebServerRequest* req) {
    if (gMbBusy) { req->send(503, "application/json", "{\"error\":\"bus busy, retry\"}"); return; }
    gMbBusy = true;
    int addr = req->hasParam("addr") ? req->getParam("addr")->value().toInt() : MB_SLAVE_ADDR;
    int reg  = req->hasParam("reg")  ? req->getParam("reg")->value().toInt()  : 15201;
    int cnt  = req->hasParam("count")? req->getParam("count")->value().toInt(): 1;
    int baud = req->hasParam("baud") ? req->getParam("baud")->value().toInt() : MB_BAUD;
    if (cnt < 1) cnt = 1; if (cnt > 8) cnt = 8;
    if (addr < 1) addr = 1; if (addr > 247) addr = 247;
    if (baud != MB_BAUD) RS485.updateBaudRate(baud);
    JsonDocument d;
    d["baud"] = baud; d["reg"] = reg;
    if (req->hasParam("scan")) {
      JsonArray a = d["scan"].to<JsonArray>();
      for (int A = 1; A <= 8; A++) {
        uint8_t rx[64]; String s;
        int n = mbProbe((uint8_t)A, (uint16_t)reg, 1, rx, sizeof(rx), s, 250);
        if (n > 0) { JsonObject o = a.add<JsonObject>();
          o["addr"] = A; o["n"] = n; o["rx"] = hexs(rx, n); }
      }
      d["hint"] = "empty scan = nothing electrical reached us; entries = someone answered";
    } else {
      uint8_t rx[80]; String s;
      int n = mbProbe((uint8_t)addr, (uint16_t)reg, (uint16_t)cnt, rx, sizeof(rx), s);
      d["addr"] = addr; d["sent"] = s; d["n"] = n;
      d["rx"] = n ? hexs(rx, n > 64 ? 64 : n) : "";
      if (n >= 5) { uint16_t c = crc16mb(rx, n - 2);
        d["crc_ok"] = (rx[n - 2] == (c & 0xFF) && rx[n - 1] == (c >> 8)); }
    }
    if (baud != MB_BAUD) RS485.updateBaudRate(MB_BAUD);
    String out; serializeJson(d, out);
    gMbBusy = false;
    req->send(200, "application/json", out);
  });

  // Purge history — deletes every CSV in /logs (token-gated like all mutations):
  //   curl -X POST "http://must.local/api/purge"          (add -d "token=..." if set)
  // Settings/automation rules live in NVS and are untouched. Logging resumes
  // within a minute on a fresh file.
  server.on("/api/purge", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!authed(req)) { req->send(401, "application/json", "{\"error\":\"bad token\"}"); return; }
    if (!gSdReady) { req->send(503, "application/json", "{\"error\":\"sd not ready\"}"); return; }
    int removed = 0, failed = 0;
    // delete in passes: grab a small batch of names, close dir, remove, rescan.
    // constant memory — safe on the async task's small stack.
    for (int pass = 0; pass < 200; pass++) {
      String batch[8]; int n = 0;
      File dir = SDFS.open("/logs");
      if (!dir) break;
      File e = dir.openNextFile();
      while (e && n < 8) {
        if (!e.isDirectory()) batch[n++] = String("/logs/") + e.name();
        e = dir.openNextFile();
      }
      dir.close();
      if (n == 0) break;
      for (int i = 0; i < n; i++) { if (SDFS.remove(batch[i])) removed++; else failed++; }
      if (failed > 20) break;                        // don't spin forever on a sick card
    }
    Serial.printf("[purge] removed %d log file(s), %d failed\n", removed, failed);
    String out = String("{\"ok\":true,\"removed\":") + removed + ",\"failed\":" + failed + "}";
    req->send(200, "application/json", out);
  });

  // Dashboard OTA — upload a new index.html to the SD card over the network:
  //   curl -F "file=@sdcard/index.html" "http://must.local/api/upload"
  // (append ?token=... when API_TOKEN is set). Writes to /index.tmp, then swaps
  // atomically, so a broken transfer can't leave a half-written dashboard.
  server.on("/api/upload", HTTP_POST,
    [](AsyncWebServerRequest* req) {
      bool authok = strlen(API_TOKEN) == 0 ||
                    (req->hasParam("token") && req->getParam("token")->value() == API_TOKEN);
      if (!authok) { req->send(401, "application/json", "{\"error\":\"bad token\"}"); return; }
      bool ok = gUpOk && SDFS.exists("/index.tmp");
      if (ok) { SDFS.remove("/index.html"); ok = SDFS.rename("/index.tmp", "/index.html"); }
      Serial.printf("[upload] dashboard update %s\n", ok ? "ok" : "FAILED");
      req->send(ok ? 200 : 500, "application/json",
                ok ? "{\"ok\":true}" : "{\"error\":\"write failed\"}");
    },
    [](AsyncWebServerRequest* req, String fn, size_t index, uint8_t* data, size_t len, bool final) {
      bool authok = strlen(API_TOKEN) == 0 ||
                    (req->hasParam("token") && req->getParam("token")->value() == API_TOKEN);
      if (!authok || !gSdReady) { gUpOk = false; return; }
      if (index == 0) { SDFS.remove("/index.tmp"); gUpFile = SDFS.open("/index.tmp", FILE_WRITE); gUpOk = (bool)gUpFile; }
      if (gUpFile && len && gUpOk) { if (gUpFile.write(data, len) != len) gUpOk = false; }
      if (final && gUpFile) gUpFile.close();
    });

  // Wi-Fi setup page — always available at /setup (and the landing page in AP mode).
  // Saves credentials to NVS (they override config.h) and reboots.
  server.on("/setup", HTTP_GET, [](AsyncWebServerRequest* req) {
    req->send(200, "text/html",
      "<!doctype html><meta name=viewport content='width=device-width,initial-scale=1'>"
      "<body style='font-family:system-ui;background:#000;color:#eee;display:flex;justify-content:center'>"
      "<form method=POST action=/setup style='margin-top:12vh;width:min(92vw,360px)'>"
      "<h2>Wi-Fi setup</h2>"
      "<p style='color:#999;font-size:14px'>Enter your network. The device reboots and joins it.</p>"
      "<label>SSID<br><input name=ssid required style='width:100%;padding:10px;margin:6px 0 14px;"
      "background:#111;color:#eee;border:1px solid #333;border-radius:8px'></label><br>"
      "<label>Password<br><input name=pass type=password style='width:100%;padding:10px;margin:6px 0 18px;"
      "background:#111;color:#eee;border:1px solid #333;border-radius:8px'></label><br>"
      "<button style='padding:11px 22px;border-radius:8px;border:0;background:#38BDF8;font-weight:600'>"
      "Save &amp; reboot</button></form>");
  });
  server.on("/setup", HTTP_POST, [](AsyncWebServerRequest* req) {
    if (!req->hasParam("ssid", true)) { req->send(400, "text/plain", "need ssid"); return; }
    prefs.putString("wssid", req->getParam("ssid", true)->value());
    prefs.putString("wpass", req->hasParam("pass", true) ? req->getParam("pass", true)->value() : "");
    req->send(200, "text/html", "<body style='font-family:system-ui;background:#000;color:#eee'>"
                                "<h2>Saved — rebooting…</h2>Reconnect to your normal Wi-Fi.</body>");
    delay(600);
    ESP.restart();
  });

  // Dashboard + any other static asset served straight off the SD card.
  // no-store: the browser always fetches the current index.html — no stale-cache
  // surprises after updating the SD card. LAN-local, so the cost is negligible.
  if (gSdReady) {
    server.serveStatic("/", SDFS, "/").setDefaultFile("index.html").setCacheControl("no-store");
  }
  server.onNotFound([](AsyncWebServerRequest* req) {
    req->send(404, "text/plain", "Not found. Put index.html on the SD card root.");
  });

  server.addHandler(&ws);
  server.begin();
}

// ----------------------------------------------------------------------------
static void initSD() {
#if SD_USE_SDMMC
  SD_MMC.setPins(PIN_SDMMC_CLK, PIN_SDMMC_CMD, PIN_SDMMC_D0);
  gSdReady = SD_MMC.begin("/sdcard", true);   // 1-bit mode
#else
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  gSdReady = SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ);
#endif
  if (gSdReady && !SDFS.exists("/logs")) SDFS.mkdir("/logs");
  Serial.printf("[SD] %s\n", gSdReady ? "ready" : "FAILED (check wiring / card)");
}

bool gApMode = false;

static void startNetworkServices() {          // once, when Wi-Fi first connects
  static bool started = false;
  if (started) return;
  started = true;
  Serial.printf("[WiFi] %s  http://%s.local/\n", WiFi.localIP().toString().c_str(), MDNS_HOSTNAME);
  if (MDNS.begin(MDNS_HOSTNAME)) MDNS.addService("http", "tcp", 80);
  configTzTime(TZ_STRING, NTP_SERVER);        // SNTP keeps retrying in the background
#if OTA_ENABLE
  ArduinoOTA.setHostname(MDNS_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { for (int i = 0; i < 4; i++) driveRelay(i, false); });  // loads off while flashing
  ArduinoOTA.begin();
  Serial.println("[OTA] ready (pio run -t upload --upload-port " MDNS_HOSTNAME ".local)");
#endif
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.printf("\n[Home Monitor] v%s starting\n", FW_VERSION);

  loadSettings();
  loadAuto();
  initRelays();                                 // force relays OFF before anything else

  RS485.begin(MB_BAUD, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
  mb.begin(&RS485, MB_SLAVE_ADDR, PIN_RS485_DE);

#if WATER_SENSOR_TYPE == WATER_SENSOR_HCSR04
  pinMode(PIN_HCSR04_TRIG, OUTPUT); digitalWrite(PIN_HCSR04_TRIG, LOW);
  pinMode(PIN_HCSR04_ECHO, INPUT_PULLDOWN);                 // pulldown: a disconnected sensor reads 0, not noise
#else
  A02.begin(A02_BAUD, SERIAL_8N1, PIN_A02_RX, PIN_A02_TX);   // A02YYUW UART sensor
#endif

  initSD();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(cfg.wifiSsid.c_str(), cfg.wifiPass.c_str());
  Serial.printf("[WiFi] connecting to %s", cfg.wifiSsid.c_str());
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_CONNECT_TIMEOUT_MS) { delay(300); Serial.print("."); }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    startNetworkServices();
  } else {
#if WIFI_PORTAL_ENABLE
    // Can't join (yet) — open a setup AP for provisioning, but keep STA alive and
    // retrying underneath: after a power cut the router often boots minutes after
    // the ESP, and setup mode must not be a dead end.
    gApMode = true;
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(WIFI_AP_NAME);
    WiFi.begin(cfg.wifiSsid.c_str(), cfg.wifiPass.c_str());
    Serial.printf("[WiFi] couldn't join '%s' yet — setup AP '%s' at http://%s/setup"
                  " (still retrying the network in background)\n",
                  cfg.wifiSsid.c_str(), WIFI_AP_NAME, WiFi.softAPIP().toString().c_str());
#else
    Serial.println("[WiFi] not connected — running headless; will keep retrying");
#endif
  }

  setupRoutes();
}

void loop() {
  uint32_t now = millis();

#if OTA_ENABLE
  ArduinoOTA.handle();
#endif

  readWater();                                  // sample the water sensor (A02 stream or HC-SR04 ping)

  // AP-mode escape hatch: while in setup mode, keep trying the stored network
  // every 30s and leave AP mode automatically once it's joinable (typical after
  // a power cut where the router boots slower than the ESP). Retries pause while
  // someone is actually connected to the setup AP configuring things.
  static uint32_t lastApRetry = 0;
  if (gApMode && now - lastApRetry >= 30000) {
    lastApRetry = now;
    if (WiFi.status() == WL_CONNECTED) {
      Serial.printf("[WiFi] network is back — leaving setup mode: %s\n",
                    WiFi.localIP().toString().c_str());
      WiFi.softAPdisconnect(true);
      WiFi.mode(WIFI_STA);
      gApMode = false;
      startNetworkServices();
    } else if (WiFi.softAPgetStationNum() == 0) {
      WiFi.begin(cfg.wifiSsid.c_str(), cfg.wifiPass.c_str());
    }
  }

  // Wi-Fi recovery — escalating (not in AP mode):
  //   stage 1: WiFi.reconnect() each 15s
  //   stage 2: after 4 failed cycles (~1 min), full disconnect+begin (fixes the
  //            known ESP32 state where reconnect() alone never succeeds)
  //   stage 3: offline >5 min, reboot as last resort
  // On regaining Wi-Fi, mDNS is restarted (the responder often dies silently
  // after a drop, leaving the device reachable by IP but not as must.local).
  static uint32_t lastWifiCheck = 0, wifiDownSince = 0;
  static uint8_t  failedCycles = 0;
  static bool     wasConnected = true;
  if (!gApMode && now - lastWifiCheck >= 15000) {
    lastWifiCheck = now;
    if (WiFi.status() != WL_CONNECTED) {
      if (wifiDownSince == 0) wifiDownSince = now;
      failedCycles++;
      gWifiDrops += (wasConnected ? 1 : 0);
      wasConnected = false;
      if (now - wifiDownSince > 300000UL) {              // 5 min: reboot
        Serial.println("[WiFi] down >5min — rebooting");
        delay(200);
        ESP.restart();
      } else if (failedCycles >= 4) {                    // ~1 min: full rejoin
        Serial.println("[WiFi] reconnect() not working — full rejoin");
        WiFi.disconnect(true, false);
        delay(100);
        WiFi.begin(cfg.wifiSsid.c_str(), cfg.wifiPass.c_str());
        failedCycles = 0;
      } else {
        Serial.println("[WiFi] reconnecting…");
        WiFi.reconnect();
      }
    } else {
      if (!wasConnected) {                               // just recovered
        Serial.printf("[WiFi] recovered: %s\n", WiFi.localIP().toString().c_str());
        MDNS.end();                                      // responder often dead after a drop
        if (MDNS.begin(MDNS_HOSTNAME)) MDNS.addService("http", "tcp", 80);
      }
      wasConnected = true;
      wifiDownSince = 0;
      failedCycles = 0;
      startNetworkServices();                            // first join after headless boot
    }
  }

  // NTP: SNTP retries in the background; flip gNtpOk when the clock becomes sane.
  if (!gNtpOk && time(nullptr) > 1700000000) {
    gNtpOk = true;
    Serial.println("[time] NTP synced");
  }

  // Countdown auto-off (any channel with a deadline armed)
  bool relayChanged = false;
  for (int i = 0; i < 4; i++) {
    if (gRelay[i] && gOffDeadline[i] && (int32_t)(now - gOffDeadline[i]) >= 0) {
      Serial.printf("[relay] countdown auto-off: %s\n", cfg.relayName[i].c_str());
      setRelay(i, false);
      relayChanged = true;
    }
  }

  // Mode 1 (time only): edge-triggered at the ON/OFF minute — manual override
  // stays possible inside the window. Requires real time.
  if (gNtpOk) {
    static int lastMin = -1;
    time_t t = time(nullptr); struct tm tm; localtime_r(&t, &tm);
    int m = tm.tm_hour * 60 + tm.tm_min;
    if (m != lastMin) {
      lastMin = m;
      for (int i = 0; i < 4; i++) {
        if (gAuto[i].mode != 1) continue;
        if (m == gAuto[i].onMin  && !gRelay[i]) { Serial.printf("[auto] time ON: %s\n",  cfg.relayName[i].c_str()); setRelay(i, true, -1); relayChanged = true; }
        if (m == gAuto[i].offMin &&  gRelay[i]) { Serial.printf("[auto] time OFF: %s\n", cfg.relayName[i].c_str()); setRelay(i, false);    relayChanged = true; }
      }
    }
  }

  // Modes 2/3 (battery, time+battery): continuously enforced every 10s with
  // SOC hysteresis. The rule owns the relay while enabled — manual flips get
  // corrected on the next evaluation. No action without battery data.
  static uint32_t lastAutoEval = 0;
  if (now - lastAutoEval >= 10000) {
    lastAutoEval = now;
    InverterData d;
    portENTER_CRITICAL(&gMux); d = gData; portEXIT_CRITICAL(&gMux);
    int soc = (d.online && d.soc >= 0) ? d.soc : -1;
    int m = -1;
    if (gNtpOk) { time_t t = time(nullptr); struct tm tm; localtime_r(&t, &tm); m = tm.tm_hour * 60 + tm.tm_min; }
    for (int i = 0; i < 4; i++) {
      const AutoRule& A = gAuto[i];
      if (A.mode < 2) continue;
      bool needTime = (A.mode == 3);
      if (needTime && m < 0) continue;                       // no clock yet
      bool inWin = !needTime || windowActive(A, m);
      if (!inWin) {                                          // outside window -> OFF
        if (gRelay[i]) { Serial.printf("[auto] window OFF: %s\n", cfg.relayName[i].c_str()); setRelay(i, false); relayChanged = true; }
        continue;
      }
      if (soc < 0) continue;                                 // no battery data -> hold state
      if (soc >= A.socOn && !gRelay[i]) {
        Serial.printf("[auto] SOC %d%% >= %d%% ON: %s\n", soc, A.socOn, cfg.relayName[i].c_str());
        setRelay(i, true, -1); relayChanged = true;
      } else if (soc <= A.socOff && gRelay[i]) {
        Serial.printf("[auto] SOC %d%% <= %d%% OFF: %s\n", soc, A.socOff, cfg.relayName[i].c_str());
        setRelay(i, false); relayChanged = true;
      }
    }
  }

  if (relayChanged) { String json; buildLiveJson(json); ws.textAll(json); }

  // Inverter poll — backs off to a slow retry while the inverter is unreachable,
  // so an offline inverter doesn't keep blocking the loop for ~2.4s every cycle.
  static bool     invOffline   = false;
  static uint32_t lastInvPoll  = 0;
  uint32_t invInterval = invOffline ? 15000UL : POLL_INTERVAL_MS;
  if (!gMbBusy && now - lastInvPoll >= invInterval) {
    lastInvPoll = now;
    gMbBusy = true;
    InverterData d;
    bool ok = pollInverter(mb, d);
    gMbBusy = false;
    if (gNtpOk) d.epoch = time(nullptr);
    portENTER_CRITICAL(&gMux); gData = d; portEXIT_CRITICAL(&gMux);
    if (!ok && !invOffline)
      Serial.println("[modbus] no reply — check baud(19200)/addr(4)/RS485 wiring & DE pin; retrying every 15s");
    invOffline = !ok;
  }

  // Live push to dashboards — every cycle regardless of inverter state,
  // so water, relays, and diagnostics keep streaming.
  if (now - lastPoll >= POLL_INTERVAL_MS) {
    lastPoll = now;
    String json; buildLiveJson(json);
    ws.textAll(json);
  }

  if (now - lastLog >= LOG_INTERVAL_MS) { lastLog = now; logRow(); }

  static uint32_t lastClean = 0;
  if (now - lastClean >= 1000) { lastClean = now; ws.cleanupClients(); }
}
