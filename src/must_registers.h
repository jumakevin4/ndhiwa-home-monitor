#pragma once
#include <Arduino.h>
#include "modbus_rtu.h"
#include "config.h"

// =============================================================================
//  MUST PV18 / PH18 / PV19 register map (holding registers, function 0x03).
//  Addresses and scaling derived from the community ESPHome config. The device
//  exposes a flat holding-register space; we read it in four contiguous blocks
//  to minimise round-trips.
// =============================================================================

// Block start addresses and lengths
static const uint16_t BLK_CHG_START = 15201; static const uint16_t BLK_CHG_LEN = 21; // 15201..15221
static const uint16_t BLK_INV_START = 25201; static const uint16_t BLK_INV_LEN = 16; // 25201..25216
static const uint16_t BLK_EXT_START = 25233; static const uint16_t BLK_EXT_LEN = 45; // 25233..25277
static const uint16_t REG_SOC       = 44180;                                          // PV18/PH18 + CAN BMS

static inline int16_t  s16(uint16_t v) { return (int16_t)v; }

// All decoded values in engineering units. NaN / -1 mean "not read this cycle".
struct InverterData {
  // charger / PV
  uint16_t pv_workstate = 0;     // 0 init, 1 selftest, 2 work, 3 stop
  uint16_t mppt_state   = 0;
  uint16_t charging_state = 0;
  float pv_voltage   = NAN;      // V
  float pv_batt_voltage = NAN;   // V (charger-side)
  float pv_current   = NAN;      // A
  float pv_power     = NAN;      // W
  float pv_radiator_temp = NAN;  // °C
  float pv_today_kwh = NAN;      // computed from energy counters, kWh

  // inverter core
  uint16_t inv_workstate = 0;
  float batt_voltage = NAN;      // V (inverter-side)
  float inv_voltage  = NAN;      // V (AC output)
  float grid_voltage = NAN;      // V
  float bus_voltage  = NAN;      // V
  float inv_current  = NAN;      // A
  float grid_current = NAN;      // A
  float load_current = NAN;      // A
  float inv_power    = NAN;      // W (inverter output)
  float grid_power   = NAN;      // W (signed, see GRID_POWER_SIGN)
  float load_power   = NAN;      // W
  float system_load  = NAN;      // %

  // temps / relays / battery
  float ac_radiator_temp = NAN;  // °C
  float transformer_temp = NAN;  // °C
  float dc_radiator_temp = NAN;  // °C
  float batt_power   = NAN;      // W (signed, see BATTERY_POWER_SIGN)
  float batt_current = NAN;      // A (signed)
  float rated_power  = NAN;      // W
  int   soc          = -1;       // % (-1 if unsupported / unread)

  // accumulated energy (kWh)
  float total_charge_kwh    = NAN;
  float total_discharge_kwh = NAN;
  float total_buy_kwh       = NAN;
  float total_sell_kwh      = NAN;
  float total_load_kwh      = NAN;

  bool  online = false;          // did this cycle get valid data?
  uint32_t epoch = 0;            // unix time of sample (0 if no NTP)
};

// Combine MUST's MWh + 0.1kWh counter pair into a single kWh figure.
static inline float energyPair(uint16_t mwh_reg, uint16_t kwh_reg) {
  return mwh_reg * 1000.0f + kwh_reg * 0.1f;
}

// Poll the inverter and fill `d`. Returns true if the core blocks were read.
inline bool pollInverter(ModbusRTU& mb, InverterData& d) {
  uint16_t chg[BLK_CHG_LEN];
  uint16_t inv[BLK_INV_LEN];
  uint16_t ext[BLK_EXT_LEN];

  bool okChg = mb.readHolding(BLK_CHG_START, BLK_CHG_LEN, chg, MB_RESPONSE_TIMEOUT);
  delay(MB_INTERFRAME_MS);
  bool okInv = mb.readHolding(BLK_INV_START, BLK_INV_LEN, inv, MB_RESPONSE_TIMEOUT);
  delay(MB_INTERFRAME_MS);
  bool okExt = mb.readHolding(BLK_EXT_START, BLK_EXT_LEN, ext, MB_RESPONSE_TIMEOUT);

  if (okChg) {
    d.pv_workstate     = chg[0];                 // 15201
    d.mppt_state       = chg[1];                 // 15202
    d.charging_state   = chg[2];                 // 15203
    d.pv_voltage       = chg[4]  * 0.1f;         // 15205
    d.pv_batt_voltage  = chg[5]  * 0.1f;         // 15206
    d.pv_current       = chg[6]  * 0.1f;         // 15207
    d.pv_power         = chg[7];                 // 15208 (W)
    d.pv_radiator_temp = chg[8];                 // 15209
    d.total_charge_kwh = energyPair(chg[16], chg[17]); // 15217/15218
  }

  if (okInv) {
    d.inv_workstate = inv[0];                    // 25201
    d.batt_voltage  = inv[4]  * 0.1f;            // 25205
    d.inv_voltage   = inv[5]  * 0.1f;            // 25206
    d.grid_voltage  = inv[6]  * 0.1f;            // 25207
    d.bus_voltage   = inv[7]  * 0.1f;            // 25208
    d.inv_current   = inv[9]  * 0.1f;            // 25210
    d.grid_current  = inv[10] * 0.1f;            // 25211
    d.load_current  = inv[11] * 0.1f;            // 25212
    d.inv_power     = inv[12];                   // 25213 (W)
    d.grid_power    = s16(inv[13]) * (float)GRID_POWER_SIGN; // 25214 (signed)
    d.load_power    = inv[14];                   // 25215 (W)
    d.system_load   = inv[15];                   // 25216 (%)
  }

  if (okExt) {
    d.ac_radiator_temp = ext[0];                 // 25233
    d.transformer_temp = ext[1];                 // 25234
    d.dc_radiator_temp = ext[2];                 // 25235
    d.total_discharge_kwh = energyPair(ext[14], ext[15]); // 25247/25248
    d.total_buy_kwh       = energyPair(ext[16], ext[17]); // 25249/25250
    d.total_sell_kwh      = energyPair(ext[18], ext[19]); // 25251/25252
    d.total_load_kwh      = energyPair(ext[20], ext[21]); // 25253/25254
    d.batt_power   = s16(ext[40]) * (float)BATTERY_POWER_SIGN; // 25273 (signed W)
    d.batt_current = s16(ext[41]);               // 25274 (signed A)
    d.rated_power  = ext[44];                    // 25277 (W)
  }

  // SOC lives outside the blocks and isn't present on every model — best effort.
  uint16_t socReg;
  if (mb.readHolding(REG_SOC, 1, &socReg, MB_RESPONSE_TIMEOUT)) {
    if (socReg <= 100) d.soc = socReg;
  }

  d.online = okInv || okChg;
  return d.online;
}

inline const char* pvWorkstateStr(uint16_t v) {
  switch (v) { case 0: return "Init"; case 1: return "Self-test";
               case 2: return "Working"; case 3: return "Stopped"; default: return "Unknown"; }
}
