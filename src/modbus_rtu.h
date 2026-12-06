#pragma once
#include <Arduino.h>

// Minimal Modbus RTU master for reading holding registers (function 0x03)
// over RS485, with optional DE/RE direction-pin handling. Half-duplex, blocking
// — which is exactly right for a single-master telemetry poll loop.
class ModbusRTU {
public:
  void begin(HardwareSerial* serial, uint8_t slaveAddr, int dePin) {
    _serial = serial;
    _addr = slaveAddr;
    _de = dePin;
    if (_de >= 0) {
      pinMode(_de, OUTPUT);
      digitalWrite(_de, LOW);          // start in receive mode
    }
  }

  // Read `count` holding registers starting at `startReg` into `out`.
  // Returns true on a CRC-valid reply of the expected length.
  bool readHolding(uint16_t startReg, uint16_t count, uint16_t* out,
                   uint16_t responseTimeoutMs = 600) {
    uint8_t req[8];
    req[0] = _addr;
    req[1] = 0x03;
    req[2] = highByte(startReg);
    req[3] = lowByte(startReg);
    req[4] = highByte(count);
    req[5] = lowByte(count);
    uint16_t crc = crc16(req, 6);
    req[6] = lowByte(crc);             // Modbus CRC is little-endian on the wire
    req[7] = highByte(crc);

    // flush any stale bytes
    while (_serial->available()) _serial->read();

    setTx();
    _serial->write(req, 8);
    _serial->flush();                  // blocks until the last bit is shifted out
    setRx();

    const uint8_t expected = 5 + 2 * count;  // addr+fc+len + data + crc
    uint8_t buf[260];
    uint16_t idx = 0;
    uint32_t start = millis();
    const uint32_t t0 = start;               // hard wall-clock cap
    while (idx < expected && (millis() - start) < responseTimeoutMs
                          && (millis() - t0) < (uint32_t)responseTimeoutMs * 2) {
      if (_serial->available()) {
        buf[idx++] = _serial->read();
        start = millis();              // reset on each byte (inter-char)
      }
    }
    if (idx < expected) return false;                 // timeout / short frame
    if (buf[0] != _addr || buf[1] != 0x03) return false;  // wrong device / exception
    if (buf[2] != 2 * count) return false;            // byte count mismatch
    uint16_t got = (uint16_t)buf[expected - 1] << 8 | buf[expected - 2];
    if (got != crc16(buf, expected - 2)) return false;

    for (uint16_t i = 0; i < count; i++) {
      out[i] = (uint16_t)buf[3 + 2 * i] << 8 | buf[4 + 2 * i];
    }
    return true;
  }

private:
  HardwareSerial* _serial = nullptr;
  uint8_t _addr = 4;
  int _de = -1;

  void setTx() { if (_de >= 0) { digitalWrite(_de, HIGH); delayMicroseconds(50); } }
  void setRx() { if (_de >= 0) { digitalWrite(_de, LOW); } }

  static uint16_t crc16(const uint8_t* data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
      crc ^= data[i];
      for (uint8_t b = 0; b < 8; b++) {
        if (crc & 1) crc = (crc >> 1) ^ 0xA001;
        else         crc >>= 1;
      }
    }
    return crc;
  }
};
