#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <cstdint>

namespace slave_hw {

class As5600Driver {
 public:
  As5600Driver(uint32_t sda_pin, uint32_t scl_pin) : wire_(sda_pin, scl_pin) {}

  void begin() {
    wire_.begin();
    wire_.setClock(400000);
  }

  // Sudut mentah 0..360 derajat; false jika I2C gagal
  bool read_raw_deg(float& out_deg) {
    uint8_t buf[2];
    if (!read_regs(kRegRawAngle, buf, 2)) return false;
    const uint16_t raw = static_cast<uint16_t>(((buf[0] & 0x0F) << 8) | buf[1]);
    out_deg = static_cast<float>(raw) * (360.0f / 4096.0f);
    return true;
  }

  // Bit MD register STATUS
  bool magnet_detected() {
    uint8_t status = 0;
    return read_regs(kRegStatus, &status, 1) && (status & 0x20) != 0;
  }

 private:
  bool read_regs(uint8_t reg, uint8_t* out, uint8_t n) {
    wire_.beginTransmission(kAddr);
    wire_.write(reg);
    if (wire_.endTransmission(false) != 0) return false;
    if (wire_.requestFrom(kAddr, n) != n) return false;
    for (uint8_t i = 0; i < n; ++i) out[i] = wire_.read();
    return true;
  }

  static constexpr uint8_t kAddr = 0x36;
  static constexpr uint8_t kRegStatus = 0x0B;
  static constexpr uint8_t kRegRawAngle = 0x0C;
  TwoWire wire_;
};

}  // namespace slave_hw