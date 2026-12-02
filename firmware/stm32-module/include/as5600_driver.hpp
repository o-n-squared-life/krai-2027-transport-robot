#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <cstdint>
#include <tr/kinematics.hpp>

namespace slave_hw {

class As5600Driver {
 public:
  As5600Driver(uint32_t sda_pin, uint32_t scl_pin) : wire_(sda_pin, scl_pin) {}

  void begin() {
    wire_.begin();
    wire_.setClock(400000);
  }

  // Return true jika I2C sehat; out_rad berada di [-pi, pi]
  bool read_angle_rad(float zero_offset_rad, float sign, float& out_rad) {
    wire_.beginTransmission(kAddr);
    wire_.write(kRegRawAngle);
    if (wire_.endTransmission(false) != 0) return false;
    if (wire_.requestFrom(kAddr, static_cast<uint8_t>(2)) != 2) return false;

    const uint8_t hi = wire_.read();
    const uint8_t lo = wire_.read();
    const uint16_t raw = static_cast<uint16_t>(((hi & 0x0F) << 8) | lo);

    const float rad = (static_cast<float>(raw) * (2.0f * tr::kPi) / 4096.0f) -
                      zero_offset_rad;
    out_rad = tr::wrap_angle(rad * sign);
    return true;
  }

 private:
  static constexpr uint8_t kAddr = 0x36;
  static constexpr uint8_t kRegRawAngle = 0x0C;
  TwoWire wire_;
};

}  // namespace slave_hw