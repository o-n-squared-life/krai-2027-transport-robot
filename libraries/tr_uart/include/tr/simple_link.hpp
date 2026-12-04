#pragma once

// Komunikasi satu arah Teensy -> modul, sama dengan format prhyg/module:
//   0xAA | float angle_deg | float speed_pwm | XOR(payload)
// Tanpa ID, session, atau feedback: modul ditentukan oleh port UART.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace tr {
namespace simple {

constexpr uint8_t kHeader = 0xAA;
constexpr size_t kPayloadSize = 8;
constexpr size_t kFrameSize = kPayloadSize + 2;
constexpr uint32_t kBaud = 115200;
constexpr uint32_t kCmdTimeoutMs = 500;  // modul berhenti jika perintah putus

struct DriveCmd {
  float angle_deg;  // target steering, +CCW, 0 = roda ke depan
  float speed_pwm;  // -255..255
};

inline uint8_t checksum(const uint8_t* data, size_t size) {
  uint8_t sum = 0;
  for (size_t i = 0; i < size; ++i) sum ^= data[i];
  return sum;
}

inline void encode(const DriveCmd& cmd, uint8_t (&out)[kFrameSize]) {
  out[0] = kHeader;
  memcpy(&out[1], &cmd.angle_deg, 4);
  memcpy(&out[5], &cmd.speed_pwm, 4);
  out[kFrameSize - 1] = checksum(&out[1], kPayloadSize);
}

class Parser {
 public:
  // Return true jika satu perintah utuh dan valid diterima
  bool feed(uint8_t byte, DriveCmd& out) {
    if (waiting_header_) {
      if (byte == kHeader) {
        waiting_header_ = false;
        index_ = 0;
      }
      return false;
    }
    buf_[index_++] = byte;
    if (index_ < kPayloadSize + 1) return false;

    waiting_header_ = true;
    if (checksum(buf_, kPayloadSize) != buf_[kPayloadSize]) return false;

    DriveCmd cmd{};
    memcpy(&cmd.angle_deg, &buf_[0], 4);
    memcpy(&cmd.speed_pwm, &buf_[4], 4);
    if (!std::isfinite(cmd.angle_deg) || !std::isfinite(cmd.speed_pwm)) {
      return false;
    }
    out = cmd;
    return true;
  }

 private:
  uint8_t buf_[kPayloadSize + 1]{};
  size_t index_ = 0;
  bool waiting_header_ = true;
};

}  // namespace simple
}  // namespace tr
