#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace tr {

constexpr uint8_t kFrameHeader = 0xAA;
constexpr uint8_t kProtocolVersion = 1;
constexpr size_t kMaxPayloadBytes = 32;
constexpr uint32_t kWatchdogTimeoutMs = 120;  // rentang aman 100-150 ms

enum class MsgType : uint8_t {
  kModuleCommand = 1,
  kModuleFeedback = 2,
};

enum CommandFlags : uint8_t {
  kCmdNone = 0,
  kCmdEnable = 1 << 0,
  kCmdClearFault = 1 << 1,
};

enum FaultCode : uint8_t {
  kFaultNone = 0,
  kFaultWatchdog = 1,
  kFaultSensor = 2,
  kFaultUnhomed = 3,
  kFaultUnknown = 255,
};

#pragma pack(push, 1)
struct FrameHeader {
  uint8_t magic;
  uint8_t version;
  uint8_t type;
  uint8_t seq;
  uint8_t length;
};

struct ModuleCommand {
  float steer_rad;   // target sudut steering (rad, +CCW)
  float drive_mps;   // target kecepatan roda (m/s, +maju)
  uint8_t flags;     // bitmask CommandFlags
};

struct ModuleFeedback {
  float steer_rad;       // sudut terukur (rad)
  float drive_mps;       // kecepatan terukur (m/s)
  int32_t drive_ticks;   // kumulatif tick encoder drive
  uint8_t homed;         // 1 = sudah zeroing AS5600
  uint8_t fault;         // FaultCode
};
#pragma pack(pop)

inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

// Encode payload ke buffer siap kirim. Return total byte, atau 0 jika gagal.
inline size_t encode_frame(MsgType type, uint8_t seq, const void* payload,
                           uint8_t payload_len, uint8_t* out_buf,
                           size_t out_capacity) {
  const size_t total = sizeof(FrameHeader) + payload_len + sizeof(uint16_t);
  if (payload_len > kMaxPayloadBytes || out_capacity < total) {
    return 0;
  }

  FrameHeader hdr{kFrameHeader, kProtocolVersion, static_cast<uint8_t>(type),
                  seq, payload_len};
  std::memcpy(out_buf, &hdr, sizeof(hdr));
  if (payload_len > 0 && payload != nullptr) {
    std::memcpy(out_buf + sizeof(hdr), payload, payload_len);
  }

  const uint16_t crc = crc16_ccitt(out_buf, sizeof(hdr) + payload_len);
  out_buf[sizeof(hdr) + payload_len] = static_cast<uint8_t>(crc & 0xFF);
  out_buf[sizeof(hdr) + payload_len + 1] = static_cast<uint8_t>(crc >> 8);
  return total;
}

// Parser byte-by-byte non-blocking dengan batas ukuran ketat
class StreamParser {
 public:
  struct Frame {
    MsgType type;
    uint8_t seq;
    uint8_t length;
    uint8_t payload[kMaxPayloadBytes];
  };

  bool feed(uint8_t byte, Frame& out_frame) {
    switch (state_) {
      case State::kMagic:
        if (byte == kFrameHeader) {
          buf_[0] = byte;
          idx_ = 1;
          state_ = State::kHeader;
        }
        return false;

      case State::kHeader:
        buf_[idx_++] = byte;
        if (idx_ == sizeof(FrameHeader)) {
          FrameHeader hdr{};
          std::memcpy(&hdr, buf_, sizeof(hdr));
          if (hdr.version != kProtocolVersion || hdr.length > kMaxPayloadBytes) {
            reset();
            return false;
          }
          expected_total_ = sizeof(FrameHeader) + hdr.length + sizeof(uint16_t);
          state_ = State::kBodyAndCrc;
        }
        return false;

      case State::kBodyAndCrc:
        buf_[idx_++] = byte;
        if (idx_ < expected_total_) {
          return false;
        }
        const size_t crc_offset = expected_total_ - sizeof(uint16_t);
        const uint16_t calc_crc = crc16_ccitt(buf_, crc_offset);
        const uint16_t rx_crc =
            static_cast<uint16_t>(buf_[crc_offset]) |
            (static_cast<uint16_t>(buf_[crc_offset + 1]) << 8);

        if (calc_crc == rx_crc) {
          FrameHeader hdr{};
          std::memcpy(&hdr, buf_, sizeof(hdr));
          out_frame.type = static_cast<MsgType>(hdr.type);
          out_frame.seq = hdr.seq;
          out_frame.length = hdr.length;
          if (hdr.length > 0) {
            std::memcpy(out_frame.payload, buf_ + sizeof(FrameHeader), hdr.length);
          }
          reset();
          return true;
        }
        reset();
        return false;
    }
    reset();
    return false;
  }

  void reset() {
    state_ = State::kMagic;
    idx_ = 0;
    expected_total_ = 0;
  }

 private:
  enum class State : uint8_t { kMagic, kHeader, kBodyAndCrc };
  State state_ = State::kMagic;
  uint8_t buf_[sizeof(FrameHeader) + kMaxPayloadBytes + sizeof(uint16_t)]{};
  size_t idx_ = 0;
  size_t expected_total_ = 0;
};

}  // namespace tr