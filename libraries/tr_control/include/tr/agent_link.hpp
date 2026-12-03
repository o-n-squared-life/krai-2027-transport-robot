#pragma once

#include <cstdint>

namespace tr {

// State machine koneksi agent micro-ROS. Hanya memutuskan; I/O ada di adapter.
// Pembuatan entity memblokir loop, jadi hanya boleh saat chassis tidak diizinkan gerak.
class AgentLink {
 public:
  enum class Action : uint8_t { kNone, kConnect, kCheck, kDisconnect };

  static constexpr uint32_t kRetryMs = 500;
  static constexpr uint32_t kCheckMs = 1000;

  Action update(uint32_t now_ms, bool port_open, bool motion_allowed) {
    if (connected_) {
      if (!port_open) {
        connected_ = false;
        last_ms_ = now_ms;
        return Action::kDisconnect;
      }
      if ((now_ms - last_ms_) >= kCheckMs) {
        last_ms_ = now_ms;
        return Action::kCheck;
      }
      return Action::kNone;
    }
    if (port_open && !motion_allowed && (now_ms - last_ms_) >= kRetryMs) {
      last_ms_ = now_ms;
      return Action::kConnect;
    }
    return Action::kNone;
  }

  void on_connect_result(bool ok) { connected_ = ok; }
  void on_check_failed() { connected_ = false; }
  bool connected() const { return connected_; }

 private:
  bool connected_ = false;
  uint32_t last_ms_ = 0;
};

}  // namespace tr
