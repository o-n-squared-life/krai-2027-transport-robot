#pragma once

#include <Arduino.h>
#include <cstdint>

namespace slave_hw {

// Dekoder kuadratur 4x lewat interrupt. PB14/PB15 tidak punya mode encoder
// timer pada STM32F103.
class DriveEncoder {
 public:
  void begin(uint32_t pin_a, uint32_t pin_b) {
    pin_a_ = pin_a;
    pin_b_ = pin_b;
    pinMode(pin_a_, INPUT_PULLUP);
    pinMode(pin_b_, INPUT_PULLUP);
    state_ = read_state();
    attachInterrupt(digitalPinToInterrupt(pin_a_), [this]() { on_edge(); }, CHANGE);
    attachInterrupt(digitalPinToInterrupt(pin_b_), [this]() { on_edge(); }, CHANGE);
  }

  // Panggil berkala untuk memperbarui total tick kumulatif
  int32_t update(int8_t dir_sign) {
    const int32_t count = count_;  // baca 32-bit atomik pada Cortex-M3
    total_ticks_ += (count - prev_count_) * dir_sign;
    prev_count_ = count;
    return total_ticks_;
  }

  int32_t ticks() const { return total_ticks_; }

 private:
  uint8_t read_state() const {
    return static_cast<uint8_t>((digitalRead(pin_a_) == HIGH ? 2 : 0) |
                                (digitalRead(pin_b_) == HIGH ? 1 : 0));
  }

  void on_edge() {
    // Indeks = (state lama << 2) | state baru; transisi tidak valid = 0.
    // Positif saat A mendahului B.
    static const int8_t kStep[16] = {0, -1, 1, 0, 1, 0, 0, -1,
                                     -1, 0, 0, 1, 0, 1, -1, 0};
    const uint8_t now = read_state();
    count_ = count_ + kStep[(state_ << 2) | now];
    state_ = now;
  }

  uint32_t pin_a_ = 0;
  uint32_t pin_b_ = 0;
  volatile uint8_t state_ = 0;
  volatile int32_t count_ = 0;
  int32_t prev_count_ = 0;
  int32_t total_ticks_ = 0;
};

}  // namespace slave_hw
