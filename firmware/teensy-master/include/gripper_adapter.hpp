#pragma once

#include <Arduino.h>
#include <cstdint>
#include <tr/gripper_fsm.hpp>

namespace master_hw {

class MotorGripperAdapter : public tr::IGripperActuator {
 public:
  struct PinsAndLimits {
    uint8_t rpwm_pin;
    uint8_t lpwm_pin;
    uint8_t open_pwm;   // 0..255
    uint8_t close_pwm;  // 0..255
    uint8_t hold_pwm;   // PWM rendah untuk menahan objek (atau 0 jika self-locking)
  };

  explicit MotorGripperAdapter(const PinsAndLimits& cfg) : cfg_(cfg) {}

  void begin() {
    pinMode(cfg_.rpwm_pin, OUTPUT);
    pinMode(cfg_.lpwm_pin, OUTPUT);
    stop();
  }

  void open() override {
    analogWrite(cfg_.rpwm_pin, cfg_.open_pwm);
    analogWrite(cfg_.lpwm_pin, 0);
  }

  void close() override {
    analogWrite(cfg_.rpwm_pin, 0);
    analogWrite(cfg_.lpwm_pin, cfg_.close_pwm);
  }

  void hold() override {
    analogWrite(cfg_.rpwm_pin, 0);
    analogWrite(cfg_.lpwm_pin, cfg_.hold_pwm);
  }

  void stop() override {
    analogWrite(cfg_.rpwm_pin, 0);
    analogWrite(cfg_.lpwm_pin, 0);
  }

 private:
  PinsAndLimits cfg_;
};

// Stub sementara sebelum sensor lift fisik (limit switch / encoder) terpasang.
// Saat sensor fisik sudah ada, ganti class ini tanpa menyentuh GripperFsm.
class LiftFeedbackStub : public tr::ILiftFeedback {
 public:
  void set_simulated_state(bool valid, bool at_carry, bool at_home) {
    valid_ = valid;
    at_carry_ = at_carry;
    at_home_ = at_home;
  }

  bool is_valid() const override { return valid_; }
  bool is_at_carry_pose() const override { return at_carry_; }
  bool is_at_home() const override { return at_home_; }

 private:
  bool valid_ = true;
  bool at_carry_ = true;
  bool at_home_ = false;
};

}  // namespace master_hw