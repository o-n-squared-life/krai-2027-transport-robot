#include <Arduino.h>
#include <cstdint>

#include <tr/simple_link.hpp>
#include <tr/steering.hpp>

#include "as5600_driver.hpp"
#include "module_config.hpp"

#define TEENSY_SERIAL Serial1

namespace {

using namespace slave_cfg;

enum class Mode : uint8_t { kHoming, kReady, kFault };

slave_hw::As5600Driver g_as5600(kAs5600Sda, kAs5600Scl);
tr::ReedHoming g_homing(kHomingTimeoutMs);
tr::SteerGuard g_guard(kGuardErrorDeg, kGuardTimeMs);
tr::simple::Parser g_parser;
tr::simple::DriveCmd g_cmd{0.0f, 0.0f};

Mode g_mode = Mode::kHoming;
const char* g_fault = "-";
bool g_has_cmd = false;
uint32_t g_last_cmd_ms = 0;

float g_zero_deg = kSteerZeroDeg;
float g_angle_deg = 0.0f;
uint8_t g_sensor_errors = 0;
float g_steer_out = 0.0f;
float g_drive_out = 0.0f;

void set_bts7960(uint8_t rpwm, uint8_t lpwm, float pwm) {
  if (pwm > 255.0f) pwm = 255.0f;
  if (pwm < -255.0f) pwm = -255.0f;
  analogWrite(rpwm, pwm > 0.0f ? static_cast<int>(pwm) : 0);
  analogWrite(lpwm, pwm < 0.0f ? static_cast<int>(-pwm) : 0);
}

void set_steer(float pwm) {
  g_steer_out = pwm;
  set_bts7960(kSteerRpwm, kSteerLpwm, pwm * kSteerMotorSign);
}

void set_drive(float pwm) {
  g_drive_out = pwm;
  set_bts7960(kDriveRpwm, kDriveLpwm, pwm * kDriveMotorSign);
}

void fault(const char* reason) {
  g_mode = Mode::kFault;
  g_fault = reason;
  set_steer(0.0f);
  set_drive(0.0f);
}

bool reed_active() { return digitalRead(kReedSwitchPin) == kReedActiveLevel; }

void read_commands(uint32_t now_ms) {
  while (TEENSY_SERIAL.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(TEENSY_SERIAL.read());
    if (g_parser.feed(b, g_cmd)) {
      g_has_cmd = true;
      g_last_cmd_ms = now_ms;
    }
  }
}

void run_homing(uint32_t now_ms) {
  if (kUseAs5600) {
    // Motor tidak boleh berputar sebelum sensor sudut terbukti terbaca
    static uint32_t last_check_ms = 0;
    static bool sensor_ok = false;
    if (!sensor_ok) {
      if ((now_ms - last_check_ms) < 200) return;
      last_check_ms = now_ms;
      float raw = 0.0f;
      sensor_ok = g_as5600.magnet_detected() && g_as5600.read_raw_deg(raw);
      if (!sensor_ok) return;
    }
  }

  if (!kUseReed) {
    g_mode = Mode::kReady;
    return;
  }

  const auto state = g_homing.update(now_ms, reed_active());
  set_steer(g_homing.rotating() ? kHomingPwm : 0.0f);

  if (state == tr::ReedHoming::State::kFailed) {
    fault("HOMING TIMEOUT");
  } else if (state == tr::ReedHoming::State::kDone) {
    if (kUseAs5600) {
      float raw = 0.0f;
      if (!g_as5600.read_raw_deg(raw)) {
        fault("AS5600");
        return;
      }
      // Sudut pada tepi reed didefinisikan sebagai kReedOffsetDeg
      g_zero_deg = raw - kReedOffsetDeg * kSensorSign;
    }
    g_mode = Mode::kReady;
  }
}

void run_steering(uint32_t now_ms, bool link_ok) {
  float raw = 0.0f;
  if (!g_as5600.read_raw_deg(raw)) {
    if (++g_sensor_errors >= 5) fault("AS5600");
    return;
  }
  g_sensor_errors = 0;
  g_angle_deg = tr::wrap_deg((raw - g_zero_deg) * kSensorSign);

  if (!link_ok) {
    g_guard.pause();
    set_steer(0.0f);
    return;
  }
  const float error = tr::wrap_deg(g_cmd.angle_deg - g_angle_deg);
  if (g_guard.update(now_ms, error)) {
    fault("STEER TIDAK SAMPAI TARGET");
    return;
  }
  set_steer(tr::steer_pwm(error, kSteerKp, kSteerDeadbandDeg, kSteerMinPwm));
}

void print_status(uint32_t now_ms) {
  static uint32_t last_ms = 0;
  if ((now_ms - last_ms) < 200) return;
  last_ms = now_ms;

  Serial.print(g_mode == Mode::kReady    ? "SIAP"
               : g_mode == Mode::kHoming ? "HOMING"
                                         : "FAULT ");
  if (g_mode == Mode::kFault) Serial.print(g_fault);
  if (kUseAs5600) {
    float raw = 0.0f;
    Serial.print(" magnet=");
    Serial.print(g_as5600.magnet_detected() ? 1 : 0);
    Serial.print(" mentah=");
    if (g_as5600.read_raw_deg(raw)) {
      Serial.print(raw, 2);
      Serial.print(" sudut=");
      Serial.print(tr::wrap_deg((raw - g_zero_deg) * kSensorSign), 2);
    } else {
      Serial.print("GAGAL");
    }
  }
  Serial.print(" reed=");
  Serial.print(digitalRead(kReedSwitchPin));
  Serial.print(" link=");
  Serial.print(g_has_cmd && (now_ms - g_last_cmd_ms) <= tr::simple::kCmdTimeoutMs);
  Serial.print(" target=");
  Serial.print(g_cmd.angle_deg, 1);
  Serial.print(" speed=");
  Serial.print(g_cmd.speed_pwm, 0);
  Serial.print(" pwm_steer=");
  Serial.print(g_steer_out, 0);
  Serial.print(" pwm_drive=");
  Serial.println(g_drive_out, 0);
}

}  // namespace

void setup() {
  pinMode(kSteerRpwm, OUTPUT);
  pinMode(kSteerLpwm, OUTPUT);
  pinMode(kDriveRpwm, OUTPUT);
  pinMode(kDriveLpwm, OUTPUT);
  set_steer(0.0f);
  set_drive(0.0f);

  Serial.begin(115200);  // debug lewat USB STM32

  TEENSY_SERIAL.setRx(kUartRxPin);
  TEENSY_SERIAL.setTx(kUartTxPin);
  TEENSY_SERIAL.begin(tr::simple::kBaud);

  if (kUseAs5600) g_as5600.begin();
  if (kUseReed) pinMode(kReedSwitchPin, INPUT_PULLUP);
  if (!kUseAs5600 && !kUseReed) g_mode = Mode::kReady;
}

void loop() {
  const uint32_t now_ms = millis();
  const uint32_t now_us = micros();

  read_commands(now_ms);
  const bool link_ok =
      g_has_cmd && (now_ms - g_last_cmd_ms) <= tr::simple::kCmdTimeoutMs;

  // Homing dan steering 500 Hz. analogWrite sengaja tidak dipanggil tiap loop.
  static uint32_t last_steer_us = 0;
  if ((now_us - last_steer_us) >= 2000) {
    last_steer_us = now_us;
    if (g_mode == Mode::kHoming) {
      run_homing(now_ms);
    } else if (g_mode == Mode::kReady && kUseAs5600) {
      run_steering(now_ms, link_ok);
    }
  }

  // Drive open-loop 100 Hz
  static uint32_t last_drive_us = 0;
  if ((now_us - last_drive_us) >= 10000) {
    last_drive_us = now_us;
    if (g_mode == Mode::kReady) set_drive(link_ok ? g_cmd.speed_pwm : 0.0f);
  }

  print_status(now_ms);
}
