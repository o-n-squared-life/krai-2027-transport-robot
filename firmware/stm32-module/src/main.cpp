#include <Arduino.h>
#include <cmath>
#include <cstring>

#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>
#include "module_config.hpp"

#define TEENSY_SERIAL Serial1

namespace {

uint8_t g_module_id = 0;
slave_cfg::PerModuleParams g_params{};

tr::StreamParser g_parser;
tr::ModuleCommand g_cmd{0.0f, 0.0f, tr::kCmdNone};
uint32_t g_last_cmd_ms = 0;
uint8_t g_tx_seq = 0;

// State kontrol
float g_target_steer_rad = 0.0f;
float g_target_drive_mps = 0.0f;
float g_measured_steer_rad = 0.0f;
float g_measured_drive_mps = 0.0f;
int32_t g_drive_ticks = 0;
bool g_homed = false;
uint8_t g_fault = tr::kFaultNone;

float g_steer_integral = 0.0f;
float g_steer_prev_err = 0.0f;

// Driver BTS7960: pwm dalam rentang [-255, 255]
void set_bts7960(uint8_t rpwm_pin, uint8_t lpwm_pin, float pwm) {
  if (pwm > 255.0f) pwm = 255.0f;
  if (pwm < -255.0f) pwm = -255.0f;

  if (pwm > 1.0f) {
    analogWrite(rpwm_pin, static_cast<int>(pwm));
    analogWrite(lpwm_pin, 0);
  } else if (pwm < -1.0f) {
    analogWrite(rpwm_pin, 0);
    analogWrite(lpwm_pin, static_cast<int>(-pwm));
  } else {
    analogWrite(rpwm_pin, 0);
    analogWrite(lpwm_pin, 0);
  }
}

// TODO: ganti dengan pembacaan AS5600 + encoder kuadratur 4x
float read_steer_angle_rad() {
  return g_measured_steer_rad;
}

// TODO: ganti dengan pembacaan hardware timer 4x encoder drive
float read_drive_speed_mps(float /*dt_s*/) {
  return g_measured_drive_mps;
}

void process_uart_rx(uint32_t now_ms) {
  tr::StreamParser::Frame frame{};
  while (TEENSY_SERIAL.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(TEENSY_SERIAL.read());
    if (g_parser.feed(b, frame)) {
      if (frame.type == tr::MsgType::kModuleCommand &&
          frame.length == sizeof(tr::ModuleCommand)) {
        std::memcpy(&g_cmd, frame.payload, sizeof(g_cmd));
        g_last_cmd_ms = now_ms;

        if (g_cmd.flags & tr::kCmdClearFault) {
          g_fault = tr::kFaultNone;
        }
        if (g_cmd.flags & tr::kCmdEnable) {
          g_target_steer_rad = tr::wrap_angle(g_cmd.steer_rad);
          g_target_drive_mps = g_cmd.drive_mps;
        } else {
          // Disable -> drive 0, steering hold sudut terakhir
          g_target_drive_mps = 0.0f;
        }
      }
    }
  }
}

void send_feedback() {
  tr::ModuleFeedback fb{};
  fb.steer_rad = g_measured_steer_rad;
  fb.drive_mps = g_measured_drive_mps;
  fb.drive_ticks = g_drive_ticks;
  fb.homed = g_homed ? 1 : 0;
  fb.fault = g_fault;

  uint8_t wire[64]{};
  const size_t n = tr::encode_frame(tr::MsgType::kModuleFeedback, g_tx_seq++,
                                    &fb, sizeof(fb), wire, sizeof(wire));
  if (n > 0) {
    TEENSY_SERIAL.write(wire, n);
  }
}

void run_steer_loop(float dt_s, bool allow_motion) {
  g_measured_steer_rad = read_steer_angle_rad();
  if (!allow_motion) {
    g_steer_integral = 0.0f;
    set_bts7960(slave_cfg::kSteerRpwm, slave_cfg::kSteerLpwm, 0.0f);
    return;
  }

  const float err = tr::wrap_angle(g_target_steer_rad - g_measured_steer_rad);
  g_steer_integral += err * dt_s;
  if (g_steer_integral > 0.5f) g_steer_integral = 0.5f;
  if (g_steer_integral < -0.5f) g_steer_integral = -0.5f;

  const float deriv = (err - g_steer_prev_err) / dt_s;
  g_steer_prev_err = err;

  const float pwm = (slave_cfg::kSteerKp * err +
                     slave_cfg::kSteerKi * g_steer_integral +
                     slave_cfg::kSteerKd * deriv) *
                    g_params.steer_dir;
  set_bts7960(slave_cfg::kSteerRpwm, slave_cfg::kSteerLpwm, pwm);
}

void run_drive_loop(float dt_s, bool allow_motion) {
  g_measured_drive_mps = read_drive_speed_mps(dt_s);
  if (!allow_motion) {
    set_bts7960(slave_cfg::kDriveRpwm, slave_cfg::kDriveLpwm, 0.0f);
    return;
  }

  // Feedforward proporsional sementara (nanti tambah kS/kV/kA + PI setelah encoder drive terpasang)
  const float pwm =
      (g_target_drive_mps / slave_cfg::kMaxWheelMps) * 255.0f * g_params.drive_dir;
  set_bts7960(slave_cfg::kDriveRpwm, slave_cfg::kDriveLpwm, pwm);
}

}  // namespace

void setup() {
  g_module_id = slave_cfg::read_module_id();
  g_params = slave_cfg::kModules[g_module_id];

  pinMode(slave_cfg::kSteerRpwm, OUTPUT);
  pinMode(slave_cfg::kSteerLpwm, OUTPUT);
  pinMode(slave_cfg::kDriveRpwm, OUTPUT);
  pinMode(slave_cfg::kDriveLpwm, OUTPUT);
  set_bts7960(slave_cfg::kSteerRpwm, slave_cfg::kSteerLpwm, 0.0f);
  set_bts7960(slave_cfg::kDriveRpwm, slave_cfg::kDriveLpwm, 0.0f);

  TEENSY_SERIAL.setRx(slave_cfg::kUartRxPin);
  TEENSY_SERIAL.setTx(slave_cfg::kUartTxPin);
  TEENSY_SERIAL.begin(slave_cfg::kUartBaud);

  // TODO: inisialisasi I2C AS5600 dan set g_homed = true setelah pembacaan valid
  g_homed = true;
}

void loop() {
  const uint32_t now_ms = millis();
  const uint32_t now_us = micros();

  process_uart_rx(now_ms);

  const bool link_stale = (now_ms - g_last_cmd_ms) > tr::kWatchdogTimeoutMs;
  if (link_stale) {
    g_target_drive_mps = 0.0f;  // drive = 0, steering hold sudut terakhir
    g_fault = tr::kFaultWatchdog;
  }

  const bool enable_drive = !link_stale && g_homed && (g_cmd.flags & tr::kCmdEnable);
  const bool enable_steer = g_homed && (g_cmd.flags & tr::kCmdEnable);

  // Loop steering 500 Hz (2000 us)
  static uint32_t last_steer_us = 0;
  if ((now_us - last_steer_us) >= 2000) {
    const float dt_s = (now_us - last_steer_us) * 1e-6f;
    last_steer_us = now_us;
    run_steer_loop(dt_s, enable_steer);
  }

  // Loop drive + feedback 100 Hz (10000 us)
  static uint32_t last_drive_us = 0;
  if ((now_us - last_drive_us) >= 10000) {
    const float dt_s = (now_us - last_drive_us) * 1e-6f;
    last_drive_us = now_us;
    run_drive_loop(dt_s, enable_drive);
    send_feedback();
  }
}