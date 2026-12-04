#include <Arduino.h>
#include <cmath>
#include <cstdint>

#include <tr/kinematics.hpp>
#include <tr/link_safety.hpp>
#include <tr/protocol.hpp>
#include "module_config.hpp"

#include "as5600_driver.hpp"
#include "drive_encoder.hpp"

#define TEENSY_SERIAL Serial1

namespace {

constexpr uint8_t kFbHomedBit = 0x80;
constexpr uint8_t kFbFaultMask = 0x7F;

uint8_t g_module_idx = 0;      // 0..2 untuk indeks array kModules
uint8_t g_wire_module_id = 1;  // 1..3 untuk field Packet::module_id
slave_cfg::PerModuleParams g_params{};

slave_hw::As5600Driver g_as5600(slave_cfg::kAs5600Sda, slave_cfg::kAs5600Scl);
slave_hw::DriveEncoder g_drive_enc;
int32_t g_prev_drive_ticks = 0;
uint8_t g_sensor_err_count = 0;

tr::StreamParser g_parser;
uint32_t g_active_session = 1;
uint32_t g_last_rx_seq = 0;
uint8_t g_cmd_flags = tr::kCmdNone;
bool g_has_cmd = false;
uint32_t g_last_cmd_ms = 0;
uint32_t g_tx_seq = 0;

// State kontrol
float g_target_steer_rad = 0.0f;
float g_target_drive_mps = 0.0f;
float g_measured_steer_rad = 0.0f;
float g_measured_drive_mps = 0.0f;
int32_t g_drive_ticks = 0;

// Pengaman: tetap false sampai driver AS5600/encoder steering terpasang
bool g_homed = false;
uint8_t g_fault = tr::kFaultUnhomed;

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

float read_steer_angle_rad() {
  float rad = g_measured_steer_rad;
  if (g_as5600.read_angle_rad(g_params.as5600_zero_rad, g_params.steer_dir, rad)) {
    g_sensor_err_count = 0;
    return rad;
  }
  // Jika I2C gagal 5x berturut-turut -> fault sensor & hentikan gerak
  if (++g_sensor_err_count >= 5) {
    g_homed = false;
    g_fault = tr::kFaultSensor;
  }
  return g_measured_steer_rad;
}

float read_drive_speed_mps(float dt_s) {
  const int8_t enc_sign = (g_params.drive_dir >= 0.0f) ? 1 : -1;
  g_drive_ticks = g_drive_enc.update(enc_sign);
  if (dt_s <= 0.0f) return 0.0f;

  const int32_t dticks = g_drive_ticks - g_prev_drive_ticks;
  g_prev_drive_ticks = g_drive_ticks;
  const float rev_per_s =
      (static_cast<float>(dticks) / slave_cfg::kDriveTicksPerRev) / dt_s;
  return rev_per_s * (tr::kPi * slave_cfg::kWheelDiameterM);
}

void process_uart_rx(uint32_t now_ms) {
  tr::Packet pkt{};
  while (TEENSY_SERIAL.available() > 0) {
    const uint8_t b = static_cast<uint8_t>(TEENSY_SERIAL.read());
    if (!g_parser.feed(b, pkt)) {
      continue;
    }
    if (pkt.type != tr::MsgType::kModuleCommand ||
        pkt.module_id != g_wire_module_id) {
      continue;
    }

    // Tolak replay/duplikat pada session yang sama; terima session baru saat Master reboot
    if (g_has_cmd && pkt.session == g_active_session &&
        pkt.seq <= g_last_rx_seq) {
      continue;
    }

    g_active_session = pkt.session;
    g_last_rx_seq = pkt.seq;
    g_cmd_flags = pkt.flags;
    g_has_cmd = true;
    g_last_cmd_ms = now_ms;

    if (pkt.flags & tr::kCmdClearFault) {
      g_fault = tr::fault_after_clear(g_homed);
    }

    if (pkt.flags & tr::kCmdEnable) {
      g_target_steer_rad = tr::wrap_angle(pkt.steer_rad);
      g_target_drive_mps = pkt.drive_mps;
    } else {
      // Disable -> drive 0, steering hold sudut terakhir
      g_target_drive_mps = 0.0f;
    }
  }
}

void send_feedback(uint32_t now_ms) {
  tr::Packet fb{};
  fb.type = tr::MsgType::kModuleFeedback;
  fb.module_id = g_wire_module_id;
  fb.flags = (g_homed ? kFbHomedBit : 0) | (g_fault & kFbFaultMask);
  fb.session = g_active_session;
  fb.seq = ++g_tx_seq;
  fb.time_ms = now_ms;
  fb.steer_rad = g_measured_steer_rad;
  fb.drive_mps = g_measured_drive_mps;
  fb.drive_ticks = g_drive_ticks;

  tr::EncodedFrame wire{};
  if (tr::encode_packet(fb, wire)) {
    TEENSY_SERIAL.write(wire.bytes, wire.size);
  }
}

void run_steer_loop(float dt_s, bool allow_motion) {
  g_measured_steer_rad = read_steer_angle_rad();
  if (!allow_motion || dt_s <= 0.0f) {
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

  // Feedforward proporsional sementara (tambah kS/kV/kA + PI setelah encoder drive terpasang)
  const float pwm =
      (g_target_drive_mps / slave_cfg::kMaxWheelMps) * 255.0f * g_params.drive_dir;
  set_bts7960(slave_cfg::kDriveRpwm, slave_cfg::kDriveLpwm, pwm);
}

}  // namespace

void setup() {
  g_module_idx = slave_cfg::read_module_id();
  g_wire_module_id = static_cast<uint8_t>(g_module_idx + 1);
  g_params = slave_cfg::kModules[g_module_idx];

  pinMode(slave_cfg::kSteerRpwm, OUTPUT);
  pinMode(slave_cfg::kSteerLpwm, OUTPUT);
  pinMode(slave_cfg::kDriveRpwm, OUTPUT);
  pinMode(slave_cfg::kDriveLpwm, OUTPUT);
  set_bts7960(slave_cfg::kSteerRpwm, slave_cfg::kSteerLpwm, 0.0f);
  set_bts7960(slave_cfg::kDriveRpwm, slave_cfg::kDriveLpwm, 0.0f);

  TEENSY_SERIAL.setRx(slave_cfg::kUartRxPin);
  TEENSY_SERIAL.setTx(slave_cfg::kUartTxPin);
  TEENSY_SERIAL.begin(slave_cfg::kUartBaud);

  g_drive_enc.begin(slave_cfg::kDriveEncA, slave_cfg::kDriveEncB);
  g_as5600.begin();
  
  float init_rad = 0.0f;
  if (g_as5600.read_angle_rad(g_params.as5600_zero_rad, g_params.steer_dir, init_rad)) {
    g_measured_steer_rad = init_rad;
    g_target_steer_rad = init_rad;
    g_homed = true;
    g_fault = tr::kFaultNone;
  } else {
    g_homed = false;
    g_fault = tr::kFaultSensor;
  }
}

void loop() {
  const uint32_t now_ms = millis();
  const uint32_t now_us = micros();

  process_uart_rx(now_ms);

  const bool link_stale =
      !g_has_cmd || ((now_ms - g_last_cmd_ms) > tr::kWatchdogTimeoutMs);
  if (link_stale) {
    g_target_drive_mps = 0.0f;
  }
  g_fault = tr::fault_after_watchdog(g_fault, link_stale, g_homed);

  // Link basi atau fault ter-latch mematikan PWM steering dan drive
  const bool outputs_enabled = tr::module_outputs_enabled(
      link_stale, g_homed, g_fault, g_cmd_flags);

  // Loop steering 500 Hz (2000 us)
  static uint32_t last_steer_us = 0;
  if ((now_us - last_steer_us) >= 2000) {
    const float dt_s = (now_us - last_steer_us) * 1e-6f;
    last_steer_us = now_us;
    run_steer_loop(dt_s, outputs_enabled);
  }

  // Loop drive + feedback 100 Hz (10000 us)
  static uint32_t last_drive_us = 0;
  if ((now_us - last_drive_us) >= 10000) {
    const float dt_s = (now_us - last_drive_us) * 1e-6f;
    last_drive_us = now_us;
    run_drive_loop(dt_s, outputs_enabled);
    send_feedback(now_ms);
  }
}