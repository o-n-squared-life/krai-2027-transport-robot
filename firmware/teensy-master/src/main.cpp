#include <Arduino.h>
#include <USBHost_t36.h>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include <tr/gripper_fsm.hpp>
#include <tr/kinematics.hpp>
#include <tr/odometry.hpp>
#include <tr/simple_link.hpp>
#include <tr/steering.hpp>

#include "gripper_adapter.hpp"
#include "master_config.hpp"
#ifdef TR_ENABLE_MICROROS
#include "ros_bridge.hpp"
#endif

namespace {

// --- USB Host Joystick ---
USBHost g_usb;
USBHub g_hub1(g_usb);
USBHIDParser g_hid1(g_usb);
JoystickController g_joy(g_usb);

// --- 3 UART ke Modul STM32: depan, belakang kiri, belakang kanan ---
HardwareSerial* const kModulePorts[3] = {&Serial5, &Serial3, &Serial4};

// --- Domain Swerve ---
tr::SwerveKinematics3 g_kinematics(master_cfg::kModuleGeom);
// Tanpa feedback modul: optimasi sudut memakai perintah terakhir
float g_last_steer_rad[3] = {0.0f, 0.0f, 0.0f};

// --- Gripper Motor & Stub Lift ---
master_hw::MotorGripperAdapter g_gripper_hw({
    master_cfg::kGripperRpwm,
    master_cfg::kGripperLpwm,
    master_cfg::kGripperOpenPwm,
    master_cfg::kGripperClosePwm,
    master_cfg::kGripperHoldPwm,
});
master_hw::LiftFeedbackStub g_lift_fb;
tr::GripperFsm g_gripper_fsm(g_gripper_hw, g_lift_fb);

// --- State Keselamatan & Input ---
bool g_estop_latched = true;  // mulai latched sampai re-arm eksplisit
#ifdef TR_ENABLE_MICROROS
// Tidak ada feedback pada komunikasi satu arah: /wheel/odom tidak dikirim
master_hw::RosBridge g_ros;
tr::WheelOdometry g_odom;
#endif
bool g_joy_reported = false;  // sudah ada laporan axis sejak tersambung
bool g_neutral_seen = false;  // stick sempat netral sejak tersambung
int g_speed_level = master_cfg::kDefaultSpeedLevel;
uint32_t g_prev_buttons = 0;

bool edge_pressed(uint32_t now_btns, uint32_t prev_btns, uint32_t mask) {
  return ((now_btns & mask) != 0) && ((prev_btns & mask) == 0);
}

float normalize_axis(int raw) {
  const int centered = raw - master_cfg::kAxisCenter;
  if (abs(centered) <= master_cfg::kAxisDeadzone) {
    return 0.0f;
  }
  const float span = 127.0f - static_cast<float>(master_cfg::kAxisDeadzone);
  const float sign = (centered > 0) ? 1.0f : -1.0f;
  float norm =
      static_cast<float>(abs(centered) - master_cfg::kAxisDeadzone) / span;
  if (norm > 1.0f) norm = 1.0f;
  return sign * norm;
}

void send_module_cmd(int idx, const tr::simple::DriveCmd& cmd) {
  uint8_t frame[tr::simple::kFrameSize];
  tr::simple::encode(cmd, frame);
  kModulePorts[idx]->write(frame, sizeof(frame));
}

#ifndef TR_ENABLE_MICROROS
// Status 5 Hz ke Serial Monitor; dilewati jika buffer USB penuh
void print_status(uint32_t now_ms, bool estop, bool joy, bool driving,
                  uint32_t buttons, const tr::simple::DriveCmd (&cmd)[3]) {
  static uint32_t last_ms = 0;
  if ((now_ms - last_ms) < 200) return;
  last_ms = now_ms;

  char buf[200];
  const int len = snprintf(
      buf, sizeof(buf),
      "estop=%d joy=%d kirim=%d level=%d tombol=0x%lX | M1 %.0f/%.0f "
      "M2 %.0f/%.0f M3 %.0f/%.0f\n",
      estop, joy, driving, g_speed_level, static_cast<unsigned long>(buttons),
      static_cast<double>(cmd[0].angle_deg),
      static_cast<double>(cmd[0].speed_pwm),
      static_cast<double>(cmd[1].angle_deg),
      static_cast<double>(cmd[1].speed_pwm),
      static_cast<double>(cmd[2].angle_deg),
      static_cast<double>(cmd[2].speed_pwm));
  if (len > 0 && len < static_cast<int>(sizeof(buf)) &&
      Serial.availableForWrite() >= len) {
    Serial.write(reinterpret_cast<const uint8_t*>(buf), len);
  }
}
#endif

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(master_cfg::kPinEstopSense, INPUT_PULLUP);
  g_gripper_hw.begin();

  for (int i = 0; i < 3; ++i) {
    kModulePorts[i]->begin(tr::simple::kBaud);
  }

  g_usb.begin();
#ifdef TR_ENABLE_MICROROS
  g_ros.begin();
#endif
}

void loop() {
  g_usb.Task();
  const uint32_t now_ms = millis();
  const uint32_t now_us = micros();

  // Loop kendali utama 100 Hz (10000 us)
  static uint32_t last_ctrl_us = 0;
  if ((now_us - last_ctrl_us) < 10000) {
    return;
  }
  last_ctrl_us = now_us;

  // 1. Cek E-Stop fisik
  const bool estop_active = master_cfg::read_estop_active();
  if (estop_active) {
    g_estop_latched = true;
  }

  // 2. Baca joystick (pakai operator bool untuk status koneksi USB fisik)
  tr::Twist2D twist{0.0f, 0.0f, 0.0f};
  const bool joy_connected = static_cast<bool>(g_joy);
  bool stick_neutral = true;
  uint32_t buttons = 0;
  bool rearm_pressed = false;

  // Sebelum laporan pertama, axis bernilai 0 (terbaca defleksi penuh)
  if (!joy_connected) {
    g_joy_reported = false;
    g_neutral_seen = false;
  } else if (g_joy.available()) {
    g_joy_reported = true;
  }

  if (joy_connected && g_joy_reported) {
    // REP-103: stick atas (-Y) = +vx, stick kiri (-X) = +vy, stick kanan kiri = +wz (CCW)
    const float nx = -normalize_axis(g_joy.getAxis(master_cfg::kAxisLy));
    const float ny = -normalize_axis(g_joy.getAxis(master_cfg::kAxisLx));
    const float nw = -normalize_axis(g_joy.getAxis(master_cfg::kAxisRx));

    twist.vx = nx * master_cfg::kMaxVxMps;
    twist.vy = ny * master_cfg::kMaxVyMps;
    twist.wz = nw * master_cfg::kMaxWzRadps;

    stick_neutral = (nx == 0.0f && ny == 0.0f && nw == 0.0f);
    if (stick_neutral) g_neutral_seen = true;
    buttons = g_joy.getButtons();
    rearm_pressed =
        edge_pressed(buttons, g_prev_buttons, master_cfg::kBtnRearmMask);
    if (edge_pressed(buttons, g_prev_buttons, master_cfg::kBtnSpeedMask)) {
      g_speed_level = (g_speed_level % 3) + 1;
    }
  }

  // 3. Re-arm hanya untuk gripper: E-Stop lepas + stick netral + tombol re-arm
  if (g_estop_latched && !estop_active && stick_neutral && rearm_pressed) {
    g_estop_latched = false;
  }

  // 4. Kontrol Gripper
  if (g_estop_latched) {
    // Batalkan aksi aktif di FSM agar tidak selesai palsu setelah re-arm
    g_gripper_fsm.trigger_retry(now_ms);
    g_gripper_hw.stop();
  } else {
    const bool chassis_stationary =
        (std::fabs(twist.vx) < 1e-3f && std::fabs(twist.vy) < 1e-3f &&
         std::fabs(twist.wz) < 1e-3f);
    const bool r1_held =
        joy_connected && ((buttons & master_cfg::kBtnR1Mask) != 0);
    const bool handover_chord =
        r1_held && ((buttons & master_cfg::kBtnRightActionMask) != 0);

    tr::GripperContext gctx{};
    // Di MVP manual (tanpa lokalisasi lapangan), izin zona dikonfirmasi operator
    gctx.in_allowed_release_zone = true;
    gctx.in_transfer_area = true;
    gctx.chassis_stationary = chassis_stationary;
    gctx.handover_chord_held = handover_chord;

    if (joy_connected) {
      if (edge_pressed(buttons, g_prev_buttons, master_cfg::kBtnRetryMask)) {
        g_gripper_fsm.trigger_retry(now_ms);
      } else if (handover_chord &&
                 g_gripper_fsm.state() == tr::GripperState::kHolding &&
                 g_gripper_fsm.has_mustika()) {
        g_gripper_fsm.request_handover_mustika(now_ms, gctx);
      } else if (edge_pressed(buttons, g_prev_buttons,
                              master_cfg::kBtnPickBlockMask)) {
        g_gripper_fsm.request_pick_block(now_ms);
      } else if (edge_pressed(buttons, g_prev_buttons,
                              master_cfg::kBtnReleaseBlockMask)) {
        g_gripper_fsm.request_release_block(now_ms, gctx);
      } else if (!r1_held && edge_pressed(buttons, g_prev_buttons,
                                          master_cfg::kBtnPickMustikaMask)) {
        g_gripper_fsm.request_pick_mustika(now_ms);
      }
    }

    // Tetap tick agar durasi aksi & timeout selesai aman meski joystick terputus
    g_gripper_fsm.tick(now_ms, gctx);
  }

  g_prev_buttons = buttons;

  // 5. Interlock kecepatan saat membawa beban & pose lift belum terverifikasi
  if (!g_gripper_fsm.is_carry_pose_safe()) {
    twist.vx *= master_cfg::kUnsafeCarrySpeedScale;
    twist.vy *= master_cfg::kUnsafeCarrySpeedScale;
    twist.wz *= master_cfg::kUnsafeCarrySpeedScale;
  }

  // 6. Kinematika invers & kirim ke 3 modul (satu arah, tanpa menunggu modul)
  // Tidak mengirim = modul berhenti sendiri setelah kCmdTimeoutMs
  const bool driving =
      joy_connected && g_joy_reported && g_neutral_seen && !estop_active;

  tr::simple::DriveCmd cmd[3]{};
  if (driving) {
    tr::ModuleTarget targets[3]{};
    g_kinematics.inverse(twist, g_last_steer_rad, targets,
                         master_cfg::kMaxWheelMps);
    const float pwm_per_mps =
        (255.0f * g_speed_level / 3.0f) / master_cfg::kMaxWheelMps;
    for (int i = 0; i < 3; ++i) {
      g_last_steer_rad[i] = targets[i].steer_rad;
      cmd[i].angle_deg = tr::wrap_deg(targets[i].steer_rad * 180.0f / tr::kPi +
                                      master_cfg::kSteerTrimDeg[i]);
      cmd[i].speed_pwm = targets[i].speed_mps * pwm_per_mps;
      send_module_cmd(i, cmd[i]);
    }
  }

#ifdef TR_ENABLE_MICROROS
  g_ros.spin(now_ms, driving && !stick_neutral, estop_active,
             joy_connected && !stick_neutral, g_odom, false);
#else
  print_status(now_ms, estop_active, joy_connected, driving, buttons, cmd);
#endif
}
