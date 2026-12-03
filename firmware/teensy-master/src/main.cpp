#include <Arduino.h>
#include <USBHost_t36.h>
#include <cmath>
#include <cstdint>

#include <tr/gripper_fsm.hpp>
#include <tr/kinematics.hpp>
#include <tr/link_safety.hpp>
#include <tr/odometry.hpp>
#include <tr/protocol.hpp>

#include "gripper_adapter.hpp"
#include "master_config.hpp"
#ifdef TR_ENABLE_MICROROS
#include "ros_bridge.hpp"
#endif

namespace {

// Set false sementara hanya jika sedang uji bench 1 modul saja
constexpr bool kRequireAllModulesOnline = true;
constexpr uint8_t kFbHomedBit = 0x80;
constexpr uint8_t kFbFaultMask = 0x7F;

// --- USB Host Joystick ---
USBHost g_usb;
USBHub g_hub1(g_usb);
USBHIDParser g_hid1(g_usb);
JoystickController g_joy(g_usb);

// --- 3 UART ke Modul STM32 (Indeks 0..2 -> module_id 1..3) ---
HardwareSerial* const kModulePorts[3] = {&Serial5, &Serial4, &Serial3};

// --- Domain & Protokol Swerve ---
tr::SwerveKinematics3 g_kinematics(master_cfg::kModuleGeom);
tr::StreamParser g_parsers[3];
tr::Packet g_feedback[3]{};
bool g_has_fb[3] = {false, false, false};
uint32_t g_last_fb_ms[3] = {0, 0, 0};
uint32_t g_tx_seq[3] = {0, 0, 0};
uint32_t g_session_id = 1;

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
tr::DriveArming g_arming;
#ifdef TR_ENABLE_MICROROS
master_hw::RosBridge g_ros;
tr::WheelOdometry g_odom;
constexpr uint32_t kOdomMaxFeedbackAgeMs = 50;  // ICD: data modul basi
#endif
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

void poll_module_feedback(uint32_t now_ms) {
  tr::Packet pkt{};
  for (int i = 0; i < 3; ++i) {
    const uint8_t expected_id = static_cast<uint8_t>(i + 1);
    while (kModulePorts[i]->available() > 0) {
      const uint8_t b = static_cast<uint8_t>(kModulePorts[i]->read());
      if (g_parsers[i].feed(b, pkt)) {
        if (pkt.type == tr::MsgType::kModuleFeedback &&
            pkt.module_id == expected_id &&
            pkt.session == g_session_id) {
          g_feedback[i] = pkt;
          g_has_fb[i] = true;
          g_last_fb_ms[i] = now_ms;
        }
      }
    }
  }
}

bool are_modules_healthy(uint32_t now_ms) {
  if (!kRequireAllModulesOnline) {
    return true;
  }
  for (int i = 0; i < 3; ++i) {
    if (!g_has_fb[i]) return false;
    if ((now_ms - g_last_fb_ms[i]) > tr::kWatchdogTimeoutMs) return false;
    const bool homed = (g_feedback[i].flags & kFbHomedBit) != 0;
    const uint8_t fault = g_feedback[i].flags & kFbFaultMask;
    if (!homed || fault != tr::kFaultNone) return false;
  }
  return true;
}

#ifdef TR_ENABLE_MICROROS
// Odometri hanya dari tiga modul yang segar dan homed; tidak ada data karangan
bool update_odometry(uint32_t now_ms) {
  tr::ModuleTarget meas[3]{};
  bool valid = true;
  for (int i = 0; i < 3; ++i) {
    valid = valid && g_has_fb[i] &&
            (now_ms - g_last_fb_ms[i]) <= kOdomMaxFeedbackAgeMs &&
            (g_feedback[i].flags & kFbHomedBit) != 0;
    meas[i].steer_rad = g_feedback[i].steer_rad;
    meas[i].speed_mps = g_feedback[i].drive_mps;
  }
  tr::Twist2D twist{};
  valid = valid && g_kinematics.forward(meas, twist);
  return g_odom.update(micros(), valid, twist);
}
#endif

void send_module_cmd(int idx, const tr::ModuleTarget& target, uint8_t flags,
                     uint32_t now_ms) {
  tr::Packet pkt{};
  pkt.type = tr::MsgType::kModuleCommand;
  pkt.module_id = static_cast<uint8_t>(idx + 1);
  pkt.flags = flags;
  pkt.session = g_session_id;
  pkt.seq = ++g_tx_seq[idx];
  pkt.time_ms = now_ms;
  pkt.steer_rad = target.steer_rad;
  pkt.drive_mps = target.speed_mps;
  pkt.drive_ticks = 0;

  tr::EncodedFrame wire{};
  if (tr::encode_packet(pkt, wire)) {
    kModulePorts[idx]->write(wire.bytes, wire.size);
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(master_cfg::kPinEstopSense, INPUT_PULLUP);
  g_gripper_hw.begin();

  // Pastikan session_id selalu != 0
  g_session_id = micros() | 1u;

  for (int i = 0; i < 3; ++i) {
    kModulePorts[i]->begin(master_cfg::kUartBaud);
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

  poll_module_feedback(now_ms);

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

  if (joy_connected) {
    // REP-103: stick atas (-Y) = +vx, stick kiri (-X) = +vy, stick kanan kiri = +wz (CCW)
    const float nx = -normalize_axis(g_joy.getAxis(master_cfg::kAxisLy));
    const float ny = -normalize_axis(g_joy.getAxis(master_cfg::kAxisLx));
    const float nw = -normalize_axis(g_joy.getAxis(master_cfg::kAxisRx));

    twist.vx = nx * master_cfg::kMaxVxMps;
    twist.vy = ny * master_cfg::kMaxVyMps;
    twist.wz = nw * master_cfg::kMaxWzRadps;

    stick_neutral = (nx == 0.0f && ny == 0.0f && nw == 0.0f);
    buttons = g_joy.getButtons();
    rearm_pressed =
        edge_pressed(buttons, g_prev_buttons, master_cfg::kBtnRearmMask);
  }

  // 3. Prosedur Re-Arm: E-Stop lepas + stick netral + tombol re-arm ditekan
  if (g_estop_latched && !estop_active && stick_neutral && rearm_pressed) {
    g_estop_latched = false;
  }

  // Izin gerak: hilang saat E-Stop atau modul tidak sehat, pulih lewat re-arm
  const bool modules_ok = are_modules_healthy(now_ms);
  g_arming.update(now_ms,
                  {estop_active, modules_ok, stick_neutral, rearm_pressed});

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

  // 6. Hitung kinematika invers & kirim ke 3 modul STM32
  const float current_steer[3] = {
      g_feedback[0].steer_rad,
      g_feedback[1].steer_rad,
      g_feedback[2].steer_rad,
  };

  tr::ModuleTarget targets[3]{};
  uint8_t cmd_flags = tr::kCmdNone;

  if (g_arming.motion_allowed() && joy_connected) {
    g_kinematics.inverse(twist, current_steer, targets, master_cfg::kMaxWheelMps);
    cmd_flags = tr::kCmdEnable;
  } else {
    // Aman: drive = 0, steering hold sudut terakhir
    for (int i = 0; i < 3; ++i) {
      targets[i].speed_mps = 0.0f;
      targets[i].steer_rad = current_steer[i];
    }
    if (g_arming.send_clear_fault()) {
      cmd_flags = tr::kCmdClearFault;
    }
  }

  for (int i = 0; i < 3; ++i) {
    send_module_cmd(i, targets[i], cmd_flags, now_ms);
  }

#ifdef TR_ENABLE_MICROROS
  // Setelah perintah modul terkirim, agar jalur manual didahulukan
  const bool odom_valid = update_odometry(now_ms);
  g_ros.spin(now_ms, g_arming.motion_allowed(), estop_active,
             joy_connected && !stick_neutral, g_odom, odom_valid);
#endif
}