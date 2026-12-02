#include <Arduino.h>
#include <USBHost_t36.h>
#include <cmath>
#include <cstring>

#include <tr/gripper_fsm.hpp>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>

#include "gripper_adapter.hpp"
#include "master_config.hpp"

namespace {

// --- USB Host Joystick ---
USBHost g_usb;
USBHub g_hub1(g_usb);
USBHIDParser g_hid1(g_usb);
JoystickController g_joy(g_usb);

// --- 3 UART ke Modul STM32 ---
HardwareSerial* const kModulePorts[3] = {&Serial5, &Serial4, &Serial3};

// --- Domain & Protokol Swerve ---
tr::SwerveKinematics3 g_kinematics(master_cfg::kModuleGeom);
tr::StreamParser g_parsers[3];
tr::ModuleFeedback g_feedback[3]{};
uint32_t g_last_fb_ms[3] = {0, 0, 0};
uint8_t g_tx_seq[3] = {0, 0, 0};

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
bool g_request_clear_fault = false;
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
  tr::StreamParser::Frame frame{};
  for (int i = 0; i < 3; ++i) {
    while (kModulePorts[i]->available() > 0) {
      const uint8_t b = static_cast<uint8_t>(kModulePorts[i]->read());
      if (g_parsers[i].feed(b, frame)) {
        if (frame.type == tr::MsgType::kModuleFeedback &&
            frame.length == sizeof(tr::ModuleFeedback)) {
          std::memcpy(&g_feedback[i], frame.payload, sizeof(tr::ModuleFeedback));
          g_last_fb_ms[i] = now_ms;
        }
      }
    }
  }
}

void send_module_cmd(int idx, const tr::ModuleTarget& target, uint8_t flags) {
  tr::ModuleCommand cmd{};
  cmd.steer_rad = target.steer_rad;
  cmd.drive_mps = target.speed_mps;
  cmd.flags = flags;

  uint8_t wire[64]{};
  const size_t n = tr::encode_frame(tr::MsgType::kModuleCommand, g_tx_seq[idx]++,
                                    &cmd, sizeof(cmd), wire, sizeof(wire));
  if (n > 0) {
    kModulePorts[idx]->write(wire, n);
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(master_cfg::kPinEstopSense, INPUT_PULLUP);
  g_gripper_hw.begin();

  for (int i = 0; i < 3; ++i) {
    kModulePorts[i]->begin(master_cfg::kUartBaud);
  }

  g_usb.begin();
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

  // 2. Baca joystick (jika terputus -> netral & aman)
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
    rearm_pressed = edge_pressed(buttons, g_prev_buttons, master_cfg::kBtnRearmMask);
  }

  // 3. Prosedur Re-Arm: E-Stop lepas + stick netral + tombol re-arm ditekan
  if (g_estop_latched && !estop_active && stick_neutral && rearm_pressed) {
    g_estop_latched = false;
    g_request_clear_fault = true;
  }

  // 4. Kontrol Gripper
  if (g_estop_latched) {
      g_gripper_fsm.trigger_retry(now_ms);
      g_gripper_hw.stop();
  } else {
    const bool chassis_stationary =
        (std::fabs(twist.vx) < 1e-3f && std::fabs(twist.vy) < 1e-3f &&
         std::fabs(twist.wz) < 1e-3f);
    const bool handover_chord =
        joy_connected && ((buttons & master_cfg::kBtnR1Mask) != 0) &&
        ((buttons & master_cfg::kBtnRightActionMask) != 0);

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
      } else if (edge_pressed(buttons, g_prev_buttons,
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

  if (!g_estop_latched && joy_connected) {
    g_kinematics.inverse(twist, current_steer, targets, master_cfg::kMaxWheelMps);
    cmd_flags = tr::kCmdEnable;
    if (g_request_clear_fault) {
      cmd_flags |= tr::kCmdClearFault;
      g_request_clear_fault = false;
    }
  } else {
    // Aman: drive = 0, steering hold sudut terakhir
    for (int i = 0; i < 3; ++i) {
      targets[i].speed_mps = 0.0f;
      targets[i].steer_rad = current_steer[i];
    }
  }

  for (int i = 0; i < 3; ++i) {
    send_module_cmd(i, targets[i], cmd_flags);
  }
}