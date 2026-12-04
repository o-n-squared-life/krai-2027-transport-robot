#pragma once

#include <Arduino.h>
#include <cstdint>
#include <tr/kinematics.hpp>

namespace master_cfg {

// --- UART ke 3 Modul STM32 ---
// Satu arah (Teensy TX -> STM32 PB7), baud di tr/simple_link.hpp.
// Urutan: modul 1 depan = Serial5, 2 belakang kiri = Serial3, 3 belakang kanan = Serial4

// Koreksi nol steering per modul (derajat, +CCW), ditambahkan ke setiap target
constexpr float kSteerTrimDeg[3] = {0.0f, 0.0f, 0.0f};

// --- Pin E-Stop Sense (read-only; E-Stop fisik tetap memutus daya aktuator) ---
constexpr uint8_t kPinEstopSense = 2;       // TBD: sesuaikan wiring final
constexpr bool kEstopActiveLow = true;      // true jika E-Stop aktif menarik pin ke GND

// --- Mapping Joystick (USBHost_t36) ---
constexpr uint8_t kAxisLx = 0;       // stick kiri X -> strafe (vy)
constexpr uint8_t kAxisLy = 1;       // stick kiri Y -> maju/mundur (vx)
constexpr uint8_t kAxisRx = 2;       // stick kanan X -> rotasi (wz)
constexpr int kAxisCenter = 128;
constexpr int kAxisDeadzone = 15;
constexpr uint32_t kBtnRearmMask = 0x200;   // contoh tombol START (TBD: sesuaikan gamepad)

// --- Batas Kecepatan Manual ---
constexpr float kMaxVxMps = 1.5f;
constexpr float kMaxVyMps = 1.5f;
// 6 rad/s x radius 0.25 m = 1.5 m/s: rotasi penuh memakai PWM penuh
constexpr float kMaxWzRadps = 6.0f;
// Roda di kMaxWheelMps = PWM 255 pada level kecepatan tertinggi
constexpr float kMaxWheelMps = 1.5f;

// Level kecepatan 1..3 (PWM maks 85/170/255), diganti dengan tombol L1
constexpr uint32_t kBtnSpeedMask = 0x10;
constexpr int kDefaultSpeedLevel = 2;

// --- Pin Driver Motor Gripper (BTS7960 / H-Bridge) ---
// TBD: sesuaikan dengan pin PWM bebas di Teensy 4.1
constexpr uint8_t kGripperRpwm = 3;
constexpr uint8_t kGripperLpwm = 4;
constexpr uint8_t kGripperOpenPwm = 160;
constexpr uint8_t kGripperClosePwm = 160;
constexpr uint8_t kGripperHoldPwm = 40;  // set 0 jika mekanisme self-locking

// --- Mapping Tombol Gripper (TBD: sesuaikan bitmask gamepad USBHost_t36) ---
constexpr uint32_t kBtnPickBlockMask = 0x01;     // mis. X / Square
constexpr uint32_t kBtnReleaseBlockMask = 0x02;  // mis. A / Cross
constexpr uint32_t kBtnPickMustikaMask = 0x04;   // mis. B / Circle
constexpr uint32_t kBtnRetryMask = 0x08;         // mis. Y / Triangle
constexpr uint32_t kBtnR1Mask = 0x20;            // R1 (untuk chord handover)
constexpr uint32_t kBtnRightActionMask = 0x04;   // Right Action (chord 300 ms dengan R1)

// Batas kecepatan rendah saat membawa beban & pose lift belum terverifikasi
constexpr float kUnsafeCarrySpeedScale = 0.25f;

// --- Geometri 3 Modul dalam REP-103 (meter dari pusat rotasi) ---
// TBD: ganti dengan hasil pengukuran fisik OD-01 sebelum uji lantai
constexpr float kWheelRadiusFromCenter = 0.25f;
constexpr tr::ModuleGeometry kModuleGeom[3] = {
    {kWheelRadiusFromCenter, 0.0f, 0.0f},                                     // Modul 1: depan (+x)
    {-0.5f * kWheelRadiusFromCenter, 0.8660254f * kWheelRadiusFromCenter, 0.0f},   // Modul 2: belakang-kiri
    {-0.5f * kWheelRadiusFromCenter, -0.8660254f * kWheelRadiusFromCenter, 0.0f},  // Modul 3: belakang-kanan
};

inline bool read_estop_active() {
  const int val = digitalRead(kPinEstopSense);
  return kEstopActiveLow ? (val == LOW) : (val == HIGH);
}

}  // namespace master_cfg