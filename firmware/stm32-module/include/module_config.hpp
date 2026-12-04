#pragma once

// Satu firmware untuk ketiga modul (tanpa ID). Beda nilai nol antar modul
// diatur di master_config.hpp (kSteerTrimDeg).

#include <Arduino.h>
#include <cstdint>

namespace slave_cfg {

// ================= OPSI SENSOR STEERING =================
// AS5600 + reed : homing ke reed saat boot, lalu steering pakai AS5600
// AS5600 saja   : tanpa gerak homing, nol = kSteerZeroDeg
// reed saja     : roda diluruskan ke reed saat boot, lalu steering MATI
// keduanya mati : steering MATI (hanya drive)
constexpr bool kUseAs5600 = true;
constexpr bool kUseReed = true;

// --- UART dari Teensy (Serial1 remap PB7/PB6) ---
constexpr uint32_t kUartRxPin = PB7;
constexpr uint32_t kUartTxPin = PB6;

// --- AS5600 (I2C2) ---
constexpr uint32_t kAs5600Sda = PB11;
constexpr uint32_t kAs5600Scl = PB10;

// --- Reed switch homing ---
constexpr uint32_t kReedSwitchPin = PA8;
// NC ke GND dengan pull-up: normal LOW, kena magnet HIGH. Cek di Serial.
constexpr int kReedActiveLevel = HIGH;
// Sudut roda (derajat, +CCW) pada tepi reed. 0 = reed tepat di posisi lurus.
constexpr float kReedOffsetDeg = 0.0f;
constexpr float kHomingPwm = 130.0f;  // tanda menentukan arah cari
constexpr uint32_t kHomingTimeoutMs = 5000;
constexpr float kHomingMaxTravelDeg = 360.0f;
static_assert(kHomingMaxTravelDeg > 0.0f && kHomingMaxTravelDeg <= 360.0f);

// Dipakai hanya jika kUseReed = false: sudut mentah AS5600 saat roda lurus.
// Beda antar modul diisi lewat kSteerTrimDeg di master.
constexpr float kSteerZeroDeg = 0.0f;

// --- Motor BTS7960 ---
constexpr uint8_t kSteerRpwm = PA6;
constexpr uint8_t kSteerLpwm = PB1;
constexpr uint8_t kDriveRpwm = PA7;  // IN_A
constexpr uint8_t kDriveLpwm = PB0;  // IN_B

// --- Arah (+1 atau -1) ---
constexpr float kSensorSign = 1.0f;      // +sudut sensor = CCW dilihat dari atas
constexpr float kSteerMotorSign = 1.0f;  // balik jika steering berputar terus
constexpr float kDriveMotorSign = 1.0f;

// --- Kontrol steering (PWM per derajat) ---
constexpr float kSteerKp = 5.0f;
constexpr float kSteerDeadbandDeg = 2.0f;
constexpr float kSteerMinPwm = 0.0f;  // naikkan (mis. 130) jika berhenti sebelum target

// Pengaman: error > ini selama waktu ini -> motor mati sampai reset (0 = mati)
constexpr float kGuardErrorDeg = 40.0f;
constexpr uint32_t kGuardTimeMs = 1500;

}  // namespace slave_cfg
