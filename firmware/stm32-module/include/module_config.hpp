#pragma once

#include <Arduino.h>
#include <cstdint>

namespace slave_cfg {

    // Ganti kPinIdBit0 & kPinIdBit1 menjadi:
constexpr uint8_t kPinIdBit0 = PB12;  // pull-up internal; jumper ke GND = bit 1
constexpr uint8_t kPinIdBit1 = PB13;
    
    // Tambahkan pin I2C2 AS5600:
constexpr uint32_t kAs5600Sda = PB11;
constexpr uint32_t kAs5600Scl = PB10;
    
    // Tambahkan skala encoder drive (TBD: ukur fisik jumlah tick 4x per 1 putaran roda):
constexpr float kDriveTicksPerRev = 1000.0f;

// --- Pin UART ke Teensy (Serial1 remap PB7/PB6) ---
constexpr uint32_t kUartRxPin = PB7;
constexpr uint32_t kUartTxPin = PB6;
constexpr uint32_t kUartBaud = 115200;  // naikkan ke 460800 setelah kabel teruji

// --- Pin Driver Motor BTS7960 (sesuai wiring robot) ---
constexpr uint8_t kSteerRpwm = PA6;
constexpr uint8_t kSteerLpwm = PB1;
constexpr uint8_t kDriveRpwm = PA7;  // IN_A
constexpr uint8_t kDriveLpwm = PB0;  // IN_B

// --- Encoder drive kuadratur (didekode lewat interrupt, bukan timer) ---
// Jika tanda kecepatan terbalik terhadap arah motor, tukar A dan B di sini
constexpr uint32_t kDriveEncA = PB14;
constexpr uint32_t kDriveEncB = PB15;

// Reed switch homing (NC). Belum dipakai: sudut steering dari AS5600.
// Jangan dipakai sebagai output.
constexpr uint32_t kReedSwitchPin = PA8;

// --- Parameter Fisik & Kontrol (TBD: isi setelah kalibrasi fisik) ---
constexpr float kWheelDiameterM = 0.0985f;
constexpr float kMaxWheelMps = 2.5f;
constexpr float kSteerKp = 180.0f;
constexpr float kSteerKi = 0.0f;
constexpr float kSteerKd = 2.0f;

struct PerModuleParams {
  float as5600_zero_rad;  // offset nol saat roda menghadap +x
  float steer_dir;        // +1.0 atau -1.0 agar +angle = CCW
  float drive_dir;        // +1.0 atau -1.0 agar +speed = maju (+x)
};

// Indeks 0 = Modul 1, 1 = Modul 2, 2 = Modul 3
constexpr PerModuleParams kModules[3] = {
    {0.0f, 1.0f, 1.0f},  // Modul 1 (TBD)
    {0.0f, 1.0f, 1.0f},  // Modul 2 (TBD)
    {0.0f, 1.0f, 1.0f},  // Modul 3 (TBD)
};

inline uint8_t read_module_id() {
  pinMode(kPinIdBit0, INPUT_PULLUP);
  pinMode(kPinIdBit1, INPUT_PULLUP);
  const uint8_t b0 = (digitalRead(kPinIdBit0) == LOW) ? 1 : 0;
  const uint8_t b1 = (digitalRead(kPinIdBit1) == LOW) ? 1 : 0;
  const uint8_t id = static_cast<uint8_t>((b1 << 1) | b0);
  return (id < 3) ? id : 0;
}

}  // namespace slave_cfg