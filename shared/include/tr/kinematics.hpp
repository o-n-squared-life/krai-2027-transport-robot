#pragma once

#include <cmath>
#include <cstddef>

namespace tr {

constexpr float kPi = 3.14159265358979323846f;

struct Twist2D {
  float vx;  // m/s (+maju)
  float vy;  // m/s (+kiri)
  float wz;  // rad/s (+CCW)
};

struct ModuleGeometry {
  float x;          // meter dari pusat rotasi (+maju)
  float y;          // meter dari pusat rotasi (+kiri)
  float zero_rad;   // offset nol AS5600 (rad)
};

struct ModuleTarget {
  float speed_mps;
  float steer_rad;
};

inline float wrap_angle(float rad) {
  while (rad > kPi) rad -= 2.0f * kPi;
  while (rad < -kPi) rad += 2.0f * kPi;
  return rad;
}

class SwerveKinematics3 {
 public:
  explicit SwerveKinematics3(const ModuleGeometry (&geom)[3]) {
    for (size_t i = 0; i < 3; ++i) {
      geom_[i] = geom[i];
    }
  }

  // Hitung target 3 modul + optimasi rotasi terpendek (dengan histeresis)
  void inverse(const Twist2D& cmd, const float (&current_steer_rad)[3],
               ModuleTarget (&out)[3], float max_wheel_mps,
               float flip_hysteresis_rad = 0.087f /* ~5 deg */) const {
    float max_speed = 0.0f;

    for (size_t i = 0; i < 3; ++i) {
      // REP-103: v_i = v + omega x r_i
      const float vix = cmd.vx - cmd.wz * geom_[i].y;
      const float viy = cmd.vy + cmd.wz * geom_[i].x;
      const float speed = std::hypot(vix, viy);

      if (speed < 1e-4f) {
        // Hold sudut terakhir saat perintah nol
        out[i].speed_mps = 0.0f;
        out[i].steer_rad = current_steer_rad[i];
        continue;
      }

      const float desired_angle = wrap_angle(std::atan2(viy, vix) - geom_[i].zero_rad);
      const float delta = wrap_angle(desired_angle - current_steer_rad[i]);

      if (std::fabs(delta) > (kPi * 0.5f + flip_hysteresis_rad)) {
        out[i].speed_mps = -speed;
        out[i].steer_rad = wrap_angle(desired_angle + kPi);
      } else {
        out[i].speed_mps = speed;
        out[i].steer_rad = desired_angle;
      }

      if (std::fabs(out[i].speed_mps) > max_speed) {
        max_speed = std::fabs(out[i].speed_mps);
      }
    }

    // Desaturasi proporsional agar arah gerak tidak berubah saat melebihi batas
    if (max_speed > max_wheel_mps && max_wheel_mps > 0.0f) {
      const float scale = max_wheel_mps / max_speed;
      for (size_t i = 0; i < 3; ++i) {
        out[i].speed_mps *= scale;
      }
    }
  }

 private:
  ModuleGeometry geom_[3]{};
};

}  // namespace tr