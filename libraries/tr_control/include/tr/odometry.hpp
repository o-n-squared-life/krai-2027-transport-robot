#pragma once

#include <cmath>
#include <cstdint>

#include <tr/kinematics.hpp>

namespace tr {

struct Pose2D {
  float x = 0.0f;
  float y = 0.0f;
  float yaw = 0.0f;
};

// Integrasi twist badan menjadi pose di frame odom (REP-103).
class WheelOdometry {
 public:
  // Celah lebih panjang dari ini tidak diintegrasikan
  static constexpr uint32_t kMaxStepUs = 100000;

  // valid = false jika data modul tidak lengkap; pose ditahan.
  // Return true jika pose dan twist sampel ini boleh dipublikasikan.
  bool update(uint32_t now_us, bool valid, const Twist2D& twist) {
    if (!valid || !std::isfinite(twist.vx) || !std::isfinite(twist.vy) ||
        !std::isfinite(twist.wz)) {
      has_prev_ = false;
      return false;
    }
    const uint32_t step_us = now_us - prev_us_;
    if (has_prev_ && step_us <= kMaxStepUs) {
      const float dt = static_cast<float>(step_us) * 1e-6f;
      const float mid = pose_.yaw + 0.5f * twist.wz * dt;
      pose_.x += (twist.vx * std::cos(mid) - twist.vy * std::sin(mid)) * dt;
      pose_.y += (twist.vx * std::sin(mid) + twist.vy * std::cos(mid)) * dt;
      pose_.yaw = wrap(pose_.yaw + twist.wz * dt);
    }
    has_prev_ = true;
    prev_us_ = now_us;
    twist_ = twist;
    return true;
  }

  const Pose2D& pose() const { return pose_; }
  const Twist2D& twist() const { return twist_; }

 private:
  static float wrap(float a) { return std::atan2(std::sin(a), std::cos(a)); }

  Pose2D pose_{};
  Twist2D twist_{};
  uint32_t prev_us_ = 0;
  bool has_prev_ = false;
};

}  // namespace tr
