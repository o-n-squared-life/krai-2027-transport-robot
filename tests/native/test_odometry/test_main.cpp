#include <cmath>
#include <limits>

#include <tr/odometry.hpp>
#include <unity.h>

namespace {

constexpr float kPi = 3.14159265358979f;

// 100 Hz selama `steps` sampel setelah sampel awal
void run(tr::WheelOdometry& odom, uint32_t& now, const tr::Twist2D& v, int steps) {
  for (int i = 0; i <= steps; ++i) {
    now += 10000;
    TEST_ASSERT_TRUE(odom.update(now, true, v));
  }
}

void test_straight_and_lateral() {
  tr::WheelOdometry odom;
  uint32_t now = 0;
  run(odom, now, {1.0f, 0.5f, 0.0f}, 100);
  // sampel pertama hanya menetapkan waktu awal
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, odom.pose().x);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, odom.pose().y);
}

void test_ccw_quarter_then_forward_moves_left() {
  tr::WheelOdometry odom;
  uint32_t now = 0;
  run(odom, now, {0.0f, 0.0f, kPi / 2.0f}, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, kPi / 2.0f, odom.pose().yaw);
  odom.update(now, false, {});
  run(odom, now, {1.0f, 0.0f, 0.0f}, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, odom.pose().x);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, odom.pose().y);
}

void test_gap_and_invalid_data_do_not_move_pose() {
  tr::WheelOdometry odom;
  uint32_t now = 0;
  run(odom, now, {1.0f, 0.0f, 0.0f}, 10);
  const float x = odom.pose().x;
  now += 5000000;
  odom.update(now, true, {1.0f, 0.0f, 0.0f});
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, x, odom.pose().x);
  now += 10000;
  TEST_ASSERT_FALSE(odom.update(now, false, {1.0f, 0.0f, 0.0f}));
  now += 10000;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  TEST_ASSERT_FALSE(odom.update(now, true, {nan, 0.0f, 0.0f}));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, x, odom.pose().x);
}

void test_timer_wraparound() {
  tr::WheelOdometry odom;
  uint32_t now = 0xFFFFFFFFu - 505000u;
  run(odom, now, {1.0f, 0.0f, 0.0f}, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, odom.pose().x);
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_straight_and_lateral);
  RUN_TEST(test_ccw_quarter_then_forward_moves_left);
  RUN_TEST(test_gap_and_invalid_data_do_not_move_pose);
  RUN_TEST(test_timer_wraparound);
  return UNITY_END();
}
