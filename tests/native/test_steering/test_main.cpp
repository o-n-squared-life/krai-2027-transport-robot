#include <unity.h>

#include <tr/steering.hpp>

using tr::ReedHoming;
using State = tr::ReedHoming::State;

void setUp() {}
void tearDown() {}

static void test_wrap_and_pwm() {
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -170.0f, tr::wrap_deg(190.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 170.0f, tr::wrap_deg(-190.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f, tr::wrap_deg(730.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, tr::steer_pwm(1.5f, 5.0f, 2.0f, 0.0f));
  TEST_ASSERT_EQUAL_FLOAT(50.0f, tr::steer_pwm(10.0f, 5.0f, 2.0f, 0.0f));
  TEST_ASSERT_EQUAL_FLOAT(-130.0f, tr::steer_pwm(-10.0f, 5.0f, 2.0f, 130.0f));
  TEST_ASSERT_EQUAL_FLOAT(255.0f, tr::steer_pwm(170.0f, 5.0f, 2.0f, 0.0f));
}

static void test_homing_stops_on_edge() {
  ReedHoming h(1000);
  TEST_ASSERT_TRUE(h.update(0, false) == State::kSeeking);
  TEST_ASSERT_TRUE(h.rotating());
  TEST_ASSERT_TRUE(h.update(10, true) == State::kSeeking);  // belum debounce
  TEST_ASSERT_TRUE(h.update(14, true) == State::kDone);
  TEST_ASSERT_FALSE(h.rotating());
}

static void test_homing_leaves_window_first() {
  ReedHoming h(1000);
  TEST_ASSERT_TRUE(h.update(0, true) == State::kLeaving);
  h.update(10, false);
  TEST_ASSERT_TRUE(h.update(14, false) == State::kSeeking);
  h.update(20, true);
  TEST_ASSERT_TRUE(h.update(24, true) == State::kDone);
}

static void test_homing_timeout() {
  ReedHoming h(100);
  h.update(0, false);
  TEST_ASSERT_TRUE(h.update(100, false) == State::kFailed);
  TEST_ASSERT_FALSE(h.rotating());
  TEST_ASSERT_TRUE(h.update(200, true) == State::kFailed);
}

static void test_guard() {
  tr::SteerGuard g(40.0f, 1500);
  TEST_ASSERT_FALSE(g.update(0, 90.0f));
  TEST_ASSERT_FALSE(g.update(1000, 10.0f));
  TEST_ASSERT_FALSE(g.update(1100, 10.0f));  // menetap: tercapai
  TEST_ASSERT_FALSE(g.update(1200, 90.0f));
  TEST_ASSERT_FALSE(g.update(2600, 90.0f));
  TEST_ASSERT_TRUE(g.update(2700, 90.0f));
  TEST_ASSERT_TRUE(g.update(9000, 0.0f));  // latch

  tr::SteerGuard spin(40.0f, 1500);  // berputar terus, lewat target sekilas
  bool tripped = false;
  for (uint32_t t = 0; t <= 2000; t += 10) {
    tripped = spin.update(t, (t % 300) < 50 ? 5.0f : 120.0f);
  }
  TEST_ASSERT_TRUE(tripped);

  tr::SteerGuard off(40.0f, 0);
  off.update(0, 90.0f);
  TEST_ASSERT_FALSE(off.update(100000, 90.0f));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_wrap_and_pwm);
  RUN_TEST(test_homing_stops_on_edge);
  RUN_TEST(test_homing_leaves_window_first);
  RUN_TEST(test_homing_timeout);
  RUN_TEST(test_guard);
  return UNITY_END();
}
