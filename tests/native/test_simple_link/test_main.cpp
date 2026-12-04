#include <unity.h>

#include <cmath>

#include <tr/simple_link.hpp>

using namespace tr::simple;

void setUp() {}
void tearDown() {}

static bool feed_all(Parser& p, const uint8_t* data, size_t n, DriveCmd& out) {
  bool got = false;
  for (size_t i = 0; i < n; ++i) got = p.feed(data[i], out) || got;
  return got;
}

static void test_roundtrip() {
  uint8_t frame[kFrameSize];
  encode({-90.5f, 170.0f}, frame);
  TEST_ASSERT_EQUAL_HEX8(0xAA, frame[0]);
  Parser p;
  DriveCmd out{};
  TEST_ASSERT_TRUE(feed_all(p, frame, kFrameSize, out));
  TEST_ASSERT_EQUAL_FLOAT(-90.5f, out.angle_deg);
  TEST_ASSERT_EQUAL_FLOAT(170.0f, out.speed_pwm);
}

static void test_bad_checksum_then_recovers() {
  uint8_t frame[kFrameSize];
  encode({10.0f, 20.0f}, frame);
  frame[3] ^= 0x01;
  Parser p;
  DriveCmd out{};
  TEST_ASSERT_FALSE(feed_all(p, frame, kFrameSize, out));
  encode({30.0f, 40.0f}, frame);
  TEST_ASSERT_TRUE(feed_all(p, frame, kFrameSize, out));
  TEST_ASSERT_EQUAL_FLOAT(30.0f, out.angle_deg);
}

static void test_non_finite_rejected() {
  uint8_t frame[kFrameSize];
  encode({NAN, 0.0f}, frame);
  Parser p;
  DriveCmd out{1.0f, 2.0f};
  TEST_ASSERT_FALSE(feed_all(p, frame, kFrameSize, out));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, out.angle_deg);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_roundtrip);
  RUN_TEST(test_bad_checksum_then_recovers);
  RUN_TEST(test_non_finite_rejected);
  return UNITY_END();
}
