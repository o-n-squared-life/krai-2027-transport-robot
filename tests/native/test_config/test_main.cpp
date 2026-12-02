// Konfigurasi sintetis hasil generator dipakai menelusuri satu perintah maju.
#include <cstdint>

#include <drive_config.hpp>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>
#include <unity.h>

namespace {

void test_fixture_is_qualified() {
  TEST_ASSERT_TRUE(tr_gen::kQualified);
  TEST_ASSERT_EQUAL_UINT32(0, tr_gen::kUnresolvedCount);
}

void test_forward_trace_uses_generated_geometry() {
  tr::ModuleGeometry geom[3]{};
  for (int i = 0; i < 3; ++i) {
    geom[i] = {tr_gen::kModulePoint[i][0], tr_gen::kModulePoint[i][1], 0.0f};
  }
  tr::SwerveKinematics3 kin(geom);
  const float steer[3] = {0.0f, 0.0f, 0.0f};
  tr::ModuleTarget out[3]{};
  kin.inverse({1.0f, 0.0f, 0.0f}, steer, out, tr_gen::kMaxWheelMps);

  for (int i = 0; i < 3; ++i) {
    tr::Packet tx{};
    tx.module_id = static_cast<uint8_t>(i + 1);
    tx.session = 1;
    tx.steer_rad = out[i].steer_rad;
    tx.drive_mps = out[i].speed_mps;
    tr::EncodedFrame wire{};
    TEST_ASSERT_TRUE(tr::encode_packet(tx, wire));

    tr::StreamParser parser;
    tr::Packet rx{};
    bool got = false;
    for (size_t b = 0; b < wire.size; ++b) got |= parser.feed(wire.bytes[b], rx);
    TEST_ASSERT_TRUE(got);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, rx.drive_mps);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, rx.steer_rad);
  }
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_fixture_is_qualified);
  RUN_TEST(test_forward_trace_uses_generated_geometry);
  return UNITY_END();
}
