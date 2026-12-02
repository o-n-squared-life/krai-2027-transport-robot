#include <cmath>
#include <cstring>
#include <limits>

#include <tr/gripper_fsm.hpp>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>

#include <unity.h>

namespace {

bool approx(float a, float b, float eps = 1e-4f) {
  return std::fabs(a - b) <= eps;
}

class FakeActuator : public tr::IGripperActuator {
 public:
  enum class Cmd { kNone, kOpen, kClose, kHold, kStop };
  Cmd last_cmd = Cmd::kNone;
  void open() override { last_cmd = Cmd::kOpen; }
  void close() override { last_cmd = Cmd::kClose; }
  void hold() override { last_cmd = Cmd::kHold; }
  void stop() override { last_cmd = Cmd::kStop; }
};

class FakeLift : public tr::ILiftFeedback {
 public:
  bool valid = true;
  bool carry = true;
  bool home = false;
  bool is_valid() const override { return valid; }
  bool is_at_carry_pose() const override { return carry; }
  bool is_at_home() const override { return home; }
};

void test_protocol_roundtrip_and_crc() {
  tr::Packet tx{};
  tx.type = tr::MsgType::kModuleCommand;
  tx.module_id = 2;
  tx.flags = tr::kCmdEnable;
  tx.session = 0x12345678;
  tx.seq = 7;
  tx.time_ms = 1000;
  tx.steer_rad = 1.25f;
  tx.drive_mps = -0.85f;
  tx.drive_ticks = -1234;

  tr::EncodedFrame wire{};
  TEST_ASSERT_TRUE(tr::encode_packet(tx, wire));
  TEST_ASSERT_TRUE(wire.size == tr::kMaxEncodedFrameSize);
  TEST_ASSERT_TRUE(wire.bytes[wire.size - 1] == tr::kCobsDelimiter);

  // 1. Decode frame normal setelah noise + delimiter sampah
  tr::StreamParser parser;
  tr::Packet rx{};
  TEST_ASSERT_TRUE(!parser.feed(0x55, rx));
  TEST_ASSERT_TRUE(!parser.feed(0x00, rx));
  bool got_frame = false;
  for (size_t i = 0; i < wire.size; ++i) {
    if (parser.feed(wire.bytes[i], rx)) got_frame = true;
  }
  TEST_ASSERT_TRUE(got_frame);
  TEST_ASSERT_TRUE(rx.type == tr::MsgType::kModuleCommand);
  TEST_ASSERT_TRUE(rx.module_id == 2);
  TEST_ASSERT_TRUE(rx.session == 0x12345678);
  TEST_ASSERT_TRUE(rx.seq == 7);
  TEST_ASSERT_TRUE(rx.drive_ticks == -1234);
  TEST_ASSERT_TRUE(approx(rx.steer_rad, 1.25f));
  TEST_ASSERT_TRUE(approx(rx.drive_mps, -0.85f));

  // 2. Uji frame korup (flip 1 bit) -> ditolak CRC
  wire.bytes[5] ^= 0x01;
  bool got_corrupt = false;
  for (size_t i = 0; i < wire.size; ++i) {
    if (parser.feed(wire.bytes[i], rx)) got_corrupt = true;
  }
  TEST_ASSERT_TRUE(!got_corrupt);

  // 3. Uji nilai NaN -> ditolak sejak encode
  tx.steer_rad = std::numeric_limits<float>::quiet_NaN();
  TEST_ASSERT_TRUE(!tr::encode_packet(tx, wire));
}

void test_kinematics_rep103() {
  const float r = 0.25f;
  const tr::ModuleGeometry geom[3] = {
      {r, 0.0f, 0.0f},                   // depan (+x)
      {-0.5f * r, 0.8660254f * r, 0.0f}, // belakang-kiri
      {-0.5f * r, -0.8660254f * r, 0.0f} // belakang-kanan
  };
  tr::SwerveKinematics3 kin(geom);
  const float zero_steer[3] = {0.0f, 0.0f, 0.0f};
  tr::ModuleTarget out[3]{};

  // Maju murni (+x) -> semua roda 1.0 m/s, sudut 0 rad
  kin.inverse({1.0f, 0.0f, 0.0f}, zero_steer, out, 3.0f);
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_TRUE(approx(out[i].speed_mps, 1.0f));
    TEST_ASSERT_TRUE(approx(out[i].steer_rad, 0.0f));
  }

  // Rotasi murni (+wz = 2 rad/s) -> kecepatan tangensial = wz * r = 0.5 m/s
  kin.inverse({0.0f, 0.0f, 2.0f}, zero_steer, out, 3.0f);
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_TRUE(approx(std::fabs(out[i].speed_mps), 0.5f));
  }
}

void test_forward_inverse_roundtrip() {
  // Geometri sengaja tidak simetris
  const tr::ModuleGeometry geom[3] = {
      {0.30f, 0.02f, 0.0f}, {-0.12f, 0.24f, 0.0f}, {-0.18f, -0.19f, 0.0f}};
  tr::SwerveKinematics3 kin(geom);
  const float steer[3] = {0.0f, 0.0f, 0.0f};
  const tr::Twist2D cases[] = {{1, 0, 0},  {-1, 0, 0},     {0, 1, 0},
                               {0, -1, 0}, {0.7f, 0.7f, 0}, {0, 0, 2},
                               {0, 0, -2}, {0.8f, -0.4f, 1.1f}};
  for (const auto& in : cases) {
    tr::ModuleTarget t[3]{};
    kin.inverse(in, steer, t, 100.0f);
    tr::Twist2D back{};
    TEST_ASSERT_TRUE(kin.forward(t, back));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, in.vx, back.vx);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, in.vy, back.vy);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, in.wz, back.wz);
  }

  const tr::ModuleGeometry same[3] = {{0.1f, 0.1f, 0.0f},
                                      {0.1f, 0.1f, 0.0f},
                                      {0.1f, 0.1f, 0.0f}};
  tr::ModuleTarget t[3]{};
  tr::Twist2D back{};
  TEST_ASSERT_FALSE(tr::SwerveKinematics3(same).forward(t, back));
}

void test_gripper_interlocks_and_handover() {
  FakeActuator act;
  FakeLift lift;
  tr::GripperFsm fsm(act, lift);
  tr::GripperContext ctx{};

  // Ambil 3 blok -> sukses
  uint32_t t = 0;
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_TRUE(fsm.request_pick_block(t) == tr::GripperResult::kOk);
    t += 400;
    fsm.tick(t, ctx);
    TEST_ASSERT_TRUE(fsm.block_count() == static_cast<uint8_t>(i + 1));
  }

  // Blok ke-4 harus ditolak
  TEST_ASSERT_TRUE(fsm.request_pick_block(t) == tr::GripperResult::kRejectedMaxBlocks);
  // Mustika saat membawa blok harus ditolak
  TEST_ASSERT_TRUE(fsm.request_pick_mustika(t) == tr::GripperResult::kRejectedBusy);

  // Rilis di luar zona sah harus ditolak
  ctx.in_allowed_release_zone = false;
  TEST_ASSERT_TRUE(fsm.request_release_block(t, ctx) ==
         tr::GripperResult::kRejectedInvalidZone);

  // Rilis 3 blok di zona sah
  ctx.in_allowed_release_zone = true;
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_TRUE(fsm.request_release_block(t, ctx) == tr::GripperResult::kOk);
    t += 350;
    fsm.tick(t, ctx);
  }
  TEST_ASSERT_TRUE(fsm.block_count() == 0);
  TEST_ASSERT_TRUE(fsm.state() == tr::GripperState::kIdle);

  // Ambil Mustika -> sukses
  TEST_ASSERT_TRUE(fsm.request_pick_mustika(t) == tr::GripperResult::kOk);
  t += 400;
  fsm.tick(t, ctx);
  TEST_ASSERT_TRUE(fsm.has_mustika());

  // Handover: chord putus di 200 ms -> batal aman, Mustika tetap dipegang
  ctx.in_transfer_area = true;
  ctx.chassis_stationary = true;
  ctx.handover_chord_held = true;
  TEST_ASSERT_TRUE(fsm.request_handover_mustika(t, ctx) == tr::GripperResult::kOk);
  t += 200;
  ctx.handover_chord_held = false;
  fsm.tick(t, ctx);
  TEST_ASSERT_TRUE(fsm.has_mustika());
  TEST_ASSERT_TRUE(fsm.state() == tr::GripperState::kHolding);

  // Handover: chord penuh 300 ms -> lepas
  ctx.handover_chord_held = true;
  TEST_ASSERT_TRUE(fsm.request_handover_mustika(t, ctx) == tr::GripperResult::kOk);
  t += 300;
  fsm.tick(t, ctx);
  TEST_ASSERT_TRUE(fsm.state() == tr::GripperState::kHandoverReleasing);
  t += 350;
  fsm.tick(t, ctx);
  TEST_ASSERT_TRUE(!fsm.has_mustika());
  TEST_ASSERT_TRUE(fsm.state() == tr::GripperState::kIdle);
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_protocol_roundtrip_and_crc);
  RUN_TEST(test_kinematics_rep103);
  RUN_TEST(test_forward_inverse_roundtrip);
  RUN_TEST(test_gripper_interlocks_and_handover);
  return UNITY_END();
}
