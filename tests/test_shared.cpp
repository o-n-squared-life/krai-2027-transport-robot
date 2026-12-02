#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <tr/gripper_fsm.hpp>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>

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
  tr::ModuleCommand tx_cmd{1.25f, -0.85f, tr::kCmdEnable};
  uint8_t wire[64]{};
  const size_t n = tr::encode_frame(tr::MsgType::kModuleCommand, 7, &tx_cmd,
                                    sizeof(tx_cmd), wire, sizeof(wire));
  assert(n > 0);

  // 1. Decode frame normal (dengan noise sebelumnya)
  tr::StreamParser parser;
  tr::StreamParser::Frame rx{};
  assert(!parser.feed(0x55, rx));  // noise byte diabaikan
  bool got_frame = false;
  for (size_t i = 0; i < n; ++i) {
    if (parser.feed(wire[i], rx)) got_frame = true;
  }
  assert(got_frame);
  assert(rx.type == tr::MsgType::kModuleCommand);
  assert(rx.seq == 7);
  assert(rx.length == sizeof(tr::ModuleCommand));

  tr::ModuleCommand rx_cmd{};
  std::memcpy(&rx_cmd, rx.payload, sizeof(rx_cmd));
  assert(approx(rx_cmd.steer_rad, 1.25f));
  assert(approx(rx_cmd.drive_mps, -0.85f));
  assert(rx_cmd.flags == tr::kCmdEnable);

  // 2. Uji frame korup (flip 1 bit) -> harus ditolak CRC
  wire[5] ^= 0x01;
  bool got_corrupt = false;
  for (size_t i = 0; i < n; ++i) {
    if (parser.feed(wire[i], rx)) got_corrupt = true;
  }
  assert(!got_corrupt);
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
    assert(approx(out[i].speed_mps, 1.0f));
    assert(approx(out[i].steer_rad, 0.0f));
  }

  // Rotasi murni (+wz = 2 rad/s) -> kecepatan tangensial = wz * r = 0.5 m/s
  kin.inverse({0.0f, 0.0f, 2.0f}, zero_steer, out, 3.0f);
  for (int i = 0; i < 3; ++i) {
    assert(approx(std::fabs(out[i].speed_mps), 0.5f));
  }
}

void test_gripper_interlocks_and_handover() {
  FakeActuator act;
  FakeLift lift;
  tr::GripperFsm fsm(act, lift);
  tr::GripperContext ctx{};

  // Ambil 3 blok -> sukses
  uint32_t t = 0;
  for (int i = 0; i < 3; ++i) {
    assert(fsm.request_pick_block(t) == tr::GripperResult::kOk);
    t += 400;
    fsm.tick(t, ctx);
    assert(fsm.block_count() == static_cast<uint8_t>(i + 1));
  }

  // Blok ke-4 harus ditolak
  assert(fsm.request_pick_block(t) == tr::GripperResult::kRejectedMaxBlocks);
  // Mustika saat membawa blok harus ditolak
  assert(fsm.request_pick_mustika(t) == tr::GripperResult::kRejectedBusy);

  // Rilis di luar zona sah harus ditolak
  ctx.in_allowed_release_zone = false;
  assert(fsm.request_release_block(t, ctx) ==
         tr::GripperResult::kRejectedInvalidZone);

  // Rilis 3 blok di zona sah
  ctx.in_allowed_release_zone = true;
  for (int i = 0; i < 3; ++i) {
    assert(fsm.request_release_block(t, ctx) == tr::GripperResult::kOk);
    t += 350;
    fsm.tick(t, ctx);
  }
  assert(fsm.block_count() == 0);
  assert(fsm.state() == tr::GripperState::kIdle);

  // Ambil Mustika -> sukses
  assert(fsm.request_pick_mustika(t) == tr::GripperResult::kOk);
  t += 400;
  fsm.tick(t, ctx);
  assert(fsm.has_mustika());

  // Handover: chord putus di 200 ms -> batal aman, Mustika tetap dipegang
  ctx.in_transfer_area = true;
  ctx.chassis_stationary = true;
  ctx.handover_chord_held = true;
  assert(fsm.request_handover_mustika(t, ctx) == tr::GripperResult::kOk);
  t += 200;
  ctx.handover_chord_held = false;
  fsm.tick(t, ctx);
  assert(fsm.has_mustika());
  assert(fsm.state() == tr::GripperState::kHolding);

  // Handover: chord penuh 300 ms -> lepas
  ctx.handover_chord_held = true;
  assert(fsm.request_handover_mustika(t, ctx) == tr::GripperResult::kOk);
  t += 300;
  fsm.tick(t, ctx);
  assert(fsm.state() == tr::GripperState::kHandoverReleasing);
  t += 350;
  fsm.tick(t, ctx);
  assert(!fsm.has_mustika());
  assert(fsm.state() == tr::GripperState::kIdle);
}

}  // namespace

int main() {
  test_protocol_roundtrip_and_crc();
  test_kinematics_rep103();
  test_gripper_interlocks_and_handover();
  std::printf("ALL SHARED TESTS PASSED\n");
  return 0;
}