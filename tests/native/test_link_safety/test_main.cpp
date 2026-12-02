
#include <tr/link_safety.hpp>

#include <unity.h>

namespace {

using State = tr::DriveArming::State;

// Simulasi 100 Hz: satu master + satu modul memakai logika produksi
struct Rig {
  tr::DriveArming arming;
  uint32_t now = 0;
  uint32_t last_cmd = 0;
  bool has_cmd = false;
  bool homed = true;
  uint8_t fault = tr::kFaultNone;
  uint8_t flags = tr::kCmdNone;
  bool link_up = true;      // master -> modul
  bool feedback_up = true;  // modul -> master
  bool estop = false;
  bool neutral = true;
  bool require_modules = true;
  uint8_t seen_fault = tr::kFaultUnhomed;
  uint32_t last_fb = 0;
  bool has_fb = false;
  bool output = false;

  void step(bool rearm = false) {
    now += 10;
    const bool fb_fresh = has_fb && (now - last_fb) <= tr::kWatchdogTimeoutMs;
    const bool ok =
        !require_modules || (fb_fresh && seen_fault == tr::kFaultNone);
    arming.update(now, {estop, ok, neutral, rearm});

    uint8_t tx = tr::kCmdNone;
    if (arming.motion_allowed()) tx = tr::kCmdEnable;
    else if (arming.send_clear_fault()) tx = tr::kCmdClearFault;

    if (link_up) {
      has_cmd = true;
      last_cmd = now;
      flags = tx;
      if (tx & tr::kCmdClearFault) fault = tr::fault_after_clear(homed);
    }
    const bool stale = !has_cmd || (now - last_cmd) > tr::kWatchdogTimeoutMs;
    fault = tr::fault_after_watchdog(fault, stale, homed);
    output = tr::module_outputs_enabled(stale, homed, fault, flags);

    if (feedback_up) {
      has_fb = true;
      last_fb = now;
      seen_fault = fault;
    }
  }

  void run(int n) {
    for (int i = 0; i < n; ++i) step();
  }

  void arm() {
    step(true);
    run(10);
  }
};

void test_gate_closes_on_stale_link() {
  TEST_ASSERT_TRUE(tr::module_outputs_enabled(false, true, tr::kFaultNone, tr::kCmdEnable));
  TEST_ASSERT_TRUE(!tr::module_outputs_enabled(true, true, tr::kFaultNone, tr::kCmdEnable));
  TEST_ASSERT_TRUE(!tr::module_outputs_enabled(false, true, tr::kFaultWatchdog, tr::kCmdEnable));
  TEST_ASSERT_TRUE(!tr::module_outputs_enabled(false, false, tr::kFaultNone, tr::kCmdEnable));
  TEST_ASSERT_TRUE(!tr::module_outputs_enabled(false, true, tr::kFaultNone, tr::kCmdNone));
}

void test_boot_needs_rearm() {
  Rig r;
  r.run(20);
  TEST_ASSERT_TRUE(!r.output);
  r.arm();
  TEST_ASSERT_TRUE(r.arming.state() == State::kArmed && r.output);
}

void test_link_loss_then_rearm_recovers() {
  Rig r;
  r.arm();
  r.link_up = false;
  r.run(30);
  TEST_ASSERT_TRUE(!r.output);
  TEST_ASSERT_TRUE(!r.arming.motion_allowed());
  r.link_up = true;
  r.run(50);
  TEST_ASSERT_TRUE(!r.output);  // tidak jalan sendiri
  r.arm();            // tanpa E-Stop: dulu macet di sini
  TEST_ASSERT_TRUE(r.output && r.fault == tr::kFaultNone);
}

void test_lost_fault_report_still_inhibits() {
  Rig r;
  r.arm();
  r.link_up = false;
  r.feedback_up = false;
  r.run(14);  // lebih dari watchdog
  r.link_up = true;
  r.step();
  TEST_ASSERT_TRUE(!r.output);  // modul menolak Enable selama fault ter-latch
}

void test_feedback_loss_requires_rearm() {
  Rig r;
  r.arm();
  r.feedback_up = false;
  r.run(20);
  TEST_ASSERT_TRUE(!r.arming.motion_allowed());
  r.feedback_up = true;
  r.run(20);
  TEST_ASSERT_TRUE(!r.arming.motion_allowed() && !r.output);
}

void test_rearm_refusals() {
  Rig r;
  r.neutral = false;
  r.arm();
  TEST_ASSERT_TRUE(r.arming.state() == State::kDisarmed);
  r.neutral = true;
  r.estop = true;
  r.arm();
  TEST_ASSERT_TRUE(r.arming.state() == State::kDisarmed);

  Rig unhomed;
  unhomed.homed = false;
  unhomed.fault = tr::kFaultSensor;
  unhomed.step(true);
  unhomed.run(60);
  TEST_ASSERT_TRUE(unhomed.arming.state() == State::kDisarmed && !unhomed.output);

  Rig moved;
  moved.step(true);
  moved.neutral = false;
  moved.step();
  TEST_ASSERT_TRUE(moved.arming.state() == State::kDisarmed);
}

void test_bench_mode_can_clear_fault() {
  Rig r;
  r.require_modules = false;
  r.arm();
  TEST_ASSERT_TRUE(r.output);
  r.link_up = false;
  r.run(30);
  r.link_up = true;
  r.run(5);
  TEST_ASSERT_TRUE(!r.output);
  r.arm();
  TEST_ASSERT_TRUE(r.output);
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_gate_closes_on_stale_link);
  RUN_TEST(test_boot_needs_rearm);
  RUN_TEST(test_link_loss_then_rearm_recovers);
  RUN_TEST(test_lost_fault_report_still_inhibits);
  RUN_TEST(test_feedback_loss_requires_rearm);
  RUN_TEST(test_rearm_refusals);
  RUN_TEST(test_bench_mode_can_clear_fault);
  return UNITY_END();
}
