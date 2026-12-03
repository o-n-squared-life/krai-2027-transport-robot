#include <tr/agent_link.hpp>
#include <unity.h>

namespace {

using Action = tr::AgentLink::Action;

void test_no_connect_without_port_or_while_moving() {
  tr::AgentLink link;
  TEST_ASSERT_TRUE(link.update(1000, false, false) == Action::kNone);
  TEST_ASSERT_TRUE(link.update(2000, true, true) == Action::kNone);
  TEST_ASSERT_TRUE(link.update(3000, true, false) == Action::kConnect);
}

void test_failed_connect_is_rate_limited() {
  tr::AgentLink link;
  TEST_ASSERT_TRUE(link.update(1000, true, false) == Action::kConnect);
  link.on_connect_result(false);
  TEST_ASSERT_TRUE(link.update(1100, true, false) == Action::kNone);
  TEST_ASSERT_TRUE(link.update(1500, true, false) == Action::kConnect);
}

void test_disconnect_and_reconnect_waits_for_stop() {
  tr::AgentLink link;
  link.update(1000, true, false);
  link.on_connect_result(true);
  TEST_ASSERT_TRUE(link.update(2000, true, true) == Action::kCheck);
  TEST_ASSERT_TRUE(link.update(2010, false, true) == Action::kDisconnect);
  TEST_ASSERT_FALSE(link.connected());
  TEST_ASSERT_TRUE(link.update(5000, true, true) == Action::kNone);
  TEST_ASSERT_TRUE(link.update(5010, true, false) == Action::kConnect);
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_no_connect_without_port_or_while_moving);
  RUN_TEST(test_failed_connect_is_rate_limited);
  RUN_TEST(test_disconnect_and_reconnect_waits_for_stop);
  return UNITY_END();
}
