#pragma once

#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>

#include <tr/agent_link.hpp>

namespace master_hw {

// Node `swerve_base`, publish saja. Tidak ada perintah gerak dari host.
class RosBridge {
 public:
  void begin() { set_microros_serial_transports(Serial); }

  // Panggil dari loop kendali 100 Hz
  void spin(uint32_t now_ms, bool motion_allowed, bool estop_active,
            bool joy_override) {
    const bool port_open = Serial.dtr();
    switch (link_.update(now_ms, port_open, motion_allowed)) {
      case tr::AgentLink::Action::kConnect:
        link_.on_connect_result(ping() && create());
        break;
      case tr::AgentLink::Action::kCheck:
        if (!ping()) {
          link_.on_check_failed();
          destroy();
        }
        break;
      case tr::AgentLink::Action::kDisconnect:
        destroy();
        break;
      case tr::AgentLink::Action::kNone:
        break;
    }
    if (!link_.connected()) return;

    // /tr/joy_override 50 Hz, /tr/estop_state 20 Hz (ICD 3.2)
    if ((now_ms - last_joy_ms_) >= 20) {
      last_joy_ms_ = now_ms;
      std_msgs__msg__Bool msg{};
      msg.data = joy_override;
      (void)rcl_publish(&joy_pub_, &msg, nullptr);
    }
    if ((now_ms - last_estop_ms_) >= 50) {
      last_estop_ms_ = now_ms;
      std_msgs__msg__Bool msg{};
      msg.data = estop_active;
      (void)rcl_publish(&estop_pub_, &msg, nullptr);
    }
  }

 private:
  static constexpr int kPingTimeoutMs = 5;
  static constexpr int kPublishTimeoutMs = 5;

  static bool ping() {
    return rmw_uros_ping_agent(kPingTimeoutMs, 1) == RMW_RET_OK;
  }

  bool create() {
    allocator_ = rcl_get_default_allocator();
    if (rclc_support_init(&support_, 0, nullptr, &allocator_) != RCL_RET_OK) {
      return false;
    }
    support_ready_ = true;
    node_ = rcl_get_zero_initialized_node();
    joy_pub_ = rcl_get_zero_initialized_publisher();
    estop_pub_ = rcl_get_zero_initialized_publisher();

    rmw_qos_profile_t joy_qos = rmw_qos_profile_default;
    joy_qos.depth = 1;
    rmw_qos_profile_t estop_qos = joy_qos;
    estop_qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;

    const auto* type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool);
    if (rclc_node_init_default(&node_, "swerve_base", "", &support_) != RCL_RET_OK ||
        rclc_publisher_init(&joy_pub_, &node_, type, "/tr/joy_override",
                            &joy_qos) != RCL_RET_OK ||
        rclc_publisher_init(&estop_pub_, &node_, type, "/tr/estop_state",
                            &estop_qos) != RCL_RET_OK) {
      destroy();
      return false;
    }
    // Batasi tunggu ACK agar publish reliable tidak menahan loop
    (void)rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&joy_pub_), kPublishTimeoutMs);
    (void)rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&estop_pub_), kPublishTimeoutMs);
    return true;
  }

  void destroy() {
    if (!support_ready_) return;
    // Agent mungkin sudah hilang: jangan menunggu balasannya
    rmw_context_t* ctx = rcl_context_get_rmw_context(&support_.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    (void)rcl_publisher_fini(&joy_pub_, &node_);
    (void)rcl_publisher_fini(&estop_pub_, &node_);
    (void)rcl_node_fini(&node_);
    (void)rclc_support_fini(&support_);
    support_ready_ = false;
  }

  tr::AgentLink link_;
  rcl_allocator_t allocator_{};
  rclc_support_t support_{};
  rcl_node_t node_{};
  rcl_publisher_t joy_pub_{};
  rcl_publisher_t estop_pub_{};
  bool support_ready_ = false;
  uint32_t last_joy_ms_ = 0;
  uint32_t last_estop_ms_ = 0;
};

}  // namespace master_hw
