#pragma once

#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <nav_msgs/msg/odometry.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>

#include <tr/agent_link.hpp>
#include <tr/odometry.hpp>

namespace master_hw {

// Node `swerve_base`, publish saja. Tidak ada perintah gerak dari host.
class RosBridge {
 public:
  void begin() {
    set_microros_serial_transports(Serial);
    init_odom_message();
  }

  // Panggil dari loop kendali 100 Hz
  void spin(uint32_t now_ms, bool motion_allowed, bool estop_active,
            bool joy_override, const tr::WheelOdometry& odom, bool odom_valid) {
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

    // /wheel/odom 50 Hz, hanya jika data lengkap dan jam sudah sinkron
    if (odom_valid && rmw_uros_epoch_synchronized() &&
        (now_ms - last_odom_ms_) >= 20) {
      last_odom_ms_ = now_ms;
      publish_odom(odom);
    }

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
  static constexpr int kTimeSyncTimeoutMs = 50;

  static bool ping() {
    return rmw_uros_ping_agent(kPingTimeoutMs, 1) == RMW_RET_OK;
  }

  static void set_string(rosidl_runtime_c__String& s, char* text) {
    s.data = text;
    s.size = strlen(text);
    s.capacity = s.size + 1;
  }

  void init_odom_message() {
    set_string(odom_msg_.header.frame_id, odom_frame_);
    set_string(odom_msg_.child_frame_id, base_frame_);
    odom_msg_.pose.pose.orientation.w = 1.0;
    // Kovarians sementara dan sengaja besar: kalibrasi belum ada.
    // Urutan diagonal: x, y, z, roll, pitch, yaw
    const double pose_var[6] = {0.5, 0.5, 1e6, 1e6, 1e6, 1.0};
    const double twist_var[6] = {0.1, 0.1, 1e6, 1e6, 1e6, 0.2};
    for (int i = 0; i < 6; ++i) {
      odom_msg_.pose.covariance[i * 7] = pose_var[i];
      odom_msg_.twist.covariance[i * 7] = twist_var[i];
    }
  }

  void publish_odom(const tr::WheelOdometry& odom) {
    const int64_t stamp_ms = rmw_uros_epoch_millis();
    odom_msg_.header.stamp.sec = static_cast<int32_t>(stamp_ms / 1000);
    odom_msg_.header.stamp.nanosec =
        static_cast<uint32_t>(stamp_ms % 1000) * 1000000u;
    odom_msg_.pose.pose.position.x = odom.pose().x;
    odom_msg_.pose.pose.position.y = odom.pose().y;
    odom_msg_.pose.pose.orientation.z = sinf(odom.pose().yaw * 0.5f);
    odom_msg_.pose.pose.orientation.w = cosf(odom.pose().yaw * 0.5f);
    odom_msg_.twist.twist.linear.x = odom.twist().vx;
    odom_msg_.twist.twist.linear.y = odom.twist().vy;
    odom_msg_.twist.twist.angular.z = odom.twist().wz;
    (void)rcl_publish(&odom_pub_, &odom_msg_, nullptr);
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
    odom_pub_ = rcl_get_zero_initialized_publisher();

    // Reliable karena pesan Odometry (~700 byte) melebihi MTU serial dan
    // stream best effort tidak bisa memecahnya
    rmw_qos_profile_t odom_qos = rmw_qos_profile_default;
    odom_qos.depth = 1;

    rmw_qos_profile_t joy_qos = rmw_qos_profile_default;
    joy_qos.depth = 1;
    rmw_qos_profile_t estop_qos = joy_qos;
    estop_qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;

    const auto* type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool);
    if (rclc_node_init_default(&node_, "swerve_base", "", &support_) != RCL_RET_OK ||
        rclc_publisher_init(&joy_pub_, &node_, type, "/tr/joy_override",
                            &joy_qos) != RCL_RET_OK ||
        rclc_publisher_init(&estop_pub_, &node_, type, "/tr/estop_state",
                            &estop_qos) != RCL_RET_OK ||
        rclc_publisher_init(
            &odom_pub_, &node_,
            ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/wheel/odom",
            &odom_qos) != RCL_RET_OK) {
      destroy();
      return false;
    }
    // Batasi tunggu ACK agar publish reliable tidak menahan loop
    (void)rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&joy_pub_), kPublishTimeoutMs);
    (void)rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&estop_pub_), kPublishTimeoutMs);
    (void)rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&odom_pub_), kPublishTimeoutMs);
    // Sinkron jam memblokir; aman karena create() hanya saat tidak di-arm
    (void)rmw_uros_sync_session(kTimeSyncTimeoutMs);
    return true;
  }

  void destroy() {
    if (!support_ready_) return;
    // Agent mungkin sudah hilang: jangan menunggu balasannya
    rmw_context_t* ctx = rcl_context_get_rmw_context(&support_.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(ctx, 0);
    (void)rcl_publisher_fini(&joy_pub_, &node_);
    (void)rcl_publisher_fini(&estop_pub_, &node_);
    (void)rcl_publisher_fini(&odom_pub_, &node_);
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
  rcl_publisher_t odom_pub_{};
  nav_msgs__msg__Odometry odom_msg_{};
  char odom_frame_[5] = "odom";
  char base_frame_[15] = "base_footprint";
  bool support_ready_ = false;
  uint32_t last_joy_ms_ = 0;
  uint32_t last_estop_ms_ = 0;
  uint32_t last_odom_ms_ = 0;
};

}  // namespace master_hw
