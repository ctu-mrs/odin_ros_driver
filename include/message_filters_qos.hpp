#pragma once

#include <rclcpp/qos.hpp>
#include <rclcpp/version.h>

// message_filters subscribe() takes rclcpp::QoS since ROS 2 Kilted (rclcpp 29), rmw_qos_profile_t before; both are
// the default profile (keep last 10, reliable, volatile)
inline auto message_filters_default_qos() {
#if RCLCPP_VERSION_MAJOR >= 29
  return rclcpp::QoS(10);
#else
  return rmw_qos_profile_default;
#endif
}
