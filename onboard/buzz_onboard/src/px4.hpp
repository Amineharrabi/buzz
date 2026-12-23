// Small helpers for talking to PX4 over ROS 2.
#pragma once

#include <string>

#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "buzz/pose.hpp"

namespace buzz_onboard {

// PX4 appends _v<N> to a topic when that message definition has changed.
template <typename Message>
std::string versioned(const std::string& topic) {
  return Message::MESSAGE_VERSION == 0 ? topic : topic + "_v" + std::to_string(Message::MESSAGE_VERSION);
}

inline rclcpp::QoS px4_qos() { return rclcpp::QoS(5).best_effort(); }

inline double seconds(const builtin_interfaces::msg::Time& t) { return static_cast<double>(t.sec) + static_cast<double>(t.nanosec) * 1e-9; }

inline buzz::Pose pose_enu(const px4_msgs::msg::VehicleOdometry& msg) {
  return {buzz::swap_enu_ned(buzz::Vec3{msg.position[0], msg.position[1], msg.position[2]}),
          buzz::swap_enu_ned(buzz::Quaternion{msg.q[0], msg.q[1], msg.q[2], msg.q[3]})};
}

}  // namespace buzz_onboard
