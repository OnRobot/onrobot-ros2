// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <map>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/buffer_core_interface.hpp>

namespace onrobot_gripper_rviz_plugins {

struct RobotTransformSnapshot {
  tf2::TimePoint time{tf2::TimePointZero};
  std::map<std::string, geometry_msgs::msg::Transform> links;
};

// A missing transform throws before a snapshot can reach the renderer. A zero
// timestamp from a static-only path must not constrain the dynamic links.
inline RobotTransformSnapshot lookupRobotSnapshot(
    const tf2::BufferCoreInterface &buffer, const std::string &fixed_frame,
    const std::vector<std::string> &links, const std::string &frame_prefix,
    tf2::TimePoint requested_time = tf2::TimePointZero) {
  auto frame = [&frame_prefix](const std::string &link) {
    return frame_prefix + link;
  };
  RobotTransformSnapshot result;
  result.time = requested_time;
  if (requested_time == tf2::TimePointZero) {
    for (const auto &link : links) {
      if (frame(link) == fixed_frame) continue;
      const auto latest = buffer.lookupTransform(fixed_frame, frame(link), tf2::TimePointZero);
      const auto stamp = tf2::TimePoint(std::chrono::seconds(latest.header.stamp.sec) +
                                       std::chrono::nanoseconds(latest.header.stamp.nanosec));
      if (stamp != tf2::TimePointZero &&
          (result.time == tf2::TimePointZero || stamp < result.time)) result.time = stamp;
    }
  }
  for (const auto &link : links) {
    result.links.emplace(link, buffer.lookupTransform(fixed_frame, frame(link), result.time).transform);
  }
  return result;
}

}  // namespace onrobot_gripper_rviz_plugins
