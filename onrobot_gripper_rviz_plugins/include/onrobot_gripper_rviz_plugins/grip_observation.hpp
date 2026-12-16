#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <onrobot_gripper_msgs/msg/gripper_state.hpp>
#include <rclcpp/message_info.hpp>

namespace onrobot_gripper_rviz_plugins::detail {

// The caller holds its panel's state mutex. A repeated ROS publication is
// not a new device sample, even if it arrives with a younger reported age.
struct GripObservation {
  static constexpr std::int64_t timeout_ns = 500000000;
  bool valid{false};
  std::int64_t observed_ns{0};

  bool observe(const onrobot_gripper_msgs::msg::GripperState &s,
               const rclcpp::MessageInfo &info, std::int64_t now) {
    using State = onrobot_gripper_msgs::msg::GripperState;
    const auto &gid = info.get_rmw_message_info().publisher_gid.data;
    if (!std::equal(publisher_.begin(), publisher_.end(), gid)) {
      std::copy_n(gid, publisher_.size(), publisher_.begin());
      sequence_ = 0;
      valid = false;
    }
    const std::int64_t age = static_cast<std::int64_t>(s.sample_age.sec) * 1000000000LL +
                             s.sample_age.nanosec;
    const bool usable = s.sample_sequence != 0 && s.task_aperture_valid &&
        std::isfinite(s.task_aperture) && s.sample_age.sec >= 0 &&
        s.sample_age.nanosec < 1000000000u && age <= timeout_ns &&
        (s.connection_state == State::CONNECTION_IDLE ||
         s.connection_state == State::CONNECTION_ACTIVE) &&
        s.fault_source == State::FAULT_SOURCE_NONE && s.fault_code == 0;
    if (s.sample_sequence <= sequence_) {
      if (!usable) {
        valid = false;
      } else if (s.sample_sequence == sequence_) {
        observed_ns = std::min(observed_ns, now - age);
      }
      return false;
    }
    sequence_ = s.sample_sequence;
    detected_ = s.grip_detected;
    observed_ns = now - age;
    valid = usable;
    return true;
  }

  bool fresh(std::int64_t now) const {
    return valid && observed_ns > 0 && now >= observed_ns &&
           now - observed_ns <= timeout_ns;
  }
  bool detected(std::uint64_t sequence, std::int64_t now) const {
    return sequence == sequence_ && fresh(now) && detected_;
  }
  const char *text(std::int64_t now) const {
    return fresh(now) ? (detected_ ? "Yes" : "No") : "Unknown";
  }

private:
  std::array<std::uint8_t, RMW_GID_STORAGE_SIZE> publisher_{};
  std::uint64_t sequence_{0};
  bool detected_{false};
};

} // namespace onrobot_gripper_rviz_plugins::detail
