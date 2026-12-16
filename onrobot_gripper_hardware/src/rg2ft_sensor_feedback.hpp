// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <onrobot_gripper_msgs/msg/rg2_ft_state.hpp>
#include <onrobot_tool_api/parallel_gripper_session.hpp>
#include <rclcpp/time.hpp>

namespace onrobot_gripper_hardware {
// Converts an existing session snapshot. No device I/O and no inferred forces.
// Unlike the standalone collector, the motion session also tracks motion freshness.
class Rg2FtSensorFeedback {
public:
  using Clock = std::chrono::steady_clock;
  using State = onrobot_gripper_msgs::msg::Rg2FtState;
  using Health = onrobot_gripper_msgs::msg::Rg2FtSensorHealth;
  std::array<std::optional<geometry_msgs::msg::WrenchStamped>, 2> wrenches;

  State observe(const onrobot::ParallelGripperState &motion,
      const onrobot::Rg2FtFeedback &ft, Clock::time_point now,
      const rclcpp::Time &ros_now, const std::string &prefix, bool settings_pending = false) {
    State out;
    out.header.stamp = ros_now;
    out.publication_time_available = ros_now.nanoseconds() > 0;
    out.publication_sequence = ++publications_;
    out.response_sequence = motion.sample_sequence;
    out.response_available = ft.sensors.received_at != Clock::time_point{};
    out.response_age_s = out.response_available ? age(now, ft.sensors.received_at) : missing;
    out.response_recent = out.response_available && recent(out.response_age_s);
    out.connected = motion.session_state == onrobot::SessionState::Active;
    // Timeout also records an expired velocity command after its successful
    // Stop. The session keeps that diagnostic while fresh sensor reads resume.
    // Use response age for timeouts; channel age and validity are checked below.
    out.transport_fault = motion.last_error_code == onrobot::ErrorCode::Transport ||
      motion.last_error_code == onrobot::ErrorCode::NotConnected ||
      motion.last_error_code == onrobot::ErrorCode::Protocol ||
      (motion.last_error_code == onrobot::ErrorCode::Timeout && !out.response_recent);
    if (!out.connected) out.fault_reason = "Motion session is not active";
    if (settings_pending) out.fault_reason = "Force/torque settings operation in progress or unconfirmed";
    if (out.response_available && ft.sensors.received_at != response_) {
      response_ = ft.sensors.received_at;
      receipt_ = stamp(ros_now, out.response_age_s);
    }
    out.received_time = receipt_.value_or(builtin_interfaces::msg::Time{});
    out.received_time_available = receipt_.has_value();
    const bool usable = out.connected && out.response_recent && !out.transport_fault;
    const auto &left = ft.sensors.left;
    const auto &right = ft.sensors.right;
    out.left_force_torque.health = health(left.force_torque, 0, now, usable && !settings_pending);
    out.right_force_torque.health = health(right.force_torque, 1, now, usable && !settings_pending);
    out.left_proximity.health = health(left.proximity, 2, now, usable);
    out.right_proximity.health = health(right.proximity, 3, now, usable);
    out.left_force_torque.health.warning = left.force_torque.warning;
    out.right_force_torque.health.warning = right.force_torque.warning;
    out.left_force_torque.force_n = left.force_torque.force_n;
    out.left_force_torque.torque_nm = left.force_torque.torque_nm;
    out.right_force_torque.force_n = right.force_torque.force_n;
    out.right_force_torque.torque_nm = right.force_torque.torque_nm;
    if (!out.response_available) {
      out.left_force_torque.force_n.fill(missing); out.left_force_torque.torque_nm.fill(missing);
      out.right_force_torque.force_n.fill(missing); out.right_force_torque.torque_nm.fill(missing);
    }
    out.left_proximity.distance_m = out.response_available ? left.proximity.distance_mm / 1000.0 : missing;
    out.right_proximity.distance_m = out.response_available ? right.proximity.distance_mm / 1000.0 : missing;
    out.native_width_m = out.response_available ? ft.sensors.native_width_mm / 1000.0 : missing;
    out.busy = ft.sensors.busy;
    out.grip_detected = ft.sensors.grip_detected;
    out.mechanics_usable = out.connected && motion.task_aperture_valid;
    out.freshness_timeout_ms = 100;
    out.response_stale_timeout_ms = 100;
    wrench(0, left.force_torque, out.left_force_torque.health, ros_now, now,
      prefix + "left_ft_sensor_link");
    wrench(1, right.force_torque, out.right_force_torque.health, ros_now, now,
      prefix + "right_ft_sensor_link");
    return out;
  }
private:
  static constexpr double missing = std::numeric_limits<double>::quiet_NaN();
  static double age(Clock::time_point now, Clock::time_point at) {
    return std::chrono::duration<double>(now - at).count();
  }
  static bool recent(double seconds) {return seconds >= 0 && seconds < 0.1;}
  static std::optional<builtin_interfaces::msg::Time> stamp(const rclcpp::Time &now, double seconds) {
    if (!std::isfinite(seconds) || seconds < 0 || now.seconds() <= seconds) return {};
    return now - rclcpp::Duration::from_seconds(seconds);
  }
  template<class Reading>
  Health health(const Reading &r, size_t channel, Clock::time_point now, bool usable) {
    Health out;
    out.observed = response_ != Clock::time_point{};
    out.status = r.status; out.valid = r.valid; out.timed_out = r.timed_out;
    out.source_token = r.source_token;
    using O = onrobot::Rg2FtTokenObservation;
    switch (r.freshness.observation) {
      case O::Initial: out.token_observation = Health::INITIAL; break;
      case O::Unchanged: out.token_observation = Health::UNCHANGED; break;
      case O::Advanced: out.token_observation = Health::ADVANCED; break;
      case O::Wrapped: out.token_observation = Health::WRAPPED; break;
      case O::Discontinuity: out.token_observation = Health::DISCONTINUITY; break;
      case O::ObservationGap: out.token_observation = Health::OBSERVATION_GAP; break;
    }
    out.fresh_at_receipt = r.freshness.recent_update;
    out.last_change_age_available = r.freshness.last_change_at.has_value();
    out.accepted_update_age_available = r.freshness.last_update_at.has_value();
    out.last_change_age_s = r.freshness.last_change_at ? age(now, *r.freshness.last_change_at) : missing;
    out.accepted_update_age_s = r.freshness.last_update_at ? age(now, *r.freshness.last_update_at) : missing;
    out.usable = usable && r.usable() && recent(out.accepted_update_age_s);
    if (r.freshness.last_update_at && r.freshness.last_update_at != counted_[channel]) {
      counted_[channel] = r.freshness.last_update_at;
      ++updates_[channel];
    }
    out.observed_accepted_update_count = updates_[channel];
    return out;
  }
  void wrench(size_t channel, const onrobot::Rg2FtForceTorqueReading &r, Health &h,
      const rclcpp::Time &ros_now, Clock::time_point now, const std::string &frame) {
    wrenches[channel].reset();
    const bool finite = std::all_of(r.force_n.begin(), r.force_n.end(), [](double v) {return std::isfinite(v);}) &&
      std::all_of(r.torque_nm.begin(), r.torque_nm.end(), [](double v) {return std::isfinite(v);});
    h.usable = h.usable && finite;
    if (!h.usable || !r.freshness.last_update_at || r.freshness.last_update_at == consumed_[channel]) return;
    consumed_[channel] = r.freshness.last_update_at;
    // A retained value from an unchanged response is not necessarily the value
    // of the accepted update. Only publish a snapshot that itself advanced.
    using O = onrobot::Rg2FtTokenObservation;
    if (r.freshness.observation != O::Advanced && r.freshness.observation != O::Wrapped) return;
    const auto time = stamp(ros_now, age(now, *r.freshness.last_update_at));
    if (!time) return;
    geometry_msgs::msg::WrenchStamped out;
    out.header.stamp = *time; out.header.frame_id = frame;
    out.wrench.force.x = r.force_n[0]; out.wrench.force.y = r.force_n[1]; out.wrench.force.z = r.force_n[2];
    out.wrench.torque.x = r.torque_nm[0]; out.wrench.torque.y = r.torque_nm[1]; out.wrench.torque.z = r.torque_nm[2];
    wrenches[channel] = out;
  }
  Clock::time_point response_{};
  std::optional<builtin_interfaces::msg::Time> receipt_;
  std::array<std::optional<Clock::time_point>, 4> counted_;
  std::array<std::optional<Clock::time_point>, 2> consumed_;
  std::array<uint64_t, 4> updates_{};
  uint64_t publications_{0};
};
}  // namespace onrobot_gripper_hardware
