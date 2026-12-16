#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace onrobot_gripper_msgs::vacuum {
// Logical ros2_control GPIO interfaces, independent of the device protocol.
inline constexpr std::array<const char *, 6> commands{
    "channel",          "mode",
    "vacuum_percent",   "command_sequence",
    "recover_sequence", "command_deadline"};
enum Command { Channel, Mode, Target, Sequence, Recover, Deadline };
inline constexpr std::array<const char *, 18> states{
    "vacuum_a_percent", "vacuum_b_percent",  "current_24v_a",
    "voltage_24v_v",    "voltage_5v_v",      "temperature_c",
    "pump_speed_rpm",   "feedback_valid",    "response_age",
    "connected",        "faulted",           "sample_sequence",
    "applied_sequence", "rejected_sequence", "recovery_sequence",
    "recovery_success", "error_code",        "command_owner"};
enum State {
  VacuumA,
  VacuumB,
  Current,
  Voltage24,
  Voltage5,
  Temperature,
  PumpSpeed,
  Valid,
  Age,
  Connected,
  Faulted,
  Sample,
  Applied,
  Rejected,
  Recovery,
  RecoverySuccess,
  Error,
  Owner
};
inline constexpr uint64_t maximum_sequence = (uint64_t{1} << 53) - 1;
inline constexpr double intent_timeout_s = .5;
inline double steady_seconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
inline bool live_deadline(double value) {
  const auto now = steady_seconds();
  return std::isfinite(value) && value > now &&
         value <= now + intent_timeout_s + .001;
}
inline bool sequence(double value) {
  return std::isfinite(value) && value >= 0 && value <= maximum_sequence &&
         std::floor(value) == value;
}
inline bool request(double channel, double mode, double target) {
  return std::isfinite(channel) && channel >= 0 && channel <= 2 &&
         std::floor(channel) == channel && std::isfinite(mode) && mode >= 0 &&
         mode <= 2 && std::floor(mode) == mode && std::isfinite(target) &&
         target >= 0 && target <= 80 && std::floor(target) == target &&
         (mode == 1 || target == 0);
}
} // namespace onrobot_gripper_msgs::vacuum
