#pragma once

#include <onrobot_gripper_msgs/vacuum_interfaces.hpp>
#include <limits>

namespace onrobot_gripper_msgs::vgp20 {
// Logical ROS resources, independent of device protocol. Existing two-channel
// vacuum messages retain their meanings; channel 2 means C only in this API.
inline constexpr std::array<const char *, 7> commands{
    "channel",          "mode",
    "vacuum_percent",   "command_sequence",
    "recover_sequence", "command_deadline",
    "require_grip"};
enum Command { Channel, Mode, Target, Sequence, Recover, Deadline, Require };
inline constexpr std::array<const char *, 31> states{
    "vacuum_a_percent",  "vacuum_b_percent",
    "vacuum_c_percent",  "vacuum_d_percent",
    "grip_a_status",     "grip_b_status",
    "grip_c_status",     "grip_d_status",
    "release_a_status",  "release_b_status",
    "release_c_status",  "release_d_status",
    "pump_current_a",    "electronics_current_a",
    "voltage_24v_v",     "voltage_5v_v",
    "temperature_c",     "busy",
    "supply_fault",      "quick_changer_fault",
    "feedback_valid",    "response_received_steady_s",
    "connected",         "faulted",
    "sample_sequence",   "applied_sequence",
    "rejected_sequence", "recovery_sequence",
    "recovery_success",  "error_code",
    "command_owner"};
enum State {
  VacuumA,
  VacuumB,
  VacuumC,
  VacuumD,
  GripA,
  GripB,
  GripC,
  GripD,
  ReleaseA,
  ReleaseB,
  ReleaseC,
  ReleaseD,
  PumpCurrent,
  ElectronicsCurrent,
  Voltage24,
  Voltage5,
  Temperature,
  Busy,
  SupplyFault,
  QuickChangerFault,
  Valid,
  ReceivedAt,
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
using vacuum::intent_timeout_s;
using vacuum::live_deadline;
using vacuum::maximum_sequence;
using vacuum::sequence;
using vacuum::steady_seconds;
inline constexpr double feedback_timeout_s = .5;
// Hardware and controller share the host steady clock. Carry the SDK receipt
// through every manager cycle, including cycles that reuse the last sample.
inline double response_age(double received_at) {
  const double age = steady_seconds() - received_at;
  return received_at > 0 && std::isfinite(age) && age >= 0
             ? age : std::numeric_limits<double>::infinity();
}
inline bool request(double channel, double mode, double target,
                    double required) {
  return std::isfinite(channel) && channel >= 0 && channel <= 4 &&
         std::floor(channel) == channel && std::isfinite(target) &&
         std::floor(target) == target && (required == 0 || required == 1) &&
         ((mode == 1 && target == 0 && required == 0) ||
          (mode == 2 && target >= 5 && target <= 60));
}
} // namespace onrobot_gripper_msgs::vgp20
