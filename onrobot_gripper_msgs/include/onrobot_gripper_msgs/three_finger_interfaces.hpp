#pragma once

#include <array>
#include <cmath>
#include <cstdint>

namespace onrobot_gripper_msgs::three_finger {
// Host-side ros2_control interfaces. These are not device protocol fields.
enum Command { GripType, Operation, Request, Stop, CommandCount };
inline constexpr std::array<const char *, CommandCount> command_names{
    "three_finger_grip_type", "three_finger_command",
    "conventional_command_sequence", "stop_command_sequence"};
enum State {
  InternalDiameter,
  MinimumInternal,
  MaximumInternal,
  ForcePercent,
  ForceGripDetected,
  CalibrationValid,
  GripLost,
  Applied,
  StopAck,
  Rejected,
  BackendReady,
  MoveObstructed,
  GripSupported,
  // Stop request confirmed by a subsequent explicit backend recovery.
  // Zero means no such recovery, including backends without recovery support.
  RecoveredStop,
  StateCount
};
inline constexpr std::array<const char *, StateCount> state_names{
    "internal_diameter",
    "minimum_internal_diameter",
    "maximum_internal_diameter",
    "force_percent",
    "force_grip_detected",
    "calibration_valid",
    "grip_lost",
    "applied_command_sequence",
    "stop_ack_sequence",
    "rejected_command_sequence",
    "three_finger_backend_ready",
    "three_finger_move_obstructed",
    "three_finger_grip_supported",
    "three_finger_recovered_stop_sequence"};
inline bool sequence(double value) {
  return std::isfinite(value) && value >= 0 && value <= 9007199254740991.0 &&
         std::floor(value) == value;
}
} // namespace onrobot_gripper_msgs::three_finger
