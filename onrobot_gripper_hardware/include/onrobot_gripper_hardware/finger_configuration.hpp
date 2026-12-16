#pragma once

#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <hardware_interface/hardware_info.hpp>
#include <onrobot_tool_api/parallel_gripper_session.hpp>
#include <rclcpp/rclcpp.hpp>

namespace onrobot_gripper_hardware {
/// Convert the resolver's SI settings once, outside the control loop.
inline std::optional<onrobot::FingerConfigurationRequest> fingerConfigurationRequest(
    const hardware_interface::HardwareInfo &info)
{
  const auto &params = info.hardware_parameters;
  const auto policy = params.find("configuration_mismatch_policy");
  if (policy == params.end()) {
    for (const auto &item : params)
      if (item.first.rfind("requested_finger", 0) == 0)
        throw std::invalid_argument("finger settings require configuration_mismatch_policy");
    return std::nullopt;
  }
  onrobot::FingerConfigurationRequest result;
  if (policy->second == "update") result.policy = onrobot::ConfigurationMismatchPolicy::Update;
  else if (policy->second == "reject") result.policy = onrobot::ConfigurationMismatchPolicy::Reject;
  else throw std::invalid_argument("configuration_mismatch_policy must be update or reject");
  const auto mm = [&](const char *key) -> std::optional<double> {
    const auto item = params.find(key);
    if (item == params.end()) return std::nullopt;
    size_t used = 0;
    const double value = std::stod(item->second, &used);
    if (used != item->second.size() || !std::isfinite(value))
      throw std::invalid_argument(std::string(key) + " must be a finite number in metres");
    return value * 1000.0;
  };
  result.settings.finger_length_mm = mm("requested_finger_length_m");
  result.settings.finger_height_mm = mm("requested_finger_height_m");
  result.settings.fingertip_offset_mm = mm("requested_fingertip_offset_m");
  const auto mounting = params.find("requested_finger_mounting");
  if (mounting != params.end()) {
    if (mounting->second == "inward") result.settings.mounting = onrobot::FingerMounting::Inward;
    else if (mounting->second == "outward") result.settings.mounting = onrobot::FingerMounting::Outward;
    else throw std::invalid_argument("requested_finger_mounting must be inward or outward");
  }
  result.minimum_task_aperture_mm = mm("task_min_m");
  result.maximum_task_aperture_mm = mm("task_max_m");
  return result;
}

inline void logFingerConfigurationReport(const onrobot::FingerConfigurationReport &report,
                                        const rclcpp::Logger &logger)
{
  if (report.status == onrobot::FingerConfigurationStatus::Updated)
    RCLCPP_WARN(logger, "Updated %u mounted-finger setting(s) to match the requested assembly; readback verified",
                report.writes_acknowledged);
  else if (report.status == onrobot::FingerConfigurationStatus::Matched)
    RCLCPP_INFO(logger, "Mounted-finger settings match the requested assembly; no setting writes");
  else if (report.status == onrobot::FingerConfigurationStatus::Failed ||
           report.status == onrobot::FingerConfigurationStatus::Rejected)
    RCLCPP_ERROR(logger, "Finger configuration failed: %u writes attempted, %u acknowledged, readback %s; control remains disabled",
                 report.writes_attempted, report.writes_acknowledged,
                 report.observed_valid ? "available" : "unavailable");
  if (report.status == onrobot::FingerConfigurationStatus::Updated ||
      report.status == onrobot::FingerConfigurationStatus::Failed ||
      report.status == onrobot::FingerConfigurationStatus::Rejected) {
    const auto settings = [&](const char *label, const onrobot::FingerSettings &s, bool valid) {
      const double missing = std::numeric_limits<double>::quiet_NaN();
      RCLCPP_INFO(logger, "%s finger settings (%s): length=%.3f mm height=%.3f mm mounting=%s tip_offset=%.3f mm",
          label, valid ? "available" : "unavailable", s.finger_length_mm.value_or(missing),
          s.finger_height_mm.value_or(missing),
          s.mounting ? (*s.mounting == onrobot::FingerMounting::Outward ? "outward" : "inward") : "unspecified",
          s.fingertip_offset_mm.value_or(missing));
    };
    settings("Requested", report.requested, true);
    settings("Before", report.before, report.before_valid);
    settings("Readback", report.observed, report.observed_valid);
  }
}

/// Log once per completed connection attempt. No device I/O or blocking snapshot.
inline void logFingerConfiguration(onrobot::ParallelGripperSession &session,
                                  uint64_t &last_attempt, const rclcpp::Logger &logger)
{
  onrobot::FingerConfigurationReport report;
  if (!session.tryFingerConfiguration(report) || report.attempt == last_attempt ||
      report.status == onrobot::FingerConfigurationStatus::Checking) return;
  last_attempt = report.attempt;
  logFingerConfigurationReport(report, logger);
}
} // namespace onrobot_gripper_hardware
