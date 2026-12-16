#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>

namespace onrobot_gripper_hardware {

/// Optional, event-bound conventional internal-span payload. The normal
/// position interface always remains external aperture. Shared position,
/// effort, Stop and sequence claims serialize both action directions.
class InternalGripCommand {
public:
  void configure(const hardware_interface::ComponentInfo &joint, bool supported) {
    const auto has = [&](const char *name) {
      return std::any_of(joint.command_interfaces.begin(), joint.command_interfaces.end(),
                         [&](const auto &item) { return item.name == name; });
    };
    enabled_ = has("internal_span");
    if (enabled_ != has("conventional_grip_direction") || (enabled_ && !supported))
      throw std::invalid_argument("internal grip requires both command interfaces and a 2FG contact map");
    reset();
  }

  void reset() noexcept {
    direction_command_ = 0;
    span_command_ = std::numeric_limits<double>::quiet_NaN();
    internal_ = false;
  }

  void exportInterfaces(const std::string &joint,
                        std::vector<hardware_interface::CommandInterface> &result) {
    if (!enabled_) return;
    result.emplace_back(joint, "internal_span", &span_command_);
    result.emplace_back(joint, "conventional_grip_direction", &direction_command_);
  }

  /// Call only for a fresh conventional event under the backend admission lock.
  /// All observations must be from the same current sample. The SDK still
  /// receives the internal span, not this equivalent external coordinate.
  bool prepare(double &external_command, double external, double internal,
               bool valid, double minimum, double maximum,
               double external_minimum, double external_maximum) noexcept {
    if (!enabled_ || direction_command_ == 0) {
      internal_ = false;
      return true;
    }
    if (direction_command_ != 1 || !valid || !std::isfinite(external) ||
        !std::isfinite(internal) || !std::isfinite(minimum) ||
        !std::isfinite(maximum) || minimum < 0 || minimum >= maximum ||
        !std::isfinite(span_command_) || span_command_ < minimum || span_command_ > maximum)
      return false;
    const double equivalent = span_command_ - (internal - external);
    if (!std::isfinite(equivalent) || !std::isfinite(external_minimum) ||
        !std::isfinite(external_maximum) || external_minimum >= external_maximum ||
        equivalent < external_minimum - 1e-12 || equivalent > external_maximum + 1e-12)
      return false;
    external_command = std::clamp(equivalent, external_minimum, external_maximum);
    target_ = span_command_;
    internal_ = true;
    return true;
  }

  bool internal() const noexcept { return internal_; }
  double target() const noexcept { return target_; }

private:
  bool enabled_{false}, internal_{false};
  double direction_command_{0}, span_command_{0}, target_{0};
};
} // namespace onrobot_gripper_hardware
