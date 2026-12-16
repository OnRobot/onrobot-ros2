#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace onrobot_gripper_hardware {

/// Contact-span observation for a declared linear 2FG assembly in simulation.
/// Consumes a resolver-derived outer-minus-inner span difference. No default
/// fingertip geometry and no claim of device-compensated or measured force
/// data.
class DeclarativeContactSpans {
public:
  void configure(const hardware_interface::HardwareInfo &info, bool two_finger,
                 double external_min, double external_max) {
    enabled_ = false;
    values_ = {0, nan(), 0, 0, nan(), nan()};
    const auto found = info.hardware_parameters.find("internal_span_offset_m");
    if (found == info.hardware_parameters.end())
      return;
    size_t consumed = 0;
    offset_ = std::stod(found->second, &consumed);
    if (!two_finger || consumed != found->second.size() ||
        !std::isfinite(offset_) || offset_ <= 0 ||
        !std::isfinite(external_min) || !std::isfinite(external_max) ||
        external_min < 0 || external_min >= external_max ||
        !std::isfinite(external_max + offset_))
      throw std::invalid_argument("internal_span_offset_m requires a finite "
                                  "positive 2FG contact mapping");
    minimum_ = external_min + offset_;
    maximum_ = external_max + offset_;
    enabled_ = true;
    values_[0] = 2.0; // ContactSpans::SOURCE_DECLARATIVE.
  }

  void exportDeclared(const hardware_interface::ComponentInfo &joint,
                      std::vector<hardware_interface::StateInterface> &result) {
    for (size_t i = 0; i < names.size(); ++i)
      if (std::any_of(joint.state_interfaces.begin(),
                      joint.state_interfaces.end(), [&](const auto &interface) {
                        return interface.name == names[i];
                      }))
        result.emplace_back(joint.name, names[i], &values_[i]);
  }

  void update(double external_span, bool healthy) noexcept {
    const double internal_span = external_span + offset_;
    const bool valid = enabled_ && healthy && std::isfinite(external_span) &&
                       std::isfinite(internal_span);
    values_[1] = valid ? internal_span : nan();
    values_[2] = valid ? 1.0 : 0.0;
    values_[3] = enabled_ && healthy ? 1.0 : 0.0;
    values_[4] = enabled_ && healthy ? minimum_ : nan();
    values_[5] = enabled_ && healthy ? maximum_ : nan();
  }

  bool enabled() const noexcept { return enabled_; }
  bool valid() const noexcept { return values_[2] == 1 && values_[3] == 1; }
  double span() const noexcept { return values_[1]; }
  double minimum() const noexcept { return values_[4]; }
  double maximum() const noexcept { return values_[5]; }

private:
  static double nan() noexcept {
    return std::numeric_limits<double>::quiet_NaN();
  }
  inline static constexpr std::array<const char *, 6> names{
      "contact_span_source",   "internal_span",
      "internal_span_valid",   "internal_limits_valid",
      "minimum_internal_span", "maximum_internal_span"};
  std::array<double, 6> values_{0, nan(), 0, 0, nan(), nan()};
  double offset_{0}, minimum_{0}, maximum_{0};
  bool enabled_{false};
};
} // namespace onrobot_gripper_hardware
