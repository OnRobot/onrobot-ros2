// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <cmath>
#include <cstdint>

namespace onrobot_gripper_msgs::rg {
struct StopLimits {
  double speed_rad_s;
  double angle_span_rad;
};

// At rest the finite tacho period can still report 8 mrad/s (RG2) or
// 3 mrad/s (RG6). Speed alone never establishes standstill.
inline constexpr StopLimits rg2{0.0080001, 0.0020001};
inline constexpr StopLimits rg6{0.0030001, 0.0020001};
inline constexpr StopLimits rg2ft{0.010, 0.0010001};
// Full peak-to-peak span of adjacent readings, not an allowance per sample.
// The small numeric margin also covers float-to-double conversion.
inline constexpr double stop_width_span_m = 0.00020001;

class StandstillWindow {
public:
  explicit StandstillWindow(StopLimits limits) : limits_(limits) {}

  double speedLimit() const { return limits_.speed_rad_s; }
  void reset() { samples_ = 0; }

  // Keep the entire receipt tied to one envelope. Two successive one-step
  // changes in the same direction must not walk its reference along.
  bool retain(double width, double angle) {
    if (!samples_ || !widths_.fits(width, stop_width_span_m) ||
        !angles_.fits(angle, limits_.angle_span_rad))
      return false;
    widths_.add(width);
    angles_.add(angle);
    return true;
  }

  // Call only for distinct, healthy acquisitions made after the Stop ack.
  bool observe(int64_t acquired_ns, double width, double angle) {
    if (!std::isfinite(width) || !std::isfinite(angle)) {
      reset();
      return false;
    }
    const bool widened = !widths_.known(width) || !angles_.known(angle);
    if (acquired_ns <= last_ns_ || acquired_ns - last_ns_ > 500000000 ||
        !retain(width, angle)) {
      widths_.reset(width);
      angles_.reset(angle);
      first_ns_ = acquired_ns;
      samples_ = 0;
    } else if (widened) {
      // Start timing again at a new extreme. Alternation between known levels
      // can settle; even slow one-way drift does not build stationary time.
      first_ns_ = acquired_ns;
      samples_ = 0;
    }
    last_ns_ = acquired_ns;
    if (samples_ < 4) ++samples_;
    return samples_ >= 4 && acquired_ns - first_ns_ >= 250000000;
  }

private:
  StopLimits limits_;
  // Two repeatable levels are different from three successive positions
  // moving through the same interval. Never shift a learned level.
  struct Levels {
    double first{0}, second{0};
    bool known(double v) const {
      return std::abs(v - first) <= 1e-8 || std::abs(v - second) <= 1e-8;
    }
    bool fits(double v, double span) const {
      return known(v) || (first == second && std::abs(v - first) <= span);
    }
    void reset(double v) { first = second = v; }
    void add(double v) { if (!known(v)) second = v; }
  };
  int64_t first_ns_{0}, last_ns_{0};
  Levels widths_, angles_;
  unsigned samples_{0};
};
} // namespace onrobot_gripper_msgs::rg
