// SPDX-FileCopyrightText: Copyright (c) 2026, OnRobot A/S
// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>

namespace onrobot_gripper_hardware {
// Derived from both CAD finger pivots, distal pins and fingertip surfaces.
// The independent mesh test checks these values against the assembled URDF.
inline double rg2ftOpenPhase() { return 1.222663089114635; }
inline constexpr double rg2ftGapOffset = -.003800100329432246;
inline constexpr double rg2ftGapRadius = .1099995685702065;
/// Fingertip opening from the CAD leader, in metres.
inline double rg2ftNativeWidth(double q) {
  return rg2ftGapOffset + rg2ftGapRadius * std::sin(rg2ftOpenPhase() - q);
}
/// Opening derivative with respect to the CAD leader, in metres/radian.
inline double rg2ftNativeJacobian(double q) {
  return -rg2ftGapRadius * std::cos(rg2ftOpenPhase() - q);
}

/// Convert reported fingertip opening to the CAD joint, bounded by its limits.
inline double rg2ftCadJointFromWidth(double width_m) {
  if (!std::isfinite(width_m)) return std::numeric_limits<double>::quiet_NaN();
  const double q = rg2ftOpenPhase() - std::asin(std::clamp(
      (width_m - rg2ftGapOffset) / rg2ftGapRadius, -1.0, 1.0));
  return std::clamp(q, 0.0, 1.1881);
}

/// Mechanism angle corresponding to the fingertip opening, in radians.
inline double rg2ftMechanismAngle(double width_m) {
  return std::asin(std::clamp((width_m + .005) / .110, -1.0, 1.0));
}

inline double rg2ftMechanismWidth(double angle_rad) {
  return -.005 + .110 * std::sin(angle_rad);
}

/// Convert RG2-FT mechanism angle to its physical CAD leader joint, in radians.
/// The leader closes with increasing angle; the mechanism opens with increasing angle.
inline double rg2ftCadJoint(double mechanism_angle_rad) {
  if (!std::isfinite(mechanism_angle_rad)) return std::numeric_limits<double>::quiet_NaN();
  return rg2ftCadJointFromWidth(rg2ftMechanismWidth(mechanism_angle_rad));
}
} // namespace onrobot_gripper_hardware
