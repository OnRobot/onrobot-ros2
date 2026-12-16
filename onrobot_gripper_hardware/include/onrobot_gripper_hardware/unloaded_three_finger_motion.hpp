#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <onrobot_gripper_description/three_finger_geometry.hpp>

namespace onrobot_gripper_hardware {

using onrobot_gripper_description::ThreeFingerModel;
using onrobot_gripper_description::ThreeFingerGeometry;

// Approximate unloaded 3FG MOVE motion, in native finger radians.
// MOVE has no adjustable speed or force-dependent cruise rate.
class UnloadedThreeFingerMotion {
public:
  explicit UnloadedThreeFingerMotion(
      ThreeFingerModel model = ThreeFingerModel::ThreeFG25)
      : delay_(model == ThreeFingerModel::ThreeFG15 ? .090 : .120),
        cruise_(model == ThreeFingerModel::ThreeFG15 ? 1.48 : 1.12),
        acceleration_(model == ThreeFingerModel::ThreeFG15 ? 20.0 : 6.0),
        braking_(model == ThreeFingerModel::ThreeFG15 ? 30.0 : 20.0) {}
  void stop() {
    velocity_ = age_ = 0;
    initialized_ = false;
  }
  double position(double current, double target, double period) {
    if (!std::isfinite(current) || !std::isfinite(target) ||
        !std::isfinite(period) || period <= 0 || period > 1) {
      stop();
      return current;
    }
    if (!initialized_ || target != target_) {
      if (!initialized_ ||
          (std::abs(current - target_) < 1e-6 && std::abs(velocity_) < 1e-9))
        age_ = 0;
      target_ = target;
      initialized_ = true;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(period / .001)));
    const double dt = period / steps;
    for (int i = 0; i < steps; ++i) {
      if (age_ < delay_ && std::abs(velocity_) < 1e-9) {
        age_ += dt;
        continue;
      }
      const double error = target - current;
      if (std::abs(error) < 1e-6) {
        velocity_ = 0;
        return target;
      }
      const double desired = std::copysign(
          std::min(cruise_, std::sqrt(2 * braking_ * std::abs(error))), error);
      const double acceleration =
          desired * velocity_ < 0 || std::abs(desired) < std::abs(velocity_)
              ? braking_
              : acceleration_;
      const double next =
          velocity_ + std::clamp(desired - velocity_, -acceleration * dt,
                                 acceleration * dt);
      const double step = (velocity_ + next) * .5 * dt;
      if (step * error > 0 && std::abs(step) >= std::abs(error)) {
        current = target;
        velocity_ = 0;
      } else {
        current += step;
        velocity_ = next;
      }
      age_ += dt;
    }
    return current;
  }

private:
  double delay_, cruise_, acceleration_, braking_;
  bool initialized_{false};
  double velocity_{0}, age_{0}, target_{0};
};
} // namespace onrobot_gripper_hardware
