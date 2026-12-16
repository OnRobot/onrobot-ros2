#pragma once

#include <algorithm>
#include <cmath>

namespace onrobot_gripper_hardware {

// Deterministic, unloaded 2FG motion approximation. This is a kinematic model:
// it does not calculate contact, force, inertia or payload retention.
class UnloadedMotion {
public:
  void configure(bool two_fg14) { two_fg14_ = two_fg14; stop(); }
  void stop() { velocity_ = command_velocity_ = 0.0; age_ = 0.0; initialized_ = false; approach_speed_ = 0.0; }

  double position(double current, double target, double speed, double period,
                  bool conventional) {
    if (!validPeriod(period) || !std::isfinite(target) ||
        !std::isfinite(speed) || speed < 0.0) {
      stop();
      return current;
    }
    if (!initialized_ || target != target_ || conventional != conventional_) {
      // Replacing a pending target must not restart the brake-release delay.
      // Only a new motion from rest at the previous target needs that delay.
      if (!initialized_ ||
          (std::abs(current - target_) < .00005 && std::abs(velocity_) < 1e-9))
        age_ = std::abs(velocity_) < 1e-9 ? 0.0 : 1.0;
      approach_speed_ = 0.0;
      start_ = current;
      target_ = target;
      conventional_ = conventional;
      initialized_ = true;
    }
    if (speed == 0.0) {
      velocity_ = command_velocity_ = 0;
      return current;
    }
    const int steps = std::max(1, static_cast<int>(std::ceil(period / .001)));
    const double dt = period / steps;
    for (int i = 0; i < steps; ++i) {
      const double delay = conventional ? .025 : (two_fg14_ ? .050 : .055);
      // A mode change while moving must not freeze and later restore momentum.
      if (age_ < delay && std::abs(velocity_) < 1e-9) {
        age_ += dt;
        continue;
      }
      const double error = target - current;
      if (std::abs(error) < .00005) {
        velocity_ = command_velocity_ = 0;
        return target;
      }
      const double direction = std::copysign(1.0, error);
      double cruise = speed;
      if (two_fg14_ && !conventional)
        cruise *= 1.0 - .35 * std::exp(-std::max(0.0, age_ - delay) / .350);
      if (conventional) {
        const double progress = std::clamp(
            std::abs(current - start_) / std::max(.0001, std::abs(target - start_)), 0.0, 1.0);
        const double taper = two_fg14_ ? 0.0 : std::clamp((.10 - speed) * 5.0, 0.0, .30);
        cruise *= 1.0 - taper * progress;
        if (two_fg14_) {
          cruise *= 1.0 - .10 * std::clamp((.035 - speed) / .020, 0.0, 1.0);
          // Short moves reach the approach phase before startup finishes.
          // Keep that lower cruise speed instead of accelerating again.
          if (age_ < .100 && std::abs(error) < .010 && approach_speed_ == 0.0)
            approach_speed_ = .065;
          if (approach_speed_ > 0.0) cruise = std::min(cruise, approach_speed_);
        }
        if (age_ < .100) cruise = std::min(cruise, two_fg14_ ? .070 : .145);
        const double travel = std::abs(target - start_);
        if (!two_fg14_ && travel < .011 && std::abs(error) > .005)
          cruise = std::min(cruise, std::max(.04, .05 + (travel - .007) * 10) +
              std::clamp((speed - .25) * 1.3, 0.0, .095));
      }
      // Short conventional 2FG14 strokes approach the target more slowly.
      // Interpolate over 7-10 mm of full-aperture travel, then keep the long-move rate.
      const double gain = conventional
          ? (two_fg14_ ? std::clamp(2000.0 * std::abs(target - start_), 14.0, 20.0) : 45.0)
          : (two_fg14_ ? 8.0 : 10.0);
      const double desired = std::min(cruise, gain * std::abs(error)) * direction;
      double next_velocity;
      if (conventional) {
        const double bounded = std::copysign(
            std::min(std::abs(desired), std::sqrt(20.0 * std::abs(error))), desired);
        const double limit = std::abs(bounded) < std::abs(velocity_) ||
            std::abs(error) < .005 ? 10.0 : 4.0;
        next_velocity = velocity_ + std::clamp(bounded - velocity_, -limit * dt, limit * dt);
      } else {
        command_velocity_ += std::clamp(desired - command_velocity_, -.8 * dt, .8 * dt);
        next_velocity = velocity_ + (command_velocity_ - velocity_) * (1.0 - std::exp(-dt / .060));
      }
      const double step = .5 * (velocity_ + next_velocity) * dt;
      if (step * error > 0 && std::abs(step) >= std::abs(error)) {
        current = target;
        velocity_ = command_velocity_ = 0;
      } else {
        current += step;
        velocity_ = next_velocity;
      }
      age_ += dt;
    }
    return current;
  }

  double velocity(double current, double speed, double period,
                  double minimum, double maximum) {
    if (!validPeriod(period) || !std::isfinite(speed)) {
      stop();
      return current;
    }
    initialized_ = false;
    const int steps = std::max(1, static_cast<int>(std::ceil(period / .001)));
    const double dt = period / steps;
    for (int i = 0; i < steps; ++i) {
      if (age_ < .055) {
        age_ += dt;
        continue;
      }
      const double distance = speed >= 0 ? maximum - current : current - minimum;
      const double desired = std::copysign(
          std::min(std::abs(speed), std::sqrt(std::max(0.0, 8.0 * distance))), speed);
      command_velocity_ += std::clamp(desired - command_velocity_, -4.0 * dt, 4.0 * dt);
      const double next = velocity_ +
          (command_velocity_ - velocity_) * (1.0 - std::exp(-dt / .060));
      current += .5 * (velocity_ + next) * dt;
      velocity_ = next;
      if (current <= minimum || current >= maximum) {
        current = std::clamp(current, minimum, maximum);
        velocity_ = command_velocity_ = 0;
      }
      age_ += dt;
    }
    return current;
  }

private:
  static bool validPeriod(double period) {
    return std::isfinite(period) && period > 0.0 && period <= 1.0;
  }
  double velocity_{0.0};
  double command_velocity_{0.0};
  double age_{0.0};
  double approach_speed_{0.0};
  double start_{0.0};
  double target_{0.0};
  bool initialized_{false};
  bool conventional_{false};
  bool two_fg14_{false};
};

} // namespace onrobot_gripper_hardware
