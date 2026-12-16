#pragma once

#include <algorithm>
#include <cmath>

namespace onrobot_gripper_hardware {

// Unloaded RG linkage motion. All positions and velocities here are angular;
// the adapter owns the selected fingers' aperture map. No contact is simulated.
class UnloadedRgMotion {
public:
  enum class Profile { Rg2, Rg6, Rg2Ft };
  void configure(bool rg6) { configure(rg6 ? Profile::Rg6 : Profile::Rg2); }
  void configure(Profile profile) {
    rg6_ = profile == Profile::Rg6;
    rg2ft_ = profile == Profile::Rg2Ft;
    stop();
  }
  void stop() { velocity_ = age_ = 0.0; initialized_ = false; }

  double position(double current, double target, double force_n,
                  double approach_rad, double period) {
    if (!validPeriod(period) || !std::isfinite(current) || !std::isfinite(target) ||
        !std::isfinite(force_n) || force_n < 0.0 ||
        !std::isfinite(approach_rad) || approach_rad < 0.0) {
      stop();
      return current;
    }
    if (!initialized_ || target != target_) {
      const bool retain_approach = initialized_ && approaching_ &&
          velocity_ != 0.0 && (target-current)*(target_-current) > 0.0 &&
          std::abs(target-current) <= approach_rad + velocity_*velocity_/40.0;
      if (!initialized_ ||
          (std::abs(current-target_) < .0001 && std::abs(velocity_) < 1e-9))
        age_ = std::abs(velocity_) < 1e-9 ? 0.0 : 1.0;
      initialized_ = true;
      target_ = target;
      approach_enabled_ = retain_approach || std::abs(target-current) > approach_rad;
      approaching_ = retain_approach;
    }
    const double force = std::min(force_n, rg6_ ? 120.0 : 40.0);
    const double cruise = rg6_ ? .0072 * (force + 1.0) : .020 + .0305 * force;
    const bool opening = target > current;
    const double fraction = force/(rg6_ ? 120.0 : 40.0);
    const double delay = rg6_
        ? (opening ? .100-.080*fraction + .08*std::max(0.0,1.0-force/60.0)
                   : .065-.025*fraction)
        : .012 + .050*std::exp(-force/6.0) +
          (rg2ft_ ? .040 + (opening ? .020*std::exp(-force/10.0) : 0.0) : 0.0);
    const int steps = std::max(1, static_cast<int>(std::ceil(period/.001)));
    const double dt = period/steps;
    for (int i=0; i<steps; ++i) {
      if (age_ < delay && velocity_ == 0.0) { age_ += dt; continue; }
      const double error = target-current;
      if (std::abs(error) < .0001) { velocity_=0; return target; }
      const double transient = rg6_ ? .035*std::exp(-(age_-delay)/.4)
          : (rg2ft_ ? .080 : .120)*std::exp(-(age_-delay)/.5);
      const double reduction = rg6_ ? (force < 30 ? .95 : .71)
          : .65 + .10*std::clamp((10.0-force)/5.0,0.0,1.0);
      // A stroke starting inside the approach distance never crosses that
      // point. Otherwise begin slowing one braking distance before it.
      const double approach_distance = approach_rad + velocity_*velocity_/40.0;
      if (approach_enabled_ && std::abs(error) < approach_distance &&
          (rg6_ || age_-delay > .04))
        approaching_ = true;
      const bool near_target = approaching_;
      const double near_speed = near_target
          ? cruise * reduction : cruise+transient;
      const double desired = std::copysign(
          std::min(near_speed, std::sqrt(40.0*std::abs(error))), error);
      const double acceleration = std::abs(desired) < std::abs(velocity_) ? 20.0 : 14.0;
      const double next = !rg6_ && desired*velocity_ >= 0 &&
          std::abs(desired) > std::abs(velocity_)
          ? velocity_+(desired-velocity_)*(1-std::exp(-dt/.040))
          : velocity_ + std::clamp(desired-velocity_, -acceleration*dt, acceleration*dt);
      const double step = .5*(velocity_+next)*dt;
      if (step*error > 0 && std::abs(step) >= std::abs(error)) {
        current=target; velocity_=0;
      } else { current+=step; velocity_=next; }
      age_ += dt;
    }
    return current;
  }

  double velocity(double current, double target_velocity, double minimum,
                  double maximum, double period) {
    if (!validPeriod(period) || !std::isfinite(current) ||
        !std::isfinite(target_velocity) || !std::isfinite(minimum) ||
        !std::isfinite(maximum) || minimum >= maximum) {
      stop(); return current;
    }
    initialized_=false;
    const double limit = rg6_ ? .849 : 1.175;
    const double requested=std::clamp(target_velocity, -limit, limit);
    const double speed=(rg6_ ? 1.13 : 1.06)*requested;
    const double delay=rg6_ ? .015 :
        (rg2ft_ ? .065 : .012)+.050*std::exp(-std::abs(requested)/.15);
    const int steps=std::max(1,static_cast<int>(std::ceil(period/.001)));
    const double dt=period/steps;
    for (int i=0; i<steps; ++i) {
      if(age_<delay && velocity_ == 0.0) { age_+=dt; continue; }
      const double distance=speed>=0 ? maximum-current : current-minimum;
      // The measured startup rise must tend to zero with a small jog command.
      const double transient=rg6_ ? 0 :
          .120*std::min(1.0,std::abs(requested)/.2)*std::exp(-(age_-delay)/.5);
      const double desired=std::copysign(
          std::min(std::abs(speed)+transient,std::sqrt(std::max(0.0,40.0*distance))),speed);
      const double next=velocity_+(desired-velocity_)*(1-std::exp(-dt/.040));
      current+=.5*(velocity_+next)*dt;
      velocity_=next;
      if(current<=minimum || current>=maximum) {
        current=std::clamp(current,minimum,maximum); velocity_=0;
      }
      age_+=dt;
    }
    return current;
  }

private:
  static bool validPeriod(double p) { return std::isfinite(p) && p>0 && p<=1; }
  bool rg6_{false};
  bool rg2ft_{false};
  bool initialized_{false};
  bool approach_enabled_{false};
  bool approaching_{false};
  double velocity_{0}, age_{0}, target_{0};
};
} // namespace onrobot_gripper_hardware
