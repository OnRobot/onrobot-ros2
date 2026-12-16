#include "onrobot_gripper_description/gripper_profile.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <optional>
#include <string>
#include <utility>

int main(int argc, char **argv) {
  std::string profile;
  bool isaac_rg_x = false;
  std::optional<double> aperture, joint, maximum_joint;
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if ((arg == "--profile" || arg == "--input") && i + 1 < argc) {
      profile = argv[++i];
    } else if ((arg == "--aperture" || arg == "--joint" || arg == "--maximum-joint") && i + 1 < argc) {
      try {
        const std::string number(argv[++i]);
        std::size_t used = 0;
        const double parsed = std::stod(number, &used);
        if (used != number.size() || (arg == "--maximum-joint" ?
            maximum_joint.has_value() : aperture.has_value() || joint.has_value()))
          throw std::invalid_argument("provide exactly one coordinate");
        (arg == "--aperture" ? aperture : arg == "--joint" ? joint : maximum_joint) = parsed;
      } catch (const std::exception &error) {
        std::cerr << "invalid coordinate: " << error.what() << "\n";
        return 2;
      }
    } else if (arg == "--isaac-rg-x") {
      isaac_rg_x = true;
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: resolve_gripper_profile --profile PROFILE "
                   "[--isaac-rg-x] [--maximum-joint POSITION] [--aperture METRES | --joint POSITION]\n";
      return 0;
    } else {
      std::cerr << "unknown argument: " << arg << "\n";
      return 2;
    }
  }
  if (profile.empty()) {
    std::cerr << "--profile is required\n";
    return 2;
  }
  try {
    auto resolved =
        onrobot_gripper_description::GripperProfile::load(profile);
    if (isaac_rg_x) {
      // The opt-in applies only to the supplied, unmodified CAD profile.
      const auto &hash = resolved.profileHash();
      if (hash != "b37ef49a3bc374b9e07b92ea4491664cfd81f535f7aea4c8741f53ed3d6322b9" &&
          hash != "c59fb8ef479381f30c3fdf3e2334ec540787040992c0bb509f8cb0d9519c156f")
        throw std::invalid_argument("Expected the canonical RG X planning profile");
      resolved = resolved.withIsaacRgXLimits();
    }
    // Validate a supplied joint in the original domain. Reconstructing a safe
    // aperture can round its inverse a floating-point bit below the joint cap.
    std::optional<double> joint_aperture = joint ?
        std::optional<double>(resolved.planningJointToAperture(*joint)) : std::nullopt;
    if (maximum_joint) {
      const auto safe_joint = resolved.safeJoint();
      if (!std::isfinite(*maximum_joint) || *maximum_joint <= safe_joint.minimum ||
          *maximum_joint > safe_joint.maximum) {
        throw std::invalid_argument("maximum joint must narrow the existing nonempty safe joint interval");
      }
      if (joint && *joint > *maximum_joint) {
        throw std::invalid_argument("joint exceeds the requested maximum");
      }
      if (*maximum_joint < safe_joint.maximum) {
        const double first = resolved.planningJointToAperture(safe_joint.minimum);
        const double last = resolved.planningJointToAperture(*maximum_joint);
        const auto capped_profile = [&](double endpoint) {
          return resolved.withSafeAperture({std::min(first, endpoint), std::max(first, endpoint)});
        };
        auto narrowed = capped_profile(last);
        // Inverting the rounded aperture can overshoot a physical cap.
        if ((resolved.usesIsaacRgXLimits() ||
             resolved.map().law() == onrobot_gripper_description::LawType::TwoFingerLinear) &&
            narrowed.safeJoint().maximum > *maximum_joint) {
          double accepted = first, rejected = last;
          // Each step halves the interval; stop at adjacent representable values.
          for (;;) {
            const double candidate = accepted + (rejected - accepted) * 0.5;
            if (candidate == accepted || candidate == rejected) break;
            auto trial = capped_profile(candidate);
            if (trial.safeJoint().maximum <= *maximum_joint) {
              accepted = candidate;
              narrowed = std::move(trial);
            } else {
              rejected = candidate;
            }
          }
          if (narrowed.safeJoint().maximum > *maximum_joint) {
            throw std::invalid_argument("maximum joint cannot be represented within the requested limit");
          }
        }
        resolved = std::move(narrowed);
      }
    }
    // A capped X conversion must agree with saving and reloading that profile.
    // If its exact joint is no longer representable, reject it rather than
    // returning the original full-open aperture under the narrowed hash.
    if (joint && resolved.usesIsaacRgXLimits())
      joint_aperture = resolved.planningJointToAperture(*joint);
    if (!aperture && !joint) {
      std::cout << resolved.resolvedYaml();
    } else {
      const auto &map = resolved.map();
      const double q = joint ? *joint : resolved.apertureToPlanningJoint(*aperture);
      const double a = joint_aperture ? *joint_aperture : resolved.planningJointToAperture(q);
      std::cout << std::setprecision(17) << "joint_position: " << q
                << "\naperture_m: " << a
                << "\naperture_jacobian: " << map.apertureJacobian(q)
                << "\nprofile_hash: " << resolved.profileHash() << "\n";
    }
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "profile rejected: " << error.what() << "\n";
    return 1;
  }
}
