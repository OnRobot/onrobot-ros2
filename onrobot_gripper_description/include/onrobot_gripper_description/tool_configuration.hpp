#pragma once

#include "onrobot_gripper_description/gripper_profile.hpp"
#include <map>
#include <optional>

namespace onrobot_gripper_description {

enum class FingerMounting { Inward, Outward };

/// Optional requested settings, in metres. Absence never means write zero.
/// These values describe the assembly, not live device state or permissions.
struct RequestedFingerSettings {
  std::optional<double> finger_length_m;
  std::optional<double> finger_height_m;
  std::optional<double> fingertip_offset_m;
};

/// Immutable offline assembly configuration. No transport or ROS operations.
/// Settings use SI units; they are requested values, not device readback.
class ToolConfiguration {
public:
  /// Resolve a built-in selection from the installed configuration directory.
  static ToolConfiguration standard(const std::string &config_directory,
      const std::string &model, const std::string &mounting = "",
      const std::string &fingertip = "", const std::string &extension = "");
  /// Load a customer-owned configuration. A file must declare kind: custom.
  /// An optional model is an equality assertion, never an override.
  static ToolConfiguration load(const std::string &path,
      const std::string &expected_model = "");
  /// Reload an exported resolution, rehash resources and rederive all consumers.
  static ToolConfiguration loadResolved(const std::string &path);
  const std::string &model() const noexcept { return model_; }
  FingerMounting mounting() const noexcept { return mounting_; }
  const RequestedFingerSettings &deviceSettings() const noexcept { return settings_; }
  const std::string &assemblyHash() const noexcept { return hash_; }
  const std::optional<GripperProfile> &planningProfile() const noexcept { return profile_; }
  /// Optional outer-face map for conventional internal gripping of a 2FG.
  /// Geometry only: this does not establish device readiness or contact.
  const std::optional<KinematicMap> &internalContactMap() const noexcept { return internal_map_; }
  /// Internal span bounds over the same collision-safe physical travel as the
  /// external profile. Missing mapping throws; stock geometry is never inferred.
  Domain internalSpanLimits() const;
  double planningJointToInternalSpan(double joint) const;
  double internalSpanToPlanningJoint(double span_m) const;
  /// Derived availability describes data, not hardware verification or ratings.
  const std::map<std::string, bool> &capabilities() const noexcept { return capabilities_; }
  void require(const std::string &capability) const;
  /// Serialize resolved subsets with identity and capability explanations.
  std::string resolvedYaml() const;
  /// Export editable, self-contained numerical YAML; resources stay local.
  std::string customYaml() const;
  /// Compare a supplied semantic settings map offline; never read a device.
  std::string compareSettings(const std::string &readback_yaml) const;

private:
  static ToolConfiguration parse(const std::string &text,
      const std::string &directory, bool standard);
  std::string model_, hash_, yaml_;
  FingerMounting mounting_{FingerMounting::Outward};
  RequestedFingerSettings settings_;
  std::optional<GripperProfile> profile_;
  std::optional<KinematicMap> internal_map_;
  std::map<std::string, bool> capabilities_;
};
}  // namespace onrobot_gripper_description
