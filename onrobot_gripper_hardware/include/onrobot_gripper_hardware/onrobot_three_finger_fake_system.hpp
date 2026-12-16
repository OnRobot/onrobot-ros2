#pragma once

#include "onrobot_gripper_hardware/unloaded_three_finger_motion.hpp"
#include <hardware_interface/system_interface.hpp>
#include <map>
#include <onrobot_gripper_msgs/three_finger_interfaces.hpp>
#include <string>
#include <vector>

namespace onrobot_gripper_hardware {

/// Approximate unloaded 3FG15/3FG25 diameter motion for evaluation without
/// hardware. No connection, contact force, grip detection or realtime control
/// is simulated.
class OnRobotThreeFingerFakeSystem final
    : public hardware_interface::SystemInterface {
public:
  /// Validate the diameter/angle interfaces and standard fingertip
  /// configuration.
  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams &params)
      override;
  /// Export simulated state using the same names as the real 3FG adapter.
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;
  /// Export external diameter in metres and the optional force percentage.
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;
  /// Hold the current pose and discard commands from the previous activation.
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  /// Stop immediately and hold the current simulated pose.
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  /// Keep commands disabled while the diameter controller is inactive.
  hardware_interface::return_type
  perform_command_mode_switch(const std::vector<std::string> &start,
                              const std::vector<std::string> &stop) override;
  /// Refresh the simulated sample counter. Motion advances in write().
  hardware_interface::return_type read(const rclcpp::Time &,
                                       const rclcpp::Duration &) override;
  /// Advance unloaded motion, or hold when a command or timestep is invalid.
  hardware_interface::return_type write(const rclcpp::Time &,
                                        const rclcpp::Duration &) override;

  /// @cond INTERNAL
private:
  void hold();
  void publish(double diameter_velocity = 0, double angle_velocity = 0);
  void set(const std::string &joint, const std::string &name, double value);
  std::map<std::string, std::map<std::string, double>> states_;
  std::string task_name_, physical_name_;
  ThreeFingerGeometry geometry_;
  UnloadedThreeFingerMotion motion_;
  double diameter_{0}, angle_{0}, command_{0}, force_{20}, default_force_{20};
  double sequence_{0};
  std::array<double, onrobot_gripper_msgs::three_finger::CommandCount> extra_{};
  double request_{0}, stop_{0}, applied_{0}, stopped_{0}, rejected_{0};
  double target_external_{0}, applied_force_{20};
  bool extended_{false}, explicit_claim_{false};
  bool active_{false}, claimed_{false}, instant_{false}, has_force_{false};
  /// @endcond
};
} // namespace onrobot_gripper_hardware
