#pragma once

#include <array>
#include <hardware_interface/system_interface.hpp>
#include <memory>
#include <onrobot_gripper_msgs/vgp20_interfaces.hpp>
#include <string>

namespace onrobot_gripper_hardware {

/// Four vacuum channels on logical GPIO resources. The worker owns all SDK I/O.
/// Lifecycle changes do not vent a potentially supported workpiece.
class OnRobotVgp20System final : public hardware_interface::SystemInterface {
public:
  /// @cond INTERNAL
  OnRobotVgp20System();
  ~OnRobotVgp20System() override;
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams &) override;
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type
  prepare_command_mode_switch(const std::vector<std::string> &,
                              const std::vector<std::string> &) override;
  hardware_interface::return_type
  perform_command_mode_switch(const std::vector<std::string> &,
                              const std::vector<std::string> &) override;
  hardware_interface::return_type read(const rclcpp::Time &,
                                       const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &,
                                        const rclcpp::Duration &) override;

private:
  struct Worker;
  std::unique_ptr<Worker> worker_;
  std::string resource_;
  std::array<double, onrobot_gripper_msgs::vgp20::commands.size()> commands_{};
  std::array<double, onrobot_gripper_msgs::vgp20::states.size()> states_{};
  /// @endcond
};
} // namespace onrobot_gripper_hardware
