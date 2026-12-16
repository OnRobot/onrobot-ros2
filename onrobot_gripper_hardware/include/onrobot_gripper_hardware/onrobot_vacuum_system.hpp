#pragma once

#include <array>
#include <chrono>
#include <hardware_interface/system_interface.hpp>
#include <memory>
#include <onrobot_gripper_msgs/vacuum_interfaces.hpp>
#include <string>

namespace onrobot_gripper_hardware {

/// Two vacuum channels on logical GPIO resources. The worker owns all SDK I/O.
/// Lifecycle changes do not vent a potentially supported workpiece.
class OnRobotVacuumSystem final : public hardware_interface::SystemInterface {
public:
  OnRobotVacuumSystem();
  ~OnRobotVacuumSystem() override;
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
  std::chrono::steady_clock::time_point received_{};
  std::array<double, onrobot_gripper_msgs::vacuum::commands.size()> commands_{};
  std::array<double, onrobot_gripper_msgs::vacuum::states.size()> states_{};
};
} // namespace onrobot_gripper_hardware
