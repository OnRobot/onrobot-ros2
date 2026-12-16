#pragma once

#include <array>
#include <chrono>
#include <controller_interface/controller_interface.hpp>
#include <memory>
#include <mutex>
#include <onrobot_gripper_msgs/msg/vacuum_state.hpp>
#include <onrobot_gripper_msgs/srv/vacuum_command.hpp>
#include <onrobot_gripper_msgs/vacuum_interfaces.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>

namespace onrobot_gripper_controllers {
/// Explicit channel commands and measured vacuum, separate from jaw motion.
class VacuumController final
    : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &,
                                           const rclcpp::Duration &) override;

private:
  using Message = onrobot_gripper_msgs::msg::VacuumState;
  using Service = onrobot_gripper_msgs::srv::VacuumCommand;
  std::string resource_{"vacuum"}, model_{"vg10"};
  std::mutex mutex_;
  bool active_{false}, seen_{false};
  std::array<double, onrobot_gripper_msgs::vacuum::states.size()> observed_{};
  std::array<double, onrobot_gripper_msgs::vacuum::commands.size()> pending_{};
  uint64_t counter_{0}, requested_{0}, recovery_{0}, outstanding_{0},
      locally_rejected_{0};
  enum class Rejection { None, Expired, StateChanged };
  Rejection rejection_{Rejection::None};
  double publish_period_{.05};
  std::chrono::steady_clock::time_point published_{}, observed_at_{},
      queued_at_{};
  std::unique_ptr<realtime_tools::RealtimePublisher<Message>> publisher_;
  rclcpp::Service<Service>::SharedPtr command_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr recovery_service_;
  uint64_t sequence();
};
} // namespace onrobot_gripper_controllers
