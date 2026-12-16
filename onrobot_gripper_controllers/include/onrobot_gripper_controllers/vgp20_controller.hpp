#pragma once

#include <array>
#include <chrono>
#include <controller_interface/controller_interface.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <memory>
#include <mutex>
#include <onrobot_gripper_msgs/msg/vgp20_state.hpp>
#include <onrobot_gripper_msgs/srv/vgp20_command.hpp>
#include <onrobot_gripper_msgs/vgp20_interfaces.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>

namespace onrobot_gripper_controllers {
/// Explicit channel commands and measured vacuum, separate from jaw motion.
class Vgp20Controller final : public controller_interface::ControllerInterface {
public:
  /// @cond INTERNAL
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
  friend struct Vgp20ControllerTestAccess;
  using Message = onrobot_gripper_msgs::msg::Vgp20State;
  using Service = onrobot_gripper_msgs::srv::Vgp20Command;
  using Trigger = std_srvs::srv::Trigger;
  std::string resource_{"vgp20"};
  std::mutex mutex_;
  bool active_{false}, seen_{false}, recovery_pending_{false};
  std::array<double, onrobot_gripper_msgs::vgp20::states.size()> observed_{};
  std::array<double, onrobot_gripper_msgs::vgp20::commands.size()> pending_{};
  uint64_t counter_{0}, requested_{0}, recovery_{0}, outstanding_{0},
      locally_rejected_{0};
  uint64_t activation_{0}, command_generation_{0};
  enum class Rejection { None, Expired, StateChanged };
  Rejection rejection_{Rejection::None};
  double publish_period_{.05};
  double admission_since_{0.};
  std::chrono::steady_clock::time_point published_{}, observed_at_{},
      queued_at_{};
  std::unique_ptr<realtime_tools::RealtimePublisher<Message>> publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::TimerBase::SharedPtr reopen_timer_;
  rclcpp::Service<Service>::SharedPtr command_service_;
  rclcpp::Service<Trigger>::SharedPtr recovery_service_;
  uint64_t sequence();
  void openCommandService();
  void requestRecovery(uint64_t activation, Trigger::Response &response);
  void admitCommand(const std::shared_ptr<Service::Request> &request,
                    const std::shared_ptr<Service::Response> &response,
                    uint64_t generation, double deadline_origin,
                    const rclcpp::Time &ros_origin);
  /// @endcond
};
} // namespace onrobot_gripper_controllers
