#pragma once

#include <array>
#include <chrono>
#include <controller_interface/controller_interface.hpp>
#include <memory>
#include <mutex>
#include <onrobot_gripper_msgs/action/three_finger_command.hpp>
#include <onrobot_gripper_msgs/three_finger_interfaces.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>

namespace onrobot_gripper_controllers {
/// Conventional 3FG Move/Grip actions in metres and percent, with explicit
/// Stop. The commands topic remains an external Move command for existing
/// applications.
class ThreeFingerCommandController final
    : public controller_interface::ControllerInterface {
public:
  /// Declare task resource, model, force and completion parameters.
  controller_interface::CallbackReturn on_init() override;
  /// Create the command action, compatibility topic, state topic and Stop
  /// service.
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  /// Claim the task command interfaces and observe both diameter coordinates.
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  /// Stop earlier motion before admitting new commands.
  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  /// Stop and abort any outstanding action. Earlier commands are not replayed.
  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_error(const rclcpp_lifecycle::State &) override;
  /// Pass queued commands to hardware and evaluate fresh, acknowledged
  /// feedback.
  controller_interface::return_type update(const rclcpp::Time &,
                                           const rclcpp::Duration &) override;

private:
  /// @cond INTERNAL
  using Action = onrobot_gripper_msgs::action::ThreeFingerCommand;
  using Goal = rclcpp_action::ServerGoalHandle<Action>;
  using Clock = std::chrono::steady_clock;
  using State = onrobot_gripper_msgs::msg::ThreeFingerState;
  enum Phase { Idle, Pending, Moving, Stopping, Complete };
  enum CommonState : size_t {
    ExternalDiameter,
    Velocity,
    MinimumExternal,
    MaximumExternal,
    PositionValid,
    SampleSequence,
    SampleAge,
    DeviceBusy,
    GripDetected,
    common_count
  };
  static constexpr std::array<const char *, common_count> common_names{
      "position",
      "velocity",
      "minimum_external_diameter",
      "maximum_external_diameter",
      "task_position_valid",
      "sample_sequence",
      "sample_age",
      "busy",
      "grip_detected"};
  bool fresh(Clock::time_point now) const;
  bool ready(Clock::time_point now) const;
  bool acceptable(const Action::Goal &, Clock::time_point now) const;
  void queueStop(uint8_t outcome, bool cancel = false);
  void notify();
  State message(Clock::time_point now) const;
  std::string task_{"grip_diameter"}, model_{"3fg25"};
  double default_force_{20}, tolerance_{.003}, settling_{.15}, timeout_{8},
      stale_{.5};
  std::mutex mutex_;
  std::array<double,
             common_count + onrobot_gripper_msgs::three_finger::StateCount>
      observed_{};
  std::array<size_t,
             common_count + onrobot_gripper_msgs::three_finger::StateCount>
      state_indices_{};
  std::array<size_t, 2 + onrobot_gripper_msgs::three_finger::CommandCount>
      command_indices_{};
  Clock::time_point last_update_{}, last_sample_{}, start_{}, stable_since_{},
      target_since_{}, stop_started_{};
  rclcpp::Time stamp_{0};
  uint64_t high_water_{0}, request_{0}, stop_request_{0}, issue_sample_{0};
  Phase phase_{Idle};
  rclcpp_action::GoalUUID reserved_id_{};
  bool reservation_stopped_{false};
  bool interfaces_bound_{false}, active_{false}, reserved_{false},
      cancel_{false}, stop_issued_{false}, stop_confirmed_{false};
  uint8_t outcome_{Action::Result::STOPPED};
  Action::Goal pending_{};
  std::shared_ptr<Goal> goal_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Publisher<State>::SharedPtr publisher_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr legacy_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
  /// @endcond
};
} // namespace onrobot_gripper_controllers
