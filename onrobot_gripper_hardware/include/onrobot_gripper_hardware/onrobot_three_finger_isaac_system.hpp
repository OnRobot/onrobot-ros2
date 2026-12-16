#pragma once

#include <array>
#include <chrono>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <onrobot_gripper_description/three_finger_geometry.hpp>
#include <onrobot_gripper_msgs/fault_recovery_protocol.hpp>
#include <onrobot_gripper_msgs/msg/three_finger_sim_command.hpp>
#include <onrobot_gripper_msgs/msg/three_finger_sim_state.hpp>
#include <onrobot_gripper_msgs/three_finger_interfaces.hpp>
#include <rclcpp/rclcpp.hpp>

namespace onrobot_gripper_hardware {

/// Move-only Isaac adapter for OnRobot 3FG15 and 3FG25 evaluation.
/// Motion requires a bound simulator, fresh native feedback and a full claim.
/// Stop and recovery complete only after correlated, measured peer feedback.
class OnRobotThreeFingerIsaacSystem final
    : public hardware_interface::SystemInterface {
public:
  ~OnRobotThreeFingerIsaacSystem() override;
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareComponentInterfaceParams &) override;
  hardware_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn
  on_error(const rclcpp_lifecycle::State &s) override {
    return on_deactivate(s);
  }
  hardware_interface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &s) override {
    return on_deactivate(s);
  }
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override;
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

  /// @cond INTERNAL
private:
  friend class ThreeFingerIsaacTestAccess;
  using Command = onrobot_gripper_msgs::msg::ThreeFingerSimCommand;
  using State = onrobot_gripper_msgs::msg::ThreeFingerSimState;
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;
  struct Incoming {
    State state;
    Time receipt;
    bool valid;
  };
  void receive(const State &);
  void consume(Time);
  bool validate(const State &) const;
  bool fresh(Time) const;
  bool ready(Time) const;
  void expose(Time);
  void set(const std::string &, const std::string &, double);
  void retireMotion();
  void fault(onrobot_gripper_msgs::recovery::Code);
  void stop(uint64_t request = 0);
  void operation(uint8_t, uint64_t request = 0, double position = 0);
  void transmit(Time);
  void recover(Time);
  double diameterDerivative(double q) const;
  bool fullClaim(const std::vector<std::string> &) const;
  bool touchesMotion(const std::vector<std::string> &) const;

  onrobot_gripper_description::ThreeFingerGeometry geometry_;
  std::string model_, configuration_, task_name_, physical_name_;
  std::string command_topic_{"isaac_three_finger_commands"};
  std::string state_topic_{"isaac_three_finger_states"};
  std::string client_, simulation_;
  std::set<std::string> retired_epochs_;
  rclcpp::Publisher<Command>::SharedPtr publisher_;
  rclcpp::Subscription<State>::SharedPtr subscription_;
  std::mutex inbox_mutex_;
  std::deque<Incoming> inbox_;
  std::map<std::string, std::map<std::string, double>> states_;
  std::array<double, onrobot_gripper_msgs::three_finger::CommandCount> extra_{};
  double command_{0}, effort_{20}, default_effort_{20}, recovery_command_{0};
  onrobot_gripper_msgs::recovery::State recovery_;
  double recovery_ack_{0}, recovery_admission_{0};
  uint64_t seen_request_{0}, seen_stop_{0}, seen_recovery_{0};
  uint64_t wire_sequence_{0}, heartbeat_{0}, public_sequence_{0};
  uint64_t applied_{0}, stopped_{0}, rejected_{0};
  uint64_t recovered_stop_{0};
  double failures_{0}, reconnects_{0};
  bool active_{false}, claimed_{false}, bound_{false}, ever_bound_{false};
  bool local_fault_{false}, sample_valid_{false}, stop_required_{false};
  bool stop_handshake_{false}, standstill_{false}, standing_{false};
  bool controller_stop_{false};
  onrobot_gripper_msgs::recovery::Code fault_code_{
      onrobot_gripper_msgs::recovery::Code::None};
  State peer_;
  Time received_{}, standing_since_{}, sent_{}, pending_since_{};
  int64_t source_stamp_{-1};
  uint64_t source_sequence_{0}, pending_sample_{0};
  std::optional<Command> pending_;
  double q_{0}, qdot_{0}, diameter_{0}, velocity_{0};
  /// @endcond
};
} // namespace onrobot_gripper_hardware
