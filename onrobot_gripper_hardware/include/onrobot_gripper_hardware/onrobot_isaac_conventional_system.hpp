#pragma once

#include <array>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include "onrobot_gripper_hardware/gripper_semantics.hpp"
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "onrobot_gripper_hardware/command_sequence.hpp"
#include "onrobot_gripper_hardware/command_stop_gate.hpp"
#include <hardware_interface/system_interface.hpp>
#include <onrobot_gripper_msgs/fault_recovery_protocol.hpp>
#include <onrobot_gripper_msgs/msg/conventional_sim_command.hpp>
#include <onrobot_gripper_msgs/msg/conventional_sim_state.hpp>

#include <rclcpp/rclcpp.hpp>

namespace onrobot_gripper_hardware {

/// Conventional Isaac adapter for standard OnRobot 2FG7, 2FG14, RG2 and RG6.
/// Motion requires a bound simulator, fresh native feedback and a full claim.
/// Stop and recovery complete only after correlated, measured peer feedback.
class OnRobotIsaacConventionalSystem final
    : public hardware_interface::SystemInterface {
public:
  ~OnRobotIsaacConventionalSystem() override;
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
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_command_interfaces() override;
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
  friend class IsaacConventionalTestAccess;
  using Command = onrobot_gripper_msgs::msg::ConventionalSimCommand;
  using State = onrobot_gripper_msgs::msg::ConventionalSimState;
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
  void retireMotion(uint64_t preserve_realtime_after = 0);
  void fault(onrobot_gripper_msgs::recovery::Code, const char *detail = nullptr);
  void stop(uint64_t request = 0, bool preserve_newer_realtime = false);
  void operation(uint8_t, uint64_t request = 0, double position = 0);
  void transmit(Time);
  void recover(Time);
  bool realtimeClaim(const std::vector<std::string> &) const;
  bool fullClaim(const std::vector<std::string> &) const;
  bool touchesMotion(const std::vector<std::string> &) const;

  CommandStopGate stop_gate_;
  DeferredRealtimeStop deferred_realtime_stop_;
  std::map<std::string, double> commands_;
  std::chrono::milliseconds timeout{250};
  std::string model_, configuration_, task_name_, physical_name_;
  std::string command_topic_{"isaac_conventional_commands"};
  std::string state_topic_{"isaac_conventional_states"};
  std::string client_, simulation_;
  std::set<std::string> retired_epochs_;
  rclcpp::Publisher<Command>::SharedPtr publisher_;
  rclcpp::Subscription<State>::SharedPtr subscription_;
  std::mutex inbox_mutex_;
  std::deque<Incoming> inbox_;
  // One eligible invalid sample survives bounded measurement coalescing.
  std::optional<Incoming> invalid_inbox_sample_;
  std::map<std::string, std::map<std::string, double>> states_;
  double minimum_aperture_{.033}, maximum_aperture_{.071}, maximum_stroke_{.019};
  std::unique_ptr<RgCadKinematics> rg_geometry_;
  double minimum_joint_{0};
  double minimum_force_{20}, maximum_force_{140};
  double conventional_{0}, stop_command_{0}, speed_{50};
  double command_{0}, effort_{20}, default_effort_{20}, recovery_command_{0};
  onrobot_gripper_msgs::recovery::State recovery_;
  double recovery_ack_{0}, recovery_admission_{0};
  bool rg2ft_{false}, claimed_realtime_{false};
  uint64_t seen_realtime_{0};
  uint64_t seen_request_{0}, seen_stop_{0}, seen_recovery_{0};
  uint64_t wire_sequence_{0}, heartbeat_{0}, public_sequence_{0};
  uint64_t applied_{0}, stopped_{0};
  double failures_{0}, reconnects_{0};
  bool active_{false}, claimed_{false}, bound_{false}, ever_bound_{false};
  bool local_fault_{false}, sample_valid_{false}, stop_required_{false};
  bool stop_handshake_{false}, standstill_{false}, standing_{false};
  bool controller_stop_{false}, task_feedback_ready_{false};
  onrobot_gripper_msgs::recovery::Code fault_code_{
      onrobot_gripper_msgs::recovery::Code::None};
  State peer_;
  Time received_{}, standing_since_{}, sent_{}, pending_since_{};
  int64_t source_stamp_{-1};
  uint64_t source_sequence_{0}, pending_sample_{0};
  std::optional<Command> pending_;
  double q_{0}, qdot_{0}, aperture_{0}, velocity_{0};
  /// @endcond
};
} // namespace onrobot_gripper_hardware
