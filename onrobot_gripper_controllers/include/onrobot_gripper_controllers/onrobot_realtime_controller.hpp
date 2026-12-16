#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <onrobot_gripper_msgs/msg/realtime_command.hpp>
#include <onrobot_gripper_msgs/msg/realtime_state.hpp>
#include <onrobot_gripper_msgs/rg_standstill.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <realtime_tools/realtime_thread_safe_box.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace onrobot_gripper_controllers {

class RealtimeControllerTestAccess;

/// @brief Realtime controller for 2FG and RG grippers with exclusive command
/// access.
///
/// The controller claims position, effort and all realtime command interfaces.
/// This prevents the conventional and realtime controllers from commanding the
/// same gripper at the same time. For physical grippers, ParallelGripperSession
/// handles device communication through the hardware plugin.
class OnRobotRealtimeController final
    : public controller_interface::ControllerInterface {
public:
  /// @brief Claim the motion and realtime interfaces on the task GPIO.
  ///
  /// Claims position and effort as well, so the conventional controller cannot
  /// command the same gripper at the same time. The velocity interface depends
  /// on coordinate_profile.
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  /// @brief Request task and mechanism feedback, validity and health state.
  ///
  /// Includes the command sequences needed to report device acknowledgement.
  /// Mechanism feedback is linear for 2FG and angular for RG.
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  /// @brief Declare joint, coordinate, timeout and publication settings.
  ///
  /// command_timeout_ms is in milliseconds. state_publish_rate_hz and
  /// diagnostic_rate are in Hz; diagnostics_topic defaults to diagnostics.
  /// Returns ERROR if parameter declaration fails.
  controller_interface::CallbackReturn on_init() override;
  /// @brief Validate settings and create command, Stop and state ROS
  /// interfaces.
  ///
  /// Clears earlier command state and timeout history. Returns ERROR for
  /// invalid joint names, coordinate_profile, timeout, publication rate or
  /// diagnostics settings.
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  /// @brief Discard earlier motion commands and schedule a startup Stop.
  ///
  /// The first update establishes the controller clock and writes Stop before
  /// new motion commands can be accepted.
  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  /// @brief Reject further motion commands and write Stop to hardware.
  ///
  /// Returns ERROR if Stop cannot be written. SUCCESS means the command was
  /// passed to the hardware interface; it does not prove that motion has
  /// stopped.
  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  /// @brief Remove ROS interfaces and diagnostics after deactivation.
  controller_interface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &) override;
  /// @brief Stop diagnostics and remove ROS interfaces during shutdown.
  controller_interface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &) override;
  /// @brief Apply current commands, request Stop when needed and publish state.
  ///
  /// The supplied time must use the ROS clock of the command stamps. Expired
  /// commands or a clock jump backwards request Stop. Command timeout counts
  /// are separate from the backend count in RealtimeState. Returns ERROR if a
  /// required command-interface write fails.
  controller_interface::return_type update(const rclcpp::Time &,
                                           const rclcpp::Duration &) override;

  /// @cond INTERNAL
private:
  friend class RealtimeControllerTestAccess;
  struct PendingCommand {
    // Copy commands into the realtime loop without allocating memory. Do not
    // copy the ROS header's frame_id string into the control loop.
    uint8_t mode{onrobot_gripper_msgs::msg::RealtimeCommand::STOP};
    double task_position{0.0};
    double task_velocity{0.0};
    double mechanism_angular_velocity{0.0};
    double force{0.0};
    int64_t source_stamp_ns{0};
    int64_t received_at_steady_ns{0};
    uint64_t sequence{0};
    uint64_t epoch{0};
    bool valid{false};
  };

  enum class WatchdogReason : uint8_t {
    None,
    SourceTimestampTimeout,
    SteadyReceiptTimeout,
  };

  struct DiagnosticSnapshot {
    uint64_t controller_watchdog_stops{0};
    uint64_t backend_watchdog_stops{0};
    int64_t last_update_steady_ns{0};
    uint8_t last_watchdog_reason{0};
    bool backend_watchdog_stops_valid{false};
    bool controller_active{false};
    bool has_update{false};
    bool cached_command_valid{false};
    bool valid{false};
  };

  bool writeInterface(std::size_t i_index, double i_value);
  bool writeStop(uint64_t i_sequence);
  bool stoppedOnNewSample(uint64_t token);
  bool rgStopFeedbackValid() const;
  void bindMotionReader(uint64_t reader);
  void refreshMotionReader();
  double stateValue(std::size_t i_index) const;
  void queueStop();
  void requestStop();
  bool validMotion(const PendingCommand &i_command) const;
  WatchdogReason expirationReason(const PendingCommand &i_command,
                                  int64_t i_ros_now_ns,
                                  int64_t i_steady_now_ns) const;
  uint64_t nextSequence();
  void publishStopFence(uint64_t i_sequence, uint64_t i_epoch);
  controller_interface::return_type publishState(const rclcpp::Time &);
  void recordWatchdogStop(WatchdogReason i_reason);
  void captureDiagnosticSnapshot(bool i_capture_backend_state);
  void publishDiagnostics();

  std::string m_jointName{"grip_stroke"};
  std::string m_mechanismJointName{"finger_stroke"};
  bool m_rgCoordinateProfile{false};
  int64_t m_rgStopRequestedNs{0};
  std::optional<onrobot_gripper_msgs::rg::StandstillWindow> m_rgStandstill;
  std::chrono::milliseconds m_timeout{100};
  double m_statePublishRateHz{100.0};
  double m_diagnosticRateHz{1.0};
  std::string m_diagnosticsTopic{"diagnostics"};
  std::atomic<uint64_t> m_nextSequence{1};
  std::atomic<uint64_t> m_epoch{0};
  std::atomic<bool> m_acceptMotion{false};
  std::atomic<int64_t> m_sourceBoundaryNs{0};
  // Only service Stop closes motion admission until the backend acknowledges
  // this controller token. The raw streaming topic retains its legacy semantics.
  std::atomic<uint64_t> m_serviceStop{0};
  std::atomic<uint64_t> m_confirmedServiceStop{0};
  std::atomic<int64_t> m_serviceBoundaryNs{0};
  std::atomic<uint64_t> m_readerEpoch{0}, m_boundReaderEpoch{0};
  rclcpp::TimerBase::SharedPtr m_readerTimer;
  std::mutex m_serviceDispatchMutex;
  // The non-realtime service callbacks own the DDS receipt and its token.
  std::string m_stopReceipt;
  uint64_t m_requestedServiceStop{0}, m_serviceHardwareToken{0};
  uint64_t m_dispatchedServiceStop{0}, m_stopSample{0};
  double m_stopPosition{0}, m_stopReconnects{0};
  bool m_hasStopPosition{false}, m_stopInterrupted{false};
  // Store Stop separately from motion so a newer target cannot overwrite it.
  // Store its sequence last, with release semantics, so update sees all of
  // the Stop data before processing the request.
  std::atomic<uint64_t> m_stopFenceSequence{0};
  std::atomic<uint64_t> m_stopFenceEpoch{0};
  std::mutex m_inputMutex;
  realtime_tools::RealtimeThreadSafeBox<PendingCommand> m_commandBox;
  PendingCommand m_cachedCommand;
  bool m_cachedValid{false};
  uint64_t m_seenSequence{0};
  uint64_t m_appliedSequence{0};
  uint64_t m_stopSequence{0};
  bool m_stopPending{true};
  bool m_activationBoundaryPending{false};
  int64_t m_lastRosNowNs{0};
  uint64_t m_controllerWatchdogStops{0};
  uint64_t m_backendWatchdogStops{0};
  WatchdogReason m_lastWatchdogReason{WatchdogReason::None};
  std::atomic<int64_t> m_lastUpdateSteadyNs{0};
  bool m_backendWatchdogStopsValid{false};
  bool m_controllerActive{false};
  bool m_hasUpdate{false};
  rclcpp::Subscription<onrobot_gripper_msgs::msg::RealtimeCommand>::SharedPtr
      m_subscription;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_stopService;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_stopStatusService;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      onrobot_gripper_msgs::msg::RealtimeState>>
      m_statePublisher;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      m_diagnosticPublisher;
  rclcpp::TimerBase::SharedPtr m_diagnosticTimer;
  std::mutex m_diagnosticMutex;
  realtime_tools::RealtimeThreadSafeBox<DiagnosticSnapshot> m_diagnosticBox;
  rclcpp::Time m_lastStatePublish;
  /// @endcond
};

} // namespace onrobot_gripper_controllers
