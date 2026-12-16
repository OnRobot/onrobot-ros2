#pragma once
#include <onrobot_gripper_msgs/fault_recovery_protocol.hpp>

#include "onrobot_gripper_hardware/command_sequence.hpp"
#include "onrobot_gripper_hardware/command_stop_gate.hpp"
#include "onrobot_gripper_hardware/internal_grip_command.hpp"
#include "onrobot_gripper_hardware/realtime_rejection.hpp"

#include <chrono>
#include <cstdint>
#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/macros.hpp>

#include <onrobot_tool_api/parallel_gripper_session.hpp>
#include <onrobot_gripper_msgs/diagnostic_interfaces.hpp>

#include "onrobot_gripper_hardware/gripper_semantics.hpp"

namespace onrobot_gripper_hardware {

/// @brief Standard ros2_control hardware adapter for one OnRobot 2FG gripper.
///
/// `grip_stroke` is the opening at the fingers for the configured finger profile.
/// The position of `finger_stroke` is one finger's travel for URDF and USD
/// visualization; this joint only reports state. Its separate measured-position
/// interfaces report the total raw mechanism stroke, independent of the finger
/// profile. ParallelGripperSession handles device communication and control modes.
class OnRobotGripperSystem final : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(OnRobotGripperSystem)

  ~OnRobotGripperSystem() override;

  /// @brief Validate the 2FG model, hardware parameters and joint declarations.
  ///
  /// Reads configuration from the supplied hardware description without
  /// connecting to the device. Returns ERROR for an unsupported model or
  /// invalid configuration.
  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams &i_params)
      override;

  /// @brief Expose configured task, physical-joint and device state interfaces.
  ///
  /// Task aperture and finger travel use metres. Raw mechanism measurements
  /// remain separate from the visual finger joint; consumers must check
  /// validity flags.
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override;

  /// @brief Expose shared motion, Stop and recovery command handles.
  ///
  /// Only configured optional interfaces are exported. Shared handles allow an
  /// action cancellation to pass Stop while the controller owns the joint.
  std::vector<hardware_interface::CommandInterface::SharedPtr>
  on_export_command_interfaces() override;
  hardware_interface::return_type perform_command_mode_switch(
      const std::vector<std::string> &start,
      const std::vector<std::string> &stop) override;

  /// @brief Connect the Tool API session and check the initial 2FG state.
  ///
  /// Applies transport, cycle timing and supply-power settings. This lifecycle
  /// call performs device communication. Returns ERROR for pending recovery,
  /// connection failure or invalid initial state.
  hardware_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &i_previousState) override;

  /// @brief Activate the session and initialize targets from measured position.
  ///
  /// Requires a configured session and no pending recovery. Returns ERROR if
  /// activation or the initial state check fails. Earlier targets are not sent
  /// again.
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &i_previousState) override;

  /// @brief Request Stop and shut down the session worker.
  ///
  /// Waits for worker shutdown and retains any recovery result. Returns ERROR
  /// if a pending recovery result cannot be read and finalized.
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &i_previousState) override;

  /// @brief Copy the session snapshot into ROS state interfaces.
  ///
  /// Updates validity, kinematics and recovery state without device I/O in this
  /// call. Returns ERROR if no session exists. An OK return does not make an
  /// invalid or stale measurement usable.
  hardware_interface::return_type
  read(const rclcpp::Time &i_time, const rclcpp::Duration &i_period) override;

  /// @brief Queue motion, Stop or recovery through the Tool API session.
  ///
  /// Does not wait for the command lock or perform device I/O. A busy lock
  /// defers work to a later cycle. An OK return does not confirm device
  /// acceptance or completed motion; inspect the state interfaces.
  hardware_interface::return_type
  write(const rclcpp::Time &i_time, const rclcpp::Duration &i_period) override;

  /// @cond INTERNAL
private:
  onrobot_gripper_msgs::recovery::State recovery_state_;
  bool recovery_lifecycle_active_{false};
  onrobot::ParallelGripperRecoveryState m_cachedRecovery{};
  uint64_t m_recoverySdkSequence{0};
  CommandStopGate command_stop_gate_;
  ConventionalCommandClaim conventional_claim_;
  InternalGripCommand internal_grip_command_;
  bool has_command_interface(const std::string &i_name) const;
  bool has_state_interface(const std::string &i_name) const;
  bool has_state_interface(const hardware_interface::ComponentInfo &i_joint,
                           const std::string &i_name) const;
  bool parse_parameters();
  bool apply_snapshot(const onrobot::ParallelGripperState &i_image);
  void reset_read_cache();

  hardware_interface::HardwareInfo m_info;
  std::unique_ptr<onrobot::ParallelGripperSession> m_session;
  std::optional<onrobot::FingerConfigurationRequest> m_requestedFingers;
  uint64_t m_loggedFingerConfigurationAttempt{0};
  std::unique_ptr<GripperKinematics> m_kinematics;
  onrobot::ParallelGripperState m_cachedState{};
  onrobot::ParallelGripperContactState m_cachedContacts{};
  // ContactSpans::SOURCE_DEVICE_COMPENSATED; exported only by the real backend.
  double m_contactSpanSource{1.0};
  double m_internalSpanState{0.0};
  double m_internalSpanValidState{0.0};
  double m_internalLimitsValidState{0.0};
  double m_minimumInternalSpanState{0.0};
  double m_maximumInternalSpanState{0.0};
  onrobot::ParallelGripperIdentity m_cachedIdentity{};
  std::optional<onrobot::ConventionalVelocityCalibration> m_cachedVelocityCalibration;
  RealtimeRejection m_realtimeRejection;

  onrobot::Model m_model{onrobot::Model::TwoFG7};
  onrobot::ModbusConfig m_connection;
  onrobot::Timeout m_transportTimeout{};
  std::string m_jointName{"grip_stroke"};
  std::string m_fingerJointName{"finger_stroke"};
  double m_fingerJointUpperM{0.019};
  double m_rawLinearMinimumMm{1.0};
  double m_rawLinearMaximumMm{39.0};
  double m_defaultForceN{20.0};
  double m_speedPercent{50.0};
  std::optional<uint16_t> m_supplyPowerW{48U};
  std::chrono::milliseconds m_pollPeriod{20};
  std::chrono::microseconds m_realtimePeriod{2000};
  std::chrono::milliseconds m_realtimeTimeout{100};
  uint32_t m_maximumConsecutiveFailures{3};

  double m_positionCommand{0.0};
  double m_effortCommand{0.0};
  double m_positionState{0.0};
  double m_velocityState{0.0};
  double m_effortState{0.0};
  double m_fingerPositionState{0.0};
  double m_fingerVelocityState{0.0};
  double m_mechanismMeasuredPositionState{0.0};
  double m_mechanismMeasuredVelocityState{0.0};
  double m_mechanismPositionValidState{0.0};
  double m_mechanismVelocityValidState{0.0};
  double m_taskPositionValidState{0.0};
  double m_minimumTaskApertureState{0.0};
  double m_maximumTaskApertureState{0.0};
  double m_forceValidState{0.0};
  double m_busyState{0.0};
  double m_gripDetectedState{0.0};
  double m_sessionActiveModeState{0.0};
  double m_connectionState{1.0};
  double m_sessionFaultedState{0.0};
  double m_faultCodeState{0.0};
  double m_firmwareQualificationState{0.0};
  double m_realtimeForceControlAvailable{0.0};
  double m_sampleSequenceState{0.0};
  double m_sampleAgeState{0.0};
  double m_requestedCommandSequenceState{0.0};
  double m_appliedCommandSequenceState{0.0};
  double m_successfulCyclesState{0.0};
  double m_failedCyclesState{0.0};
  double m_missedDeadlinesState{0.0};
  double m_watchdogStopsState{0.0};
  double m_reconnectsState{0.0};
  double m_lastCycleDurationState{0.0};
  double m_faultRecoverySequenceAckState{0.0};
  double m_faultRecoveryAdmissionState{0.0};
  std::array<double, onrobot_gripper_msgs::kDiagnosticInterfaceCount>
      m_diagnosticStates{};
  double m_realtimeModeCommand{0.0};
  double m_realtimeTaskPositionCommand{0.0};
  double m_realtimeTaskVelocityCommand{0.0};
  double m_realtimeForceCommand{0.0};
  double m_realtimeSequenceCommand{0.0};
  double m_faultRecoverySequenceCommand{0.0};
  double m_stopSequenceCommand{0.0};
  double m_conventionalSequenceCommand{0.0};
  double m_conventionalSpeedPercentCommand{50.0};
  bool m_forceConventionalCommand{false};
  bool m_hasEffortCommand{false};
  bool m_hasFingerJoint{false};
  double m_lastTaskPositionM{0.0};
  std::chrono::steady_clock::time_point m_lastReceivedAt{};
  uint64_t m_lastSampleSequence{0};
  double m_lastSentPositionM{0.0};
  double m_lastSentEffortN{0.0};
  bool m_commandSent{false};
  bool m_hasRejectedCommand{false};
  double m_lastRejectedPositionM{0.0};
  uint64_t m_lastRealtimeSequence{0};
  uint64_t m_lastFaultRecoverySequence{0};
  uint64_t m_pendingStopSessionSequence{0};
  uint64_t m_pendingRealtimeStopToken{0};
  double m_realtimeStopAck{0};
  double m_retiredPositionCommand{0.0};
  bool m_recoveryPending{false};
  bool m_conventionalRecoveryGate{false};
  bool m_stopPending{false};
  /// @endcond
};

} // namespace onrobot_gripper_hardware
