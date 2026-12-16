#include "onrobot_gripper_hardware/task_resources.hpp"
#include "onrobot_gripper_hardware/onrobot_rg_system.hpp"
#include "onrobot_gripper_hardware/recovery_support.hpp"
#include "onrobot_gripper_hardware/identity_state.hpp"
#include "onrobot_gripper_hardware/finger_configuration.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "onrobot_gripper_hardware/command_sequence.hpp"
#include "onrobot_gripper_hardware/rg2ft_kinematics.hpp"
#include "rg2ft_imu_feedback.hpp"
#include "rg2ft_sensor_feedback.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <onrobot_gripper_msgs/msg/rg2_ft_sensor_settings.hpp>
#include <onrobot_tool_api/build_info.hpp>
#include <random>

namespace onrobot_gripper_hardware {
namespace {

constexpr char kRealtimeMode[] = "realtime_mode";
constexpr char kRealtimeTaskPosition[] = "realtime_task_position";
constexpr char kRealtimeMechanismAngularVelocity[] =
    "realtime_mechanism_angular_velocity";
constexpr char kRealtimeForce[] = "realtime_force";
constexpr char kRealtimeSequence[] = "realtime_command_sequence";
constexpr char kFaultRecoverySequence[] = "fault_recovery_command_sequence";
constexpr char kStopSequence[] = "stop_command_sequence";
constexpr char kConventionalSequence[] = "conventional_command_sequence";

std::string parameter(const hardware_interface::HardwareInfo &i_info,
                      const std::string &i_name,
                      const std::string &i_fallback) {
  const auto item = i_info.hardware_parameters.find(i_name);
  return item == i_info.hardware_parameters.end() ? i_fallback : item->second;
}

double number(const hardware_interface::HardwareInfo &i_info,
              const std::string &i_name, double i_fallback) {
  const auto text = parameter(i_info, i_name, std::to_string(i_fallback));
  size_t consumed = 0;
  const double value = std::stod(text, &consumed);
  if (consumed != text.size() || !std::isfinite(value)) {
    throw std::invalid_argument(i_name + " must be finite");
  }
  return value;
}

int integer(const hardware_interface::HardwareInfo &i_info,
            const std::string &i_name, int i_fallback) {
  const auto text = parameter(i_info, i_name, std::to_string(i_fallback));
  size_t consumed = 0;
  const long value = std::stol(text, &consumed);
  if (consumed != text.size() || value < std::numeric_limits<int>::min() ||
      value > std::numeric_limits<int>::max()) {
    throw std::invalid_argument(i_name + " must be an integer");
  }
  return static_cast<int>(value);
}

void setNan(double &o_value) {
  o_value = std::numeric_limits<double>::quiet_NaN();
}

using DiagnosticInterface = onrobot_gripper_msgs::DiagnosticInterface;

void resetDiagnostics(
    std::array<double, onrobot_gripper_msgs::kDiagnosticInterfaceCount> &o_values) {
  for (double &value : o_values) {
    setNan(value);
  }
  o_values[diagnosticIndex(DiagnosticInterface::StatusValid)] = 0.0;
  o_values[diagnosticIndex(DiagnosticInterface::IdentityValid)] = 0.0;
}

double connectionState(const onrobot::ParallelGripperState &i_image) {
  switch (i_image.session_state) {
  case onrobot::SessionState::Configured:
    return 1.0; // GripperState::CONNECTION_DISCONNECTED
  case onrobot::SessionState::Active:
    return i_image.active_mode == onrobot::ParallelControlMode::Idle ? 3.0
                                                                     : 4.0;
  case onrobot::SessionState::Recovering:
    return 5.0;
  case onrobot::SessionState::Faulted:
    return 6.0;
  }
  return 0.0;
}

} // namespace

OnRobotRgSystem::~OnRobotRgSystem() {
  m_rg2ftTelemetryTimer.reset();
  m_rg2ftSettingsServices = {};
  m_rg2ftOffsetService.reset();
  if (m_session) {
    m_session->stop();
    m_session->deactivate();
  }
}

// This timer only copies the existing session. It performs no device I/O and
// runs on the hardware node executor, outside the controller read/write cycle.
void OnRobotRgSystem::startRg2FtTelemetry() {
  const auto node = get_node();
  if (!node) throw std::runtime_error("RG2-FT telemetry requires the hardware ROS node");
  using Message = onrobot_gripper_msgs::msg::Rg2FtImuState;
  auto publisher = node->create_publisher<Message>("rg2ft/imu_state", rclcpp::SensorDataQoS());
  auto sensor_publisher = node->create_publisher<onrobot_gripper_msgs::msg::Rg2FtState>(
      "rg2ft/state", rclcpp::SensorDataQoS());
  auto settings_publisher = node->create_publisher<onrobot_gripper_msgs::msg::Rg2FtSensorSettings>(
      "rg2ft/sensor_settings", rclcpp::SensorDataQoS());
  std::array<rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr, 2> wrench_publishers = {
      node->create_publisher<geometry_msgs::msg::WrenchStamped>("rg2ft/left_force_torque", rclcpp::SensorDataQoS()),
      node->create_publisher<geometry_msgs::msg::WrenchStamped>("rg2ft/right_force_torque", rclcpp::SensorDataQoS())};
  auto diagnostics = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
  auto sensors = std::make_shared<Rg2FtSensorFeedback>();
  using SteadyClock = std::chrono::steady_clock;
  struct Timing {
    SteadyClock::time_point last_response{}, next_status{}, next_diagnostics{};
  };
  auto timing = std::make_shared<Timing>();
  const auto prefix = parameter(m_info, "prefix", "");
  const auto poll_period = m_pollPeriod;
  const auto connection_timeout = std::get<onrobot::TcpConfig>(m_connection).timeout;
  const auto capture_id = std::to_string(std::random_device{}()) + "-" + std::to_string(std::random_device{}());
  std::weak_ptr<onrobot::ParallelGripperSession> weak_session = m_session;
  std::weak_ptr<rclcpp::Node> weak_node = node;
  using Trigger = std_srvs::srv::Trigger;
  struct Pending {
    std::weak_ptr<rclcpp::Service<Trigger>> service;
    std::shared_ptr<rmw_request_id_t> header;
    uint64_t sequence{0};
  };
  auto pending = std::make_shared<Pending>();
  using Offsets = onrobot_gripper_msgs::srv::SetRg2FtProximityOffsets;
  struct PendingOffsets {
    std::weak_ptr<rclcpp::Service<Offsets>> service;
    std::shared_ptr<rmw_request_id_t> header;
    uint64_t sequence{0};
  };
  auto pending_offsets = std::make_shared<PendingOffsets>();
  const bool enable_settings = parameter(m_info, "enable_sensor_settings", "false") == "true";
  m_rg2ftOffsetService = node->create_service<Offsets>("rg2ft/set_proximity_offsets",
      [weak_session, pending_offsets, pending, enable_settings](
          std::shared_ptr<rclcpp::Service<Offsets>> service,
          std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Offsets::Request> request) {
        Offsets::Response response;
        auto session = weak_session.lock();
        if (!enable_settings) response.message = "Start with enable_sensor_settings:=true to apply proximity offsets";
        else if (!session) response.message = "Motion session is unavailable";
        else if (pending->sequence || pending_offsets->sequence) response.message = "Another sensor settings request is pending";
        else {
          uint64_t sequence = 0;
          const auto admission = session->tryRg2FtProximityOffsets(
              request->left_offset_m * 1000.0, request->right_offset_m * 1000.0, sequence);
          if (admission == onrobot::CommandAdmission::Accepted) {
            *pending_offsets = {service, header, sequence};
            return;
          }
          response.message = admission == onrobot::CommandAdmission::Busy ?
              "Press Stop and wait for idle before saving offsets" :
              "Requires an active idle gripper and finite offsets within 0-3.2767 m";
        }
        service->send_response(*header, response);
      });
  for (size_t i = 0; i < 2; ++i) {
    m_rg2ftSettingsServices[i] = node->create_service<Trigger>(
        i == 0 ? "rg2ft/zero_force_torque" : "rg2ft/unzero_force_torque",
        [weak_session, pending, pending_offsets, enable_settings, zero = i == 0](
            std::shared_ptr<rclcpp::Service<Trigger>> service,
            std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Trigger::Request>) {
          Trigger::Response response;
          auto session = weak_session.lock();
          if (!enable_settings) response.message = "Start with enable_sensor_settings:=true to allow explicit zero/unzero";
          else if (!session) response.message = "Motion session is unavailable";
          else if (pending->sequence || pending_offsets->sequence) response.message = "Another sensor settings request is pending";
          else {
            uint64_t sequence = 0;
            const auto admission = session->tryRg2FtForceTorqueBias(zero, sequence);
            if (admission == onrobot::CommandAdmission::Accepted) {
              *pending = {service, header, sequence};
              return; // Timer sends the result; the executor never waits on I/O.
            }
            response.message = admission == onrobot::CommandAdmission::Busy ?
                "Stop motion first and wait for idle; another operation may be pending" :
                "Requires an active stationary gripper, no detected grip and fresh healthy F/T channels";
          }
          service->send_response(*header, response);
        });
  }
  auto tracker = std::make_shared<Rg2FtImuFeedback>();
  const auto timeout = m_rg2ftOptions.motion_feedback_timeout;
  const auto faulted = std::make_shared<bool>(false);
  const auto period = m_realtimePeriod;
  // The SDK worker and ROS executor run independently. Check the cache twice per
  // exchange so their phases do not routinely hide a fresh fingertip measurement.
  m_rg2ftTelemetryTimer = node->create_wall_timer(period / 2,
      [weak_session, weak_node, publisher, tracker, timeout, faulted, sensors, sensor_publisher,
       wrench_publishers, diagnostics, timing, prefix, poll_period, connection_timeout, capture_id, pending,
       pending_offsets, settings_publisher, enable_settings, period]() {
    const auto session = weak_session.lock();
    const auto node = weak_node.lock();
    if (!session || !node) return;
    onrobot::ParallelGripperState motion;
    onrobot::Rg2FtFeedback ft;
    const bool have_snapshot = session->trySnapshot(motion, ft);
    const auto now = SteadyClock::now();
    const bool new_response = have_snapshot && ft.sensors.received_at != timing->last_response;
    if (!new_response && now < timing->next_status) return;
    if (new_response) timing->last_response = ft.sensors.received_at;
    // Keep reporting status and completing services even if device replies stop.
    timing->next_status = now + (new_response ? 2 * period : period);
    onrobot::Rg2FtSettingsState settings;
    const bool have_result = session->tryRg2FtSettingsState(settings);
    if (have_result && pending_offsets->sequence && settings.result_sequence == pending_offsets->sequence) {
      if (auto service = pending_offsets->service.lock()) {
        Offsets::Response response;
        response.success = settings.succeeded;
        response.message = settings.succeeded ? "Both proximity offsets applied and confirmed" :
            settings.write_attempted ? "Offset change was not confirmed; check readback before trying again" :
            "Offset change stopped before writing; press Stop and wait for idle";
        try { service->send_response(*pending_offsets->header, response); }
        catch (const std::exception &) { RCLCPP_WARN(node->get_logger(), "Could not deliver offset response; operation will not be retried"); }
      }
      *pending_offsets = {};
    }
    onrobot_gripper_msgs::msg::Rg2FtSensorSettings configuration;
    configuration.header.stamp = node->now();
    configuration.capture_id = capture_id;
    configuration.write_enabled = enable_settings;
    configuration.operation_pending = pending->sequence || pending_offsets->sequence ||
        !have_result || settings.active_sequence != 0;
    onrobot::Rg2FtSensorSettings readback;
    configuration.available = session->tryRg2FtSensorSettings(readback);
    configuration.readback_age_s = configuration.available ?
        std::chrono::duration<double>(std::chrono::steady_clock::now() - readback.received_at).count() :
        std::numeric_limits<double>::quiet_NaN();
    configuration.left_proximity_offset_m = configuration.available ?
        readback.left_proximity_offset_mm * 0.001 : std::numeric_limits<double>::quiet_NaN();
    configuration.right_proximity_offset_m = configuration.available ?
        readback.right_proximity_offset_mm * 0.001 : std::numeric_limits<double>::quiet_NaN();
    settings_publisher->publish(configuration);
    if (have_result && pending->sequence &&
        settings.result_sequence == pending->sequence) {
      if (auto service = pending->service.lock()) {
        Trigger::Response response;
        response.success = settings.succeeded;
        if (settings.succeeded) {
          response.message = "Confirmed left bias setting and subsequent healthy updates on both F/T channels";
        } else {
          response.message = settings.result_code == onrobot::ErrorCode::Cancelled ?
              "Sensor settings interrupted by Stop or shutdown" :
              settings.result_code == onrobot::ErrorCode::Busy ? "Gripper moved or became busy during sensor settings" :
              settings.result_code == onrobot::ErrorCode::Timeout ? "Sensor settings confirmation timed out" :
              "Sensor settings failed: feedback or communication unavailable";
          response.message += settings.write_attempted ?
              "; outcome unconfirmed. Explicit zero/unzero is required before using F/T readings" :
              "; no setting changed";
        }
        try { service->send_response(*pending->header, response); }
        catch (const std::exception &) { RCLCPP_WARN(node->get_logger(), "Could not deliver settings response; operation will not be retried"); }
      }
      *pending = {};
    }
    if (!have_snapshot) return;
    auto out = tracker->observe(motion, ft, std::chrono::steady_clock::now(), timeout);
    const auto ros_now = node->now();
    out.header.stamp = ros_now;
    if (std::isfinite(out.response_age_s) && out.response_age_s >= 0 &&
        ros_now.seconds() > out.response_age_s)
      out.received_time = ros_now - rclcpp::Duration::from_seconds(out.response_age_s);
    publisher->publish(out);
    const auto steady_now = std::chrono::steady_clock::now();
    auto state = sensors->observe(motion, ft, steady_now, ros_now, prefix);
    state.capture_id = capture_id;
    state.sdk_build_identity = onrobot::buildIdentity();
    state.collector_version = HARDWARE_VERSION;
    state.messages_version = MESSAGES_VERSION;
    state.poll_period_ms = poll_period.count();
    state.publish_period_ms = std::chrono::round<std::chrono::milliseconds>(period).count();
    state.connect_timeout_ms = connection_timeout.connect_ms;
    state.read_timeout_ms = connection_timeout.read_ms;
    state.mechanics_usable = state.mechanics_usable && std::isfinite(out.response_age_s) &&
        out.response_age_s >= 0 && out.response_age_s < std::chrono::duration<double>(timeout).count();
    sensor_publisher->publish(state);
    for (size_t i = 0; i < wrench_publishers.size(); ++i)
      if (sensors->wrenches[i]) wrench_publishers[i]->publish(*sensors->wrenches[i]);
    if (steady_now >= timing->next_diagnostics) {
      diagnostic_msgs::msg::DiagnosticArray report;
      report.header.stamp = ros_now;
      using Status = diagnostic_msgs::msg::DiagnosticStatus;
      const std::array<const onrobot_gripper_msgs::msg::Rg2FtSensorHealth *, 4> health = {
          &state.left_force_torque.health, &state.right_force_torque.health,
          &state.left_proximity.health, &state.right_proximity.health};
      const std::array<const char *, 4> names = {"left_force_torque", "right_force_torque", "left_proximity", "right_proximity"};
      for (size_t i = 0; i < health.size(); ++i) {
        const auto &h = *health[i];
        Status s;
        const std::string ns = node->get_namespace();
        s.name = (ns == "/" ? ns : ns + "/") + "rg2ft/" + names[i];
        s.hardware_id = "RG2-FT";
        s.level = !h.observed ? Status::STALE : !h.valid ? Status::ERROR :
            !h.usable ? Status::STALE : h.warning ? Status::WARN : Status::OK;
        s.message = !h.observed ? "No sample" : !h.valid ? "Sensor unavailable or faulted" :
            !h.usable ? "Stale or unestablished update" : h.warning ? "Sensor warning" : "Receiving";
        diagnostic_msgs::msg::KeyValue value;
        value.key = "status"; value.value = std::to_string(h.status); s.values.push_back(value);
        value.key = "accepted_update_age_s"; value.value = std::to_string(h.accepted_update_age_s); s.values.push_back(value);
        report.status.push_back(s);
      }
      diagnostics->publish(report);
      timing->next_diagnostics = steady_now + std::chrono::seconds(1);
    }
    const bool failed = motion.session_state == onrobot::SessionState::Faulted;
    if (failed && !*faulted) {
      // The dedicated SDK's semantic errors contain no register map details.
      const auto failure = session->snapshot();
      RCLCPP_ERROR(node->get_logger(), "%s. Motion stopped; restore feedback and call recovery_controller/recover",
                   failure.last_error.c_str());
    }
    *faulted = failed;
  });
}

hardware_interface::CallbackReturn OnRobotRgSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &i_params) {
  if (hardware_interface::SystemInterface::on_init(i_params) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  m_info = i_params.hardware_info;
  recovery_state_.values[onrobot_gripper_msgs::recovery::SafetyRequired] = 1;
  if (m_info.is_async) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                 "Recovery protocol requires synchronous hardware read/update/write");
    return hardware_interface::CallbackReturn::ERROR;
  }
  const hardware_interface::ComponentInfo *aperture = nullptr;
  try {
    const auto resources = taskResources(m_info, "grip_stroke",
        parameter(m_info, "model", "rg2") == "rg2ft"
            ? "right_outer_proximal_finger_joint" : "finger_joint", false);
    aperture = &resources.task;
    m_apertureJointName = aperture->name;
    conventional_claim_.configure(m_apertureJointName);
    m_realtimeSequenceInterface = m_apertureJointName + "/" + kRealtimeSequence;
    m_hasVisualJoint = resources.physical != nullptr;
    if (m_hasVisualJoint) m_visualJointName = resources.physical->name;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"), "%s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  m_hasEffortCommand = hasCommand(*aperture, hardware_interface::HW_IF_EFFORT);
  setNan(m_positionState);
  setNan(m_velocityState);
  setNan(m_fingerAngleState);
  setNan(m_fingerVelocityState);
  setNan(m_effortState);
  setNan(m_measuredAngularPositionState);
  setNan(m_measuredAngularVelocityState);
  setNan(m_realtimeModeCommand);
  setNan(m_realtimeTaskPositionCommand);
  setNan(m_realtimeMechanismAngularVelocityCommand);
  setNan(m_realtimeForceCommand);
  setNan(m_realtimeSequenceCommand);
  setNan(m_faultRecoverySequenceCommand);
  m_faultRecoverySequenceAckState = 0.0;
  m_faultRecoveryAdmissionState = 0.0;
  setNan(m_stopSequenceCommand);
  resetDiagnostics(m_diagnosticStates);
  try {
    parseParameters();
  } catch (const std::exception &i_error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                 "Invalid RG parameters: %s", i_error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OnRobotRgSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  for (const auto &joint : m_info.gpios) {
    if (joint.name != m_apertureJointName) continue;
    for (std::size_t i = 0; i < onrobot_gripper_msgs::recovery::Count; ++i) {
      const auto name = onrobot_gripper_msgs::recovery::names[i];
      if (hasState(joint, name)) interfaces.emplace_back(joint.name, name, &recovery_state_.values[i]);
    }
  }
  interfaces.emplace_back(m_apertureJointName,
                          hardware_interface::HW_IF_POSITION, &m_positionState);
  const auto aperture = std::find_if(
      m_info.gpios.begin(), m_info.gpios.end(),
      [this](const auto &joint) { return joint.name == m_apertureJointName; });
  if (aperture != m_info.gpios.end() &&
      hasState(*aperture, hardware_interface::HW_IF_VELOCITY)) {
    interfaces.emplace_back(m_apertureJointName,
                            hardware_interface::HW_IF_VELOCITY,
                            &m_velocityState);
  }
  if (aperture != m_info.gpios.end() &&
      hasState(*aperture, hardware_interface::HW_IF_EFFORT)) {
    interfaces.emplace_back(m_apertureJointName,
                            hardware_interface::HW_IF_EFFORT, &m_effortState);
  }
  if (aperture != m_info.gpios.end() &&
      hasState(*aperture, "task_position_valid")) {
    interfaces.emplace_back(m_apertureJointName, "task_position_valid",
                            &m_taskPositionValidState);
    interfaces.emplace_back(m_apertureJointName, "force_valid",
                            &m_forceValidState);
    interfaces.emplace_back(m_apertureJointName, "busy", &m_busyState);
    interfaces.emplace_back(m_apertureJointName, "grip_detected",
                            &m_gripDetectedState);
    interfaces.emplace_back(m_apertureJointName, "safety_status_valid",
                            &m_safetyStatusValidState);
    interfaces.emplace_back(m_apertureJointName, "safety_1_pushed",
                            &m_safety1PushedState);
    interfaces.emplace_back(m_apertureJointName, "safety_1_triggered",
                            &m_safety1TriggeredState);
    interfaces.emplace_back(m_apertureJointName, "safety_2_pushed",
                            &m_safety2PushedState);
    interfaces.emplace_back(m_apertureJointName, "safety_2_triggered",
                            &m_safety2TriggeredState);
    interfaces.emplace_back(m_apertureJointName, "safety_dc_error",
                            &m_safetyDcErrorState);
    interfaces.emplace_back(m_apertureJointName, "active_mode",
                            &m_activeModeState);
    interfaces.emplace_back(m_apertureJointName, "connection_state",
                            &m_connectionState);
    interfaces.emplace_back(m_apertureJointName, "faulted", &m_faultedState);
    interfaces.emplace_back(m_apertureJointName, "fault_code",
                            &m_faultCodeState);
    if (hasState(*aperture, "firmware_qualification")) {
      interfaces.emplace_back(m_apertureJointName, "firmware_qualification",
                              &m_firmwareQualificationState);
    }
    interfaces.emplace_back(m_apertureJointName, "sample_sequence",
                            &m_sampleSequenceState);
    interfaces.emplace_back(m_apertureJointName, "sample_age",
                            &m_sampleAgeState);
    interfaces.emplace_back(m_apertureJointName, "requested_command_sequence",
                            &m_requestedCommandSequenceState);
    if (hasState(*aperture, "realtime_stop_ack_sequence")) {
      interfaces.emplace_back(m_apertureJointName, "realtime_stop_ack_sequence", &m_realtimeStopAck);
    }
    interfaces.emplace_back(m_apertureJointName, "applied_command_sequence",
                            &m_appliedCommandSequenceState);
    interfaces.emplace_back(m_apertureJointName, "successful_cycles",
                            &m_successfulCyclesState);
    interfaces.emplace_back(m_apertureJointName, "failed_cycles",
                            &m_failedCyclesState);
    interfaces.emplace_back(m_apertureJointName, "missed_deadlines",
                            &m_missedDeadlinesState);
    interfaces.emplace_back(m_apertureJointName, "watchdog_stops",
                            &m_watchdogStopsState);
    interfaces.emplace_back(m_apertureJointName, "reconnects",
                            &m_reconnectsState);
    if (hasState(*aperture, "fault_recovery_command_sequence_ack")) {
      interfaces.emplace_back(m_apertureJointName,
                              "fault_recovery_command_sequence_ack",
                              &m_faultRecoverySequenceAckState);
    }
    if (hasState(*aperture, "fault_recovery_command_admission")) {
      interfaces.emplace_back(m_apertureJointName,
                              "fault_recovery_command_admission",
                              &m_faultRecoveryAdmissionState);
    }
    interfaces.emplace_back(m_apertureJointName, "last_cycle_duration",
                            &m_lastCycleDurationState);
  }
  if (aperture != m_info.gpios.end() &&
      hasState(*aperture, "minimum_task_aperture")) {
    interfaces.emplace_back(m_apertureJointName, "minimum_task_aperture",
                            &m_minimumTaskApertureState);
    interfaces.emplace_back(m_apertureJointName, "maximum_task_aperture",
                            &m_maximumTaskApertureState);
  }
  if (aperture != m_info.gpios.end()) {
    for (std::size_t index = 0;
         index < onrobot_gripper_msgs::kDiagnosticInterfaceCount; ++index) {
      if (hasState(*aperture,
                   onrobot_gripper_msgs::kDiagnosticInterfaceNames[index])) {
        interfaces.emplace_back(
            m_apertureJointName,
            onrobot_gripper_msgs::kDiagnosticInterfaceNames[index],
            &m_diagnosticStates[index]);
      }
    }
  }
  if (m_hasVisualJoint) {
    interfaces.emplace_back(m_visualJointName,
                            hardware_interface::HW_IF_POSITION,
                            &m_fingerAngleState);
    const auto visual = std::find_if(
        m_info.joints.begin(), m_info.joints.end(),
        [this](const auto &joint) { return joint.name == m_visualJointName; });
    if (visual != m_info.joints.end() &&
        hasState(*visual, hardware_interface::HW_IF_VELOCITY)) {
      interfaces.emplace_back(m_visualJointName,
                              hardware_interface::HW_IF_VELOCITY,
                              &m_fingerVelocityState);
    }
    if (visual != m_info.joints.end() &&
        hasState(*visual, "measured_angular_position")) {
      interfaces.emplace_back(m_visualJointName, "measured_angular_position",
                              &m_measuredAngularPositionState);
      interfaces.emplace_back(m_visualJointName, "measured_angular_velocity",
                              &m_measuredAngularVelocityState);
      interfaces.emplace_back(m_visualJointName, "position_valid",
                              &m_mechanismAngularPositionValidState);
      interfaces.emplace_back(m_visualJointName, "velocity_valid",
                              &m_mechanismAngularVelocityValidState);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
OnRobotRgSystem::on_export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  const auto aperture = std::find_if(
      m_info.gpios.begin(), m_info.gpios.end(),
      [this](const auto &joint) { return joint.name == m_apertureJointName; });
  interfaces.emplace_back(m_apertureJointName,
                          hardware_interface::HW_IF_POSITION,
                          &m_positionCommand);
  if (m_hasEffortCommand) {
    interfaces.emplace_back(m_apertureJointName,
                            hardware_interface::HW_IF_EFFORT, &m_effortCommand);
  }
  if (aperture != m_info.gpios.end() && hasCommand(*aperture, kRealtimeMode)) {
    interfaces.emplace_back(m_apertureJointName, kRealtimeMode,
                            &m_realtimeModeCommand);
    interfaces.emplace_back(m_apertureJointName, kRealtimeTaskPosition,
                            &m_realtimeTaskPositionCommand);
    interfaces.emplace_back(m_apertureJointName,
                            kRealtimeMechanismAngularVelocity,
                            &m_realtimeMechanismAngularVelocityCommand);
    interfaces.emplace_back(m_apertureJointName, kRealtimeForce,
                            &m_realtimeForceCommand);
    interfaces.emplace_back(m_apertureJointName, kRealtimeSequence,
                            &m_realtimeSequenceCommand);
  }
  if (aperture != m_info.gpios.end() &&
      hasCommand(*aperture, kFaultRecoverySequence)) {
    interfaces.emplace_back(m_apertureJointName, kFaultRecoverySequence,
                            &m_faultRecoverySequenceCommand);
  }
  if (aperture != m_info.gpios.end() && hasCommand(*aperture, kStopSequence)) {
    interfaces.emplace_back(m_apertureJointName, kStopSequence,
                            &m_stopSequenceCommand);
  }
  if (aperture != m_info.gpios.end() &&
      hasCommand(*aperture, kConventionalSequence)) {
    interfaces.emplace_back(m_apertureJointName, kConventionalSequence,
                            &m_conventionalSequenceCommand);
  }
  return command_stop_gate_.export_interfaces(std::move(interfaces));
}

hardware_interface::return_type OnRobotRgSystem::perform_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &stop) {
  const bool startRealtime =
      std::find(start.begin(), start.end(), m_realtimeSequenceInterface) != start.end();
  const bool stopRealtime =
      std::find(stop.begin(), stop.end(), m_realtimeSequenceInterface) != stop.end();
  if (startRealtime && !m_realtimeClaimed && m_session && !m_recoveryPending &&
      m_pendingStopSessionSequence == 0 &&
      m_lastConventionalSessionSequence > m_cachedState.applied_command_sequence) {
    // Supersede a conventional request still queued for the SDK worker. An
    // exchange already on the wire cannot be recalled. Never grant the new
    // claim until Stop is admitted; on contention the caller can retry.
    auto stopLock = command_stop_gate_.try_lock();
    uint64_t fence = 0;
    if (!stopLock.owns_lock() || m_session->tryStop(fence) != onrobot::CommandAdmission::Accepted) {
      return hardware_interface::return_type::ERROR;
    }
    m_pendingStopSessionSequence = fence;
    m_stopPending = true;
    // Only the deactivation Stop already present under this lock shares the
    // fence. A later explicit Stop must keep its own identity.
    uint64_t token = 0;
    if (decodeCommandSequence(m_stopSequenceCommand, token)) setNan(m_stopSequenceCommand);
  }
  if (startRealtime || stopRealtime) m_realtimeClaimed = startRealtime;

  const bool conventionalSwitch = conventional_claim_.perform_switch(start, stop);
  if (conventionalSwitch) {
    if (std::isfinite(m_positionState)) {
      m_positionCommand = m_positionState;
    }
    m_effortCommand = 0.0;
  }
  if (conventionalSwitch || (stopRealtime && !startRealtime)) {
    // Both controllers share position. Its retained value is not a new grip.
    // Leave any pending Stop for write() to process.
    m_retiredPositionCommand = m_positionCommand;
    m_conventionalRecoveryGate = true;
    m_commandSent = false;  // A new owner may return to a previous goal.
    m_forceConventionalCommand = false;
    setNan(m_conventionalSequenceCommand);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn
OnRobotRgSystem::on_configure(const rclcpp_lifecycle::State &) {
  if (m_recoveryPending) return hardware_interface::CallbackReturn::ERROR;
  m_rg2ftTelemetryTimer.reset();
  m_rg2ftSettingsServices = {};
  m_rg2ftOffsetService.reset();
  resetReadCache();
  if (m_session) {
    m_session->deactivate();
  }
  try {
    onrobot::ParallelGripperSessionConfig config;
    config.model = m_model;
    config.connection = m_connection;
    config.rg_motion_limits = m_limits;
    config.conventional_period = m_pollPeriod;
    config.realtime_period = m_realtimePeriod;
    config.realtime_command_timeout = m_realtimeCommandTimeout;
    config.maximum_consecutive_failures = m_maximumConsecutiveFailures;
    m_loggedFingerConfigurationAttempt = 0;
    if (m_model == onrobot::Model::RG2FT)
      m_session = std::make_shared<onrobot::ParallelGripperSession>(config, m_rg2ftOptions);
    else
      m_session = m_requestedFingers
          ? std::make_shared<onrobot::ParallelGripperSession>(config, *m_requestedFingers)
          : std::make_shared<onrobot::ParallelGripperSession>(config);
    logFingerConfiguration(*m_session, m_loggedFingerConfigurationAttempt,
                           rclcpp::get_logger("onrobot_rg_system"));
    if (m_model == onrobot::Model::RG2FT) startRg2FtTelemetry();
    const auto initial_image = m_session->snapshot();
    m_cachedState = static_cast<const onrobot::ParallelGripperState &>(
        initial_image);
    if (!applySnapshot(m_cachedState)) {
      throw std::runtime_error("initial RG state is invalid");
    }
    m_positionCommand = m_positionState;
    // Configuration is observational. Seed the command cache from the
    // measured state so controller startup cannot resend that measurement as
    // an unsolicited conventional move. This also avoids rejecting a valid
    // endpoint sample that rounds one encoder increment outside the nominal
    // task-aperture limit.
    m_lastSentPositionM = m_positionCommand;
    m_lastSentEffortN = m_defaultForceN;
    m_commandSent = true;
    m_recoveryPending = false;
    m_conventionalRecoveryGate = false;
    m_forceConventionalCommand = false;
    setNan(m_realtimeModeCommand);
    setNan(m_realtimeSequenceCommand);
    setNan(m_faultRecoverySequenceCommand);
    setNan(m_stopSequenceCommand);
    setNan(m_conventionalSequenceCommand);
  } catch (const std::exception &i_error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                 "RG configure failed: %s", i_error.what());
    if (const auto *configuration_error = dynamic_cast<const onrobot::FingerConfigurationError *>(&i_error))
      logFingerConfigurationReport(configuration_error->report(), rclcpp::get_logger("onrobot_rg_system"));
    m_session.reset();
    resetReadCache();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
OnRobotRgSystem::on_activate(const rclcpp_lifecycle::State &) {
  if (!m_session || m_recoveryPending) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    m_session->activate();
    logFingerConfiguration(*m_session, m_loggedFingerConfigurationAttempt,
                           rclcpp::get_logger("onrobot_rg_system"));
    recovery_lifecycle_active_ = true;
    const auto activation_image = m_session->snapshot();
    m_cachedState = static_cast<const onrobot::ParallelGripperState &>(
        activation_image);
    if (!applySnapshot(m_cachedState)) {
      throw std::runtime_error("activation RG state is invalid");
    }
    m_positionCommand = m_positionState;
    m_lastSentPositionM = m_positionCommand;
    m_lastSentEffortN = m_defaultForceN;
    m_commandSent = true;
    m_lastConventionalSessionSequence = 0;
    m_lastRealtimeSequence = 0;
    m_pendingStopSessionSequence = 0;
    m_pendingRealtimeStopToken = 0;
    m_realtimeStopAck = 0;
    m_stopPending = false;
    m_recoveryPending = false;
    m_conventionalRecoveryGate = false;
    m_forceConventionalCommand = false;
    setNan(m_realtimeModeCommand);
    setNan(m_realtimeSequenceCommand);
    setNan(m_faultRecoverySequenceCommand);
    setNan(m_stopSequenceCommand);
    setNan(m_conventionalSequenceCommand);
  } catch (const std::exception &i_error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                 "RG activate failed: %s", i_error.what());
    if (const auto *configuration_error = dynamic_cast<const onrobot::FingerConfigurationError *>(&i_error))
      logFingerConfigurationReport(configuration_error->report(), rclcpp::get_logger("onrobot_rg_system"));
    resetReadCache();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
OnRobotRgSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  recovery_lifecycle_active_ = false;
  recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] = 0;
  if (m_session) {
    m_session->stop();
    m_session->deactivate();
    // The joined worker has finalized its operation. Preserve success/failure
    // that completed before shutdown instead of manufacturing an abort.
    if (m_recoveryPending &&
        (!m_session->trySnapshot(m_cachedState, m_cachedIdentity, m_cachedRecovery) ||
         !finishRecovery(recovery_state_, m_recoverySdkSequence, m_cachedRecovery))) {
      // Never discard ownership of an unresolved operation. A subsequent
      // lifecycle attempt can observe the joined worker's retained outcome.
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  resetReadCache();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type
OnRobotRgSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
  if (!m_session) {
    return hardware_interface::return_type::ERROR;
  }
  const double previousFingerAngle = m_fingerAngleState;
  (void)m_session->trySnapshot(m_cachedState, m_cachedIdentity, m_cachedRecovery);
  if (m_recoveryPending)
    logFingerConfiguration(*m_session, m_loggedFingerConfigurationAttempt,
                           rclcpp::get_logger("onrobot_rg_system"));
  const bool applied = applySnapshot(m_cachedState);
  if (m_recoveryPending) {
    auto recovery_lock = command_stop_gate_.try_lock();
    if (recovery_lock.owns_lock() &&
        finishRecovery(recovery_state_, m_recoverySdkSequence,
                       m_cachedRecovery)) {
      // Exact terminal event is authoritative even if another fault followed
      // it. Retire ownership before any stale Stop fence, but keep motion
      // inhibited.
      m_recoveryPending = false;
      m_conventionalRecoveryGate = true;
      m_retiredPositionCommand = m_positionCommand;
      if (m_conventionalSequenceCommand > 0)
        m_conventionalSequenceCommand = -m_conventionalSequenceCommand;
      m_forceConventionalCommand = false;
      setNan(m_realtimeSequenceCommand);
      if (recovery_state_.values[onrobot_gripper_msgs::recovery::Outcome] ==
          static_cast<double>(
              onrobot_gripper_msgs::recovery::Result::Succeeded)) {
        m_stopPending = false;
        m_pendingStopSessionSequence = 0;
        m_pendingRealtimeStopToken = 0;
        m_realtimeStopAck = 0;
        m_lastSentPositionM = m_positionState;
        m_lastSentEffortN = m_defaultForceN;
        m_commandSent = true;
      }
    }
  }
  recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] =
      recovery_lifecycle_active_ && !m_recoveryPending &&
      m_cachedState.session_state == onrobot::SessionState::Faulted &&
      m_cachedState.safety_status_valid && !m_cachedState.safety_1_pushed &&
      !m_cachedState.safety_2_pushed && !m_cachedState.safety_dc_error;
  if (!applied) {
    if (m_cachedState.session_state == onrobot::SessionState::Faulted) {
      setNan(m_positionState);
      setNan(m_velocityState);
      setNan(m_effortState);
      setNan(m_fingerAngleState);
      setNan(m_fingerVelocityState);
      setNan(m_measuredAngularPositionState);
      setNan(m_measuredAngularVelocityState);
    } else {
      // Retain only the physical visual joint, never the task position used
      // by standard action controllers. The explicit fault path clears both.
      setNan(m_positionState);
      if (std::isfinite(previousFingerAngle)) {
        m_fingerAngleState = previousFingerAngle;
      }
      setNan(m_velocityState);
      setNan(m_effortState);
      setNan(m_fingerVelocityState);
      setNan(m_measuredAngularVelocityState);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
OnRobotRgSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
  auto stop_lock = command_stop_gate_.try_lock();
  if (!stop_lock.owns_lock()) {
    // The manager owns the realtime slots. The executor shares this lock
    // for the conventional Stop handle.
    uint64_t sequence = 0;
    if (!m_recoveryPending &&
        (!std::isfinite(m_realtimeModeCommand) || m_realtimeModeCommand < 0.0) &&
        decodeCommandSequence(m_realtimeSequenceCommand, sequence) &&
        sequence != m_lastRealtimeSequence) {
      // Reuse the current Stop fence if a Stop is already pending.
      m_stopPending = true;
      m_pendingRealtimeStopToken = sequence;
      m_lastRealtimeSequence = sequence;
      setNan(m_realtimeSequenceCommand);
    }
    return hardware_interface::return_type::OK;
  }
  if (!m_session) {
    return hardware_interface::return_type::ERROR;
  }
  const auto tryQueueStop = [this](std::optional<uint64_t> realtimeSequence = std::nullopt) {
    uint64_t sessionSequence = 0;
    const auto admission = m_session->tryStop(sessionSequence);
    if (admission == onrobot::CommandAdmission::Accepted ||
        (realtimeSequence && admission == onrobot::CommandAdmission::Busy)) {
      m_pendingStopSessionSequence = sessionSequence;
      m_stopPending = true;
      if (realtimeSequence) {
        m_pendingRealtimeStopToken = *realtimeSequence;
        m_lastRealtimeSequence = *realtimeSequence;
        setNan(m_realtimeSequenceCommand);
      }
    }
    return admission;
  };
  uint64_t recoveryCandidate = 0;
  // Only a fresh explicit recovery of a latched fault may supersede a Stop
  // that cannot be acknowledged. Ordinary active-state Stop priority is intact.
  const bool recoverySupersedesStop =
      m_cachedState.session_state == onrobot::SessionState::Faulted &&
      !m_recoveryPending && decodeCommandSequence(m_faultRecoverySequenceCommand, recoveryCandidate) &&
      recoveryCandidate > m_lastFaultRecoverySequence;
  if (!std::isnan(m_stopSequenceCommand) && !recoverySupersedesStop) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(m_stopSequenceCommand, sequence)) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                   "Rejected invalid RG Stop sequence");
      setNan(m_stopSequenceCommand);
      return hardware_interface::return_type::ERROR;
    }
    (void)sequence;
    // The interface is a one-shot event. Retain it until the nonblocking
    // handoff accepts Stop; contention must not turn a requested Stop into a
    // dropped event.
    const auto admission = tryQueueStop();
    if (admission == onrobot::CommandAdmission::Busy) {
      return hardware_interface::return_type::OK;
    }
    if (admission != onrobot::CommandAdmission::Accepted) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                   "Unable to queue RG Stop because the session is inactive");
      setNan(m_stopSequenceCommand);
      return hardware_interface::return_type::ERROR;
    }
    m_conventionalRecoveryGate = true;
    m_retiredPositionCommand = m_positionCommand;
    // No event published before Stop is fresh intent after Stop.
    if (m_conventionalSequenceCommand > 0.0) {
      m_conventionalSequenceCommand = -m_conventionalSequenceCommand;
    }
    m_forceConventionalCommand = false;
    setNan(m_stopSequenceCommand);
    return hardware_interface::return_type::OK;
  }
  if (!std::isnan(m_faultRecoverySequenceCommand)) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(m_faultRecoverySequenceCommand, sequence)) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                   "Rejected invalid RG recovery sequence");
      setNan(m_faultRecoverySequenceCommand);
      return hardware_interface::return_type::ERROR;
    }
    if (sequence > m_lastFaultRecoverySequence) {
      if (m_recoveryPending) return hardware_interface::return_type::OK;
      // Recheck the coherent SDK observation at consumption, not the cached
      // ROS values from the preceding read. Contention retains the event.
      onrobot::ParallelGripperState admission_state;
      onrobot::ParallelGripperIdentity admission_identity;
      onrobot::ParallelGripperRecoveryState admission_recovery;
      if (!m_session->trySnapshot(admission_state, admission_identity, admission_recovery))
        return hardware_interface::return_type::OK;
      if (!recovery_lifecycle_active_ || !admission_state.safety_status_valid ||
          admission_state.safety_1_pushed || admission_state.safety_2_pushed ||
          admission_state.safety_dc_error) {
        m_faultRecoverySequenceAckState = static_cast<double>(sequence);
        m_faultRecoveryAdmissionState = 2.0;
        m_lastFaultRecoverySequence = sequence;
        RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                     "RG recovery sequence %llu rejected because safety "
                     "state is unavailable or not clear",
                     static_cast<unsigned long long>(sequence));
        setNan(m_faultRecoverySequenceCommand);
        return hardware_interface::return_type::OK;
      }
      uint64_t sessionSequence = 0;
      const auto admission = m_session->tryRequestRecovery(sessionSequence);
      if (admission == onrobot::CommandAdmission::Busy) {
        return hardware_interface::return_type::OK;
      }
      m_faultRecoverySequenceAckState = static_cast<double>(sequence);
      m_faultRecoveryAdmissionState =
          admission == onrobot::CommandAdmission::Accepted ? 1.0 : 2.0;
      if (admission == onrobot::CommandAdmission::Accepted) {
        m_retiredPositionCommand = m_positionCommand;
        if (m_conventionalSequenceCommand > 0.0) {
          m_conventionalSequenceCommand = -m_conventionalSequenceCommand;
        }
        m_forceConventionalCommand = false;
        m_recoverySdkSequence = sessionSequence;
        recovery_state_.accept(sequence);
        m_recoveryPending = true;
        // Recovery owns the next SDK Stop and supersedes a local retry.
        m_pendingRealtimeStopToken = 0;
        m_realtimeStopAck = 0;
        if (m_pendingStopSessionSequence == 0) m_stopPending = false;
        setNan(m_stopSequenceCommand);
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                     "RG recovery sequence %llu rejected by SDK admission "
                     "with result %u",
                     static_cast<unsigned long long>(sequence),
                     static_cast<unsigned int>(admission));
      }
      m_lastFaultRecoverySequence = sequence;
    }
    setNan(m_faultRecoverySequenceCommand);
    setNan(m_realtimeSequenceCommand);
    return hardware_interface::return_type::OK;
  }
  if (m_stopPending) {
    // A zero sequence marks a Stop the SDK has yet to admit. Retry it even
    // if the controller has written a newer realtime command.
    if (m_pendingStopSessionSequence == 0) {
      (void)tryQueueStop();
      return hardware_interface::return_type::OK;
    }
    // ParallelGripperSession stores the newest requested command image.  Do
    // not let the controller's hold or preempting target replace Stop before
    // the worker has applied it and reported the session idle.  Explicit
    // recovery is intentionally above this fence: a failed Stop cannot be
    // acknowledged until the worker reconnects, and recovery is the only
    // command allowed to perform that reconnect.
    const auto &stopImage = m_cachedState;
    if (stopImage.applied_command_sequence < m_pendingStopSessionSequence ||
        stopImage.active_mode != onrobot::ParallelControlMode::Idle) {
      return hardware_interface::return_type::OK;
    }
    if (m_pendingRealtimeStopToken) {
      m_realtimeStopAck = static_cast<double>(m_pendingRealtimeStopToken);
      m_pendingRealtimeStopToken = 0;
    }
    m_stopPending = false;
    m_pendingStopSessionSequence = 0;
  }
  if (m_recoveryPending) {
    // Values observed while reconnecting are still pre-recovery intent. Keep
    // the latest conventional value retired and consume any realtime event;
    // a caller must submit a new command after recovery becomes Active/Idle.
    m_retiredPositionCommand = m_positionCommand;
    if (m_conventionalSequenceCommand > 0.0) {
      m_conventionalSequenceCommand = -m_conventionalSequenceCommand;
    }
    m_forceConventionalCommand = false;
    setNan(m_realtimeSequenceCommand);
    return hardware_interface::return_type::OK;
  }
  if (std::isfinite(m_realtimeSequenceCommand)) {
    const auto sequence = static_cast<uint64_t>(m_realtimeSequenceCommand);
    if (sequence != m_lastRealtimeSequence) {
      try {
        if (!std::isfinite(m_realtimeModeCommand) ||
            m_realtimeModeCommand < 0.0) {
          // Stop is a command-mode transition only. A latched transport or
          // device fault must remain latched until the caller uses the
          // explicit recovery interface; otherwise releasing a realtime
          // joystick can silently reconnect and resume the session.
          (void)tryQueueStop(sequence);
          return hardware_interface::return_type::OK;
        } else {
          const auto mode = static_cast<int>(m_realtimeModeCommand);
          onrobot::CommandAdmission admission =
              onrobot::CommandAdmission::InvalidArgument;
          uint64_t admittedSequence = 0;
          switch (mode) {
          case 0:
            if (m_model == onrobot::Model::RG2FT) {
              admission = m_session->tryCommand(
                  onrobot::Rg2FtRealtimeCommand{onrobot::Rg2FtRealtimePositionCommand{
                      m_realtimeTaskPositionCommand * 1000.0, m_realtimeForceCommand}},
                  admittedSequence);
            } else admission = m_session->tryCommand(
                onrobot::RgRealtimeCommand{onrobot::RgRealtimePositionCommand{
                    m_realtimeTaskPositionCommand * 1000.0,
                    m_realtimeForceCommand}},
                admittedSequence);
            break;
          case 1:
            if (m_model == onrobot::Model::RG2FT) {
              admission = m_session->tryCommand(
                  onrobot::Rg2FtRealtimeCommand{onrobot::Rg2FtRealtimeVelocityCommand{
                      m_realtimeMechanismAngularVelocityCommand, m_realtimeForceCommand}}, admittedSequence);
            } else admission = m_session->tryCommand(
                onrobot::RgRealtimeCommand{onrobot::RgRealtimeVelocityCommand{
                    m_realtimeMechanismAngularVelocityCommand}},
                admittedSequence);
            break;
          default: {
            const auto stop = tryQueueStop(sequence);
            if (stop == onrobot::CommandAdmission::Accepted ||
                stop == onrobot::CommandAdmission::Busy) {
              RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                           "Rejected unsupported RG realtime mode %d. Stop requested",
                           mode);
            }
            return hardware_interface::return_type::OK;
          }
          }
          if (admission == onrobot::CommandAdmission::Busy) {
            return hardware_interface::return_type::OK;
          }
          if (admission != onrobot::CommandAdmission::Accepted) {
            const auto stop = tryQueueStop(sequence);
            m_realtimeRejection.report(rclcpp::get_logger("onrobot_rg_system"),
                admission, stop, m_model, m_cachedState, m_cachedIdentity,
                m_realtimeTaskPositionCommand, m_realtimeMechanismAngularVelocityCommand,
                m_realtimeForceCommand);
            return hardware_interface::return_type::OK;
          } else {
            m_realtimeRejection.reset();
          }
        }
      } catch (const std::exception &i_error) {
        RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                     "Rejected RG realtime command; Stop requested: %s",
                     i_error.what());
        (void)tryQueueStop(sequence);
        return hardware_interface::return_type::OK;
      }
      m_lastRealtimeSequence = sequence;
      setNan(m_realtimeSequenceCommand);
    }
    return hardware_interface::return_type::OK;
  }
  if (m_realtimeClaimed || m_conventionalSequenceCommand < 0.0) {
    return hardware_interface::return_type::OK;
  }
  if (std::isfinite(m_conventionalSequenceCommand)) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(m_conventionalSequenceCommand, sequence)) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                   "Rejected invalid RG conventional command sequence");
      setNan(m_conventionalSequenceCommand);
      return hardware_interface::return_type::ERROR;
    }
    (void)sequence;
    m_forceConventionalCommand = true;
  } else if (conventional_claim_.active()) {
    return hardware_interface::return_type::OK;
  }
  const auto rejectConventional = [this]() {
    if (std::isfinite(m_conventionalSequenceCommand)) {
      m_conventionalSequenceCommand = -m_conventionalSequenceCommand;
    }
    m_positionCommand = m_positionState;
    m_forceConventionalCommand = false;
  };
  const bool recoveryGate = m_conventionalRecoveryGate;
  if (recoveryGate && !m_forceConventionalCommand &&
      (m_positionCommand == m_retiredPositionCommand ||
       m_positionCommand == m_positionState)) {
    m_forceConventionalCommand = false;
    return hardware_interface::return_type::OK;
  }
  if (!std::isfinite(m_positionCommand)) {
    rejectConventional();
    return hardware_interface::return_type::OK;
  }
  if (m_hasEffortCommand &&
      (!std::isfinite(m_effortCommand) || m_effortCommand < 0.0)) {
    rejectConventional();
    return hardware_interface::return_type::OK;
  }
  const double force = m_hasEffortCommand && std::isfinite(m_effortCommand) &&
                               m_effortCommand > 0.0
                           ? m_effortCommand
                           : m_defaultForceN;
  if (!std::isfinite(force) || force <= 0.0) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                 "Rejected non-finite or non-positive RG force");
    rejectConventional();
    return hardware_interface::return_type::OK;
  }
  // The initial hold is a measurement, not a goal. It can lie just outside
  // the command limits. A sequenced request, even for that same value, is new.
  if (!m_forceConventionalCommand && m_commandSent &&
      m_lastSentPositionM == m_positionCommand &&
      m_lastSentEffortN == force) {
    return hardware_interface::return_type::OK;
  }
  const double minimumM = m_limits.minimum_width_mm / 1000.0;
  const double maximumM = m_limits.maximum_width_mm / 1000.0;
  if (m_positionCommand < minimumM || m_positionCommand > maximumM) {
    if (!m_hasRejectedCommand || m_lastRejectedPositionM != m_positionCommand) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                   "Rejected RG aperture %.1f mm; range is %.1f..%.1f mm",
                   m_positionCommand * 1000.0, m_limits.minimum_width_mm,
                   m_limits.maximum_width_mm);
      m_hasRejectedCommand = true;
      m_lastRejectedPositionM = m_positionCommand;
    }
    rejectConventional();
    return hardware_interface::return_type::OK;
  }
  m_hasRejectedCommand = false;
  if (recoveryGate) {
    m_conventionalRecoveryGate = false;
    m_retiredPositionCommand = 0.0;
  }
  uint64_t admittedSequence = 0;
  const auto admission = m_session->tryCommand(
      onrobot::ParallelGripCommand{
          m_positionCommand * 1000.0, force, 50.0},
      admittedSequence);
  if (admission == onrobot::CommandAdmission::Busy) {
    return hardware_interface::return_type::OK;
  }
  if (admission == onrobot::CommandAdmission::Accepted) {
    m_lastConventionalSessionSequence = admittedSequence;
    m_lastSentPositionM = m_positionCommand;
    m_lastSentEffortN = force;
    m_commandSent = true;
    m_forceConventionalCommand = false;
    setNan(m_conventionalSequenceCommand);
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_rg_system"),
                 "Rejected RG command (admission=%d)",
                 static_cast<int>(admission));
    rejectConventional();
    return hardware_interface::return_type::OK;
  }
  return hardware_interface::return_type::OK;
}

bool OnRobotRgSystem::applySnapshot(
    const onrobot::ParallelGripperState &i_image) {
  resetDiagnostics(m_diagnosticStates);
  exportIdentity(m_cachedIdentity, i_image, m_diagnosticStates);
  const auto putValue = [this](DiagnosticInterface i_interface,
                               const onrobot::DiagnosticValue &i_value) {
    const auto index = diagnosticIndex(i_interface);
    if (i_value.valid && std::isfinite(i_value.value)) {
      m_diagnosticStates[index] = i_value.value;
    }
  };
  const auto putFlag = [this](DiagnosticInterface i_interface, bool i_value) {
    m_diagnosticStates[diagnosticIndex(i_interface)] = i_value ? 1.0 : 0.0;
  };
  if (i_image.diagnostics_valid) {
    const auto age = std::chrono::duration<double>(
                         std::chrono::steady_clock::now() -
                         i_image.diagnostics_received_at)
                         .count();
    const auto &diagnostics = i_image.rg_diagnostics;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::StatusValid)] =
        diagnostics.status_valid ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::SampleSequence)] =
        static_cast<double>(i_image.diagnostics_sample_sequence);
    if (std::isfinite(age) && age >= 0.0) {
      m_diagnosticStates[diagnosticIndex(DiagnosticInterface::Age)] = age;
    }
    if (diagnostics.status_valid) {
      m_diagnosticStates[diagnosticIndex(DiagnosticInterface::RawStatus)] =
          diagnostics.raw_status;
      putFlag(DiagnosticInterface::Busy, diagnostics.busy);
      putFlag(DiagnosticInterface::GripDetected, diagnostics.grip_detected);
      m_diagnosticStates[diagnosticIndex(DiagnosticInterface::RgErrorCode)] =
          diagnostics.error_code;
    }
    putValue(DiagnosticInterface::CommandForce, diagnostics.command_force_n);
    putFlag(DiagnosticInterface::CommandForceValid,
            diagnostics.command_force_n.valid);
    putFlag(DiagnosticInterface::MeasuredForceValid, false);
    putValue(DiagnosticInterface::MotorVoltage, diagnostics.motor_voltage_v);
    putValue(DiagnosticInterface::MotorCurrent, diagnostics.motor_current_a);
    putValue(DiagnosticInterface::Temperature, diagnostics.temperature_c);
    putValue(DiagnosticInterface::RgFingertipOffset,
             diagnostics.fingertip_offset_mm);
    putValue(DiagnosticInterface::RgDepthAcceleration,
             diagnostics.depth_acceleration_mm_s2);
    putValue(DiagnosticInterface::RgDepthSpeed, diagnostics.depth_speed_mm_s);
    putValue(DiagnosticInterface::RgActualDepth, diagnostics.actual_depth_mm);
    putValue(DiagnosticInterface::RgActualRelativeDepth,
             diagnostics.actual_relative_depth_mm);
    putValue(DiagnosticInterface::RgMechanismAngle,
             diagnostics.mechanism_angle_rad);
    putValue(DiagnosticInterface::RgLegacyAngularVelocity,
             diagnostics.legacy_angular_speed_rad_s);
    putValue(DiagnosticInterface::RgActualWidth, diagnostics.actual_width_mm);
    putValue(DiagnosticInterface::RgVoltage5V, diagnostics.voltage_5v_v);
    putValue(DiagnosticInterface::RgSafety24V, diagnostics.safety_24v_v);
    putValue(DiagnosticInterface::RgPlug24V, diagnostics.plug_24v_v);
    putValue(DiagnosticInterface::RgWidthWithFingertip,
             diagnostics.width_with_fingertip_mm);
    putValue(DiagnosticInterface::RealtimeLinearVelocity,
             diagnostics.realtime_linear_velocity_mm_s);
    putValue(DiagnosticInterface::RealtimeAngularVelocity,
             diagnostics.realtime_angular_velocity_rad_s);
    putValue(DiagnosticInterface::RealtimeForce,
             onrobot::DiagnosticValue{});
    if (diagnostics.command_force_n.valid) {
      m_diagnosticStates[diagnosticIndex(DiagnosticInterface::ForceProvenance)] =
          static_cast<double>(static_cast<uint8_t>(
              diagnostics.command_force_n.provenance));
    }
    putFlag(DiagnosticInterface::StatisticsValid, false);
  }
  m_activeModeState = static_cast<double>(i_image.active_mode);
  m_connectionState = connectionState(i_image);
  m_faultedState =
      i_image.session_state == onrobot::SessionState::Faulted ? 1.0 : 0.0;
  m_faultCodeState = static_cast<double>(i_image.last_error_code);
  m_firmwareQualificationState =
      static_cast<double>(i_image.firmware_qualification);
  m_sampleSequenceState = static_cast<double>(i_image.sample_sequence);
  m_sampleAgeState =
      i_image.sample_sequence > 0
          ? std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          i_image.received_at)
                .count()
          : 0.0;
  m_requestedCommandSequenceState =
      static_cast<double>(i_image.requested_command_sequence);
  m_appliedCommandSequenceState =
      static_cast<double>(i_image.applied_command_sequence);
  m_busyState = i_image.busy ? 1.0 : 0.0;
  m_gripDetectedState = i_image.grip_detected ? 1.0 : 0.0;
  m_safetyStatusValidState = i_image.safety_status_valid ? 1.0 : 0.0;
  m_safety1PushedState = i_image.safety_1_pushed ? 1.0 : 0.0;
  m_safety1TriggeredState = i_image.safety_1_triggered ? 1.0 : 0.0;
  m_safety2PushedState = i_image.safety_2_pushed ? 1.0 : 0.0;
  m_safety2TriggeredState = i_image.safety_2_triggered ? 1.0 : 0.0;
  m_safetyDcErrorState = i_image.safety_dc_error ? 1.0 : 0.0;
  m_taskPositionValidState =
      i_image.task_aperture_valid && std::isfinite(i_image.task_aperture_mm) ? 1.0 : 0.0;
  m_forceValidState = i_image.force_valid && std::isfinite(i_image.force_n) ? 1.0 : 0.0;
  m_mechanismAngularPositionValidState =
      i_image.mechanism_angular_position_valid &&
      std::isfinite(i_image.mechanism_angular_position_rad) ? 1.0 : 0.0;
  m_mechanismAngularVelocityValidState =
      i_image.mechanism_angular_velocity_valid &&
      std::isfinite(i_image.mechanism_angular_velocity_rad_s) ? 1.0 : 0.0;
  m_successfulCyclesState = static_cast<double>(i_image.successful_cycles);
  m_failedCyclesState = static_cast<double>(i_image.failed_cycles);
  m_missedDeadlinesState = static_cast<double>(i_image.missed_deadlines);
  m_watchdogStopsState = static_cast<double>(i_image.watchdog_stops);
  m_reconnectsState = static_cast<double>(i_image.reconnects);
  m_lastCycleDurationState = i_image.last_cycle_duration_s;
  if (i_image.task_aperture_limits_valid) {
    m_minimumTaskApertureState = i_image.minimum_task_aperture_mm / 1000.0;
    m_maximumTaskApertureState = i_image.maximum_task_aperture_mm / 1000.0;
  }
  if (i_image.session_state == onrobot::SessionState::Faulted ||
      m_taskPositionValidState == 0.0) {
    m_taskPositionValidState = 0.0;
    m_forceValidState = 0.0;
    m_mechanismAngularPositionValidState = 0.0;
    m_mechanismAngularVelocityValidState = 0.0;
    setNan(m_measuredAngularPositionState);
    resetDerivativeHistory();
    return false;
  }
  const double taskPositionM = i_image.task_aperture_mm / 1000.0;
  if (!std::isfinite(taskPositionM)) {
    resetDerivativeHistory();
    return false;
  }
  // CAD joint zero and firmware angle zero differ. The CAD linkage has a
  // lateral component of 2.5 mm over 55 mm (RG2), or 4.2 mm over 80 mm
  // (RG6), at joint zero. Rotate by that phase to express measured mechanism
  // angle in the CAD joint frame. Raw mechanism feedback remains unchanged.
  // This is independent of the operator's configured fingertip offset.
  double fingerAngle;
  if (m_model == onrobot::Model::RG2FT) {
    // RG2-FT reports fingertip opening. Map it to the supplied CAD geometry;
    // retain the independent measured mechanism angle without changing it.
    fingerAngle = rg2ftCadJointFromWidth(taskPositionM);
  } else {
  const double cadZeroPhase = m_cadKinematics->cadZeroPhase();
  const double mappedFingerAngle = m_assemblyProfile
      ? m_assemblyProfile->map().apertureToJoint(std::clamp(
            taskPositionM, m_assemblyProfile->map().apertureDomain().minimum,
            m_assemblyProfile->map().apertureDomain().maximum))
      : m_cadKinematics->widthToFingerAngle(taskPositionM);
  fingerAngle =
      (m_assemblyProfile || m_visualGapFromAperture)
          ? mappedFingerAngle
      : i_image.mechanism_angular_position_valid &&
              std::isfinite(i_image.mechanism_angular_position_rad)
          ? std::clamp(i_image.mechanism_angular_position_rad + cadZeroPhase,
                       0.0, m_visualFingerJointUpperRad)
          : mappedFingerAngle;
  }
  if (!std::isfinite(fingerAngle)) {
    resetDerivativeHistory();
    return false;
  }
  if (i_image.sample_sequence != m_lastSampleSequence) {
    const bool validTaskVelocity = i_image.task_velocity_valid &&
                                   std::isfinite(i_image.task_velocity_mm_s);
    if (validTaskVelocity) {
      m_velocityState = i_image.task_velocity_mm_s / 1000.0;
    } else if (m_lastSampleSequence == 0) {
      setNan(m_velocityState);
    }
    if (m_lastSampleSequence == 0) {
      setNan(m_fingerVelocityState);
    } else {
      const double seconds =
          std::chrono::duration<double>(i_image.received_at - m_lastReceivedAt)
              .count();
      if (seconds > 0.0) {
        if (!validTaskVelocity) {
          m_velocityState = (taskPositionM - m_lastTaskPositionM) / seconds;
        }
        m_fingerVelocityState = (fingerAngle - m_lastFingerAngleRad) / seconds;
      }
    }
  }
  m_positionState = taskPositionM;
  m_effortState = m_forceValidState > 0.0
                      ? i_image.force_n
                      : std::numeric_limits<double>::quiet_NaN();
  m_measuredAngularPositionState = m_mechanismAngularPositionValidState > 0.0
      ? i_image.mechanism_angular_position_rad
      : std::numeric_limits<double>::quiet_NaN();
  m_measuredAngularVelocityState = m_mechanismAngularVelocityValidState > 0.0
      ? i_image.mechanism_angular_velocity_rad_s
      : std::numeric_limits<double>::quiet_NaN();
  m_fingerAngleState = fingerAngle;
  if (i_image.sample_sequence != m_lastSampleSequence) {
    m_lastTaskPositionM = taskPositionM;
    m_lastFingerAngleRad = fingerAngle;
    m_lastReceivedAt = i_image.received_at;
    m_lastSampleSequence = i_image.sample_sequence;
  }
  return true;
}

void OnRobotRgSystem::resetReadCache() {
  m_realtimeRejection.reset();
  m_cachedState = {};
  m_cachedIdentity = {};
  // A lifecycle reset is a real loss of the previously exported measurement.
  // Clear pose and validity-bearing values here so the transient-invalid
  // handoff in read() cannot retain a pose across deactivate/configure.
  setNan(m_positionState);
  setNan(m_velocityState);
  setNan(m_effortState);
  setNan(m_fingerAngleState);
  setNan(m_fingerVelocityState);
  setNan(m_measuredAngularPositionState);
  setNan(m_measuredAngularVelocityState);
  m_taskPositionValidState = 0.0;
  m_forceValidState = 0.0;
  m_mechanismAngularPositionValidState = 0.0;
  m_mechanismAngularVelocityValidState = 0.0;
  resetDiagnostics(m_diagnosticStates);
  resetDerivativeHistory();
  setNan(m_realtimeSequenceCommand);
  m_pendingStopSessionSequence = 0;
  m_stopPending = false;
  m_pendingRealtimeStopToken = 0;
  m_realtimeStopAck = 0;
  m_recoveryPending = false;
  m_realtimeClaimed = false;
  m_lastConventionalSessionSequence = 0;
  m_conventionalRecoveryGate = false;
}

void OnRobotRgSystem::resetDerivativeHistory() {
  m_lastTaskPositionM = 0.0;
  m_lastFingerAngleRad = 0.0;
  m_lastReceivedAt = {};
  m_lastSampleSequence = 0;
}

bool OnRobotRgSystem::hasCommand(
    const hardware_interface::ComponentInfo &i_joint,
    const std::string &i_name) const {
  return std::any_of(
      i_joint.command_interfaces.begin(), i_joint.command_interfaces.end(),
      [&i_name](const auto &interface) { return interface.name == i_name; });
}

bool OnRobotRgSystem::hasState(const hardware_interface::ComponentInfo &i_joint,
                               const std::string &i_name) const {
  return std::any_of(
      i_joint.state_interfaces.begin(), i_joint.state_interfaces.end(),
      [&i_name](const auto &interface) { return interface.name == i_name; });
}

bool OnRobotRgSystem::parseParameters() {
  const auto model = parameter(m_info, "model", "rg2");
  if (model == "rg2") {
    m_model = onrobot::Model::RG2;
    m_visualFingerJointUpperRad =
        number(m_info, "visual_finger_joint_upper_rad", 1.3136012652574625);
  } else if (model == "rg6") {
    m_model = onrobot::Model::RG6;
    m_visualFingerJointUpperRad =
        number(m_info, "visual_finger_joint_upper_rad", 1.2978487644385668);
  } else if (model == "rg2ft") {
    m_model = onrobot::Model::RG2FT;
    m_visualFingerJointUpperRad = 1.1881;
  } else {
    throw std::invalid_argument("model must be 'rg2', 'rg6' or 'rg2ft'");
  }
  m_limits.minimum_width_mm = number(m_info, "safe_width_min_mm", 0.0);
  m_limits.maximum_width_mm = number(m_info, "safe_width_max_mm", 0.0);
  m_defaultForceN = number(m_info, "default_force_n", 10.0);
  if (m_model == onrobot::Model::RG2FT) {
    const int timeout = integer(m_info, "motion_feedback_timeout_ms", 500);
    if (timeout < 100 || timeout > 1000)
      throw std::invalid_argument("RG2-FT motion_feedback_timeout_ms must be 100-1000");
    m_rg2ftOptions.motion_feedback_timeout = std::chrono::milliseconds(timeout);
  }
  const int pollPeriodMs = integer(m_info, "poll_period_ms", 20);
  const int realtimeRateHz = integer(m_info, "realtime_update_rate_hz", m_model == onrobot::Model::RG2FT ? 50 : 500);
  const int realtimeTimeoutMs =
      integer(m_info, "realtime_command_timeout_ms", 100);
  const int maximumFailures =
      integer(m_info, "realtime_maximum_consecutive_failures", 3);
  if (m_limits.minimum_width_mm < 0.0 ||
      m_limits.maximum_width_mm <= m_limits.minimum_width_mm ||
      m_defaultForceN <= 0.0 || pollPeriodMs <= 0 || realtimeRateHz <= 0 ||
      realtimeRateHz > 500 || realtimeTimeoutMs <= 0 || maximumFailures <= 0) {
    throw std::invalid_argument("RG limits, force, or poll period is invalid");
  }
  if (m_model == onrobot::Model::RG2FT &&
      (realtimeRateHz < 20 || realtimeRateHz > 100 || pollPeriodMs > 50 || m_limits.maximum_width_mm > 100.0 ||
       m_defaultForceN > 40.0))
    throw std::invalid_argument("RG2-FT requires 20-100 Hz, at most 50 ms polling, 100 mm native width and 40 N");
  m_realtimePeriod = std::chrono::microseconds(1000000 / realtimeRateHz);
  // The SDK uses the conventional poll period while a realtime controller is idle.
  m_pollPeriod = m_model == onrobot::Model::RG2FT && !m_info.hardware_parameters.count("poll_period_ms")
      ? std::chrono::round<std::chrono::milliseconds>(m_realtimePeriod)
      : std::chrono::milliseconds(pollPeriodMs);
  m_realtimeCommandTimeout = std::chrono::milliseconds(realtimeTimeoutMs);
  m_maximumConsecutiveFailures = static_cast<uint32_t>(maximumFailures);
  m_cadKinematics =
      std::make_unique<RgCadKinematics>(m_model == onrobot::Model::RG6);
  if (m_visualFingerJointUpperRad <= 0.0 || m_visualFingerJointUpperRad >=
      1.5707963267948966 + m_cadKinematics->cadZeroPhase()) {
    throw std::invalid_argument("RG visual joint range must remain monotonic");
  }
  const auto visualGap = parameter(m_info, "visual_gap_from_aperture", "false");
  if (visualGap != "true" && visualGap != "false") {
    throw std::invalid_argument("visual_gap_from_aperture must be true or false");
  }
  m_visualGapFromAperture = visualGap == "true";
  m_assemblyProfile.reset();
  m_requestedFingers = fingerConfigurationRequest(m_info);
  const auto profile = m_info.hardware_parameters.find("assembly_profile_yaml");
  if (m_model == onrobot::Model::RG2FT &&
      (m_requestedFingers || profile != m_info.hardware_parameters.end()))
    throw std::invalid_argument("RG2-FT uses its native width and does not support RG fingertip settings");
  if (m_requestedFingers || profile != m_info.hardware_parameters.end()) {
    if (!m_requestedFingers || profile == m_info.hardware_parameters.end() ||
        !m_requestedFingers->settings.fingertip_offset_mm ||
        m_requestedFingers->settings.finger_length_mm ||
        m_requestedFingers->settings.finger_height_mm ||
        m_requestedFingers->settings.mounting)
      throw std::invalid_argument("Configured RG control needs a contact map and explicit fingertip offset only");
    const double offset = *m_requestedFingers->settings.fingertip_offset_mm;
    if (offset < -3276.8 || offset > 3276.7 ||
        std::abs(offset * 10.0 - std::round(offset * 10.0)) > 1e-8)
      throw std::invalid_argument("RG fingertip offset must use 0.1 mm increments in the supported range");
    m_assemblyProfile = std::make_unique<onrobot_gripper_description::GripperProfile>(
        onrobot_gripper_description::GripperProfile::loadText(profile->second));
    const auto &map = m_assemblyProfile->map();
    const bool rg6 = m_model == onrobot::Model::RG6;
    if (m_assemblyProfile->model() != (rg6 ? "rg6" : "rg2") ||
        map.law() != onrobot_gripper_description::LawType::RgSine ||
        std::abs(map.length() - (rg6 ? .08 : .055)) > 1e-12 ||
        std::abs(map.thickness() - (rg6 ? .0063 : .005)) > 1e-12 ||
        std::abs(map.compensation() - (rg6 ? .0105 : .0075)) > 1e-12 ||
        std::abs(map.thetaReference() + m_cadKinematics->cadZeroPhase()) > 1e-12 ||
        map.scale() != 1.0 || map.jointDomain().minimum != 0.0 ||
        std::abs(map.jointDomain().maximum -
                 (rg6 ? 1.2978487644385668 : 1.3136012652574625)) > 1e-12 ||
        std::abs(map.leftOffset() + map.rightOffset() - offset * .002) > 1e-10 ||
        std::abs(m_limits.minimum_width_mm * .001 - m_assemblyProfile->safeAperture().minimum) > 1e-12 ||
        std::abs(m_limits.maximum_width_mm * .001 - m_assemblyProfile->safeAperture().maximum) > 1e-12 ||
        std::abs(m_visualFingerJointUpperRad - m_assemblyProfile->safeJoint().maximum) > 1e-12 ||
        !m_requestedFingers->minimum_task_aperture_mm ||
        !m_requestedFingers->maximum_task_aperture_mm ||
        std::abs(*m_requestedFingers->minimum_task_aperture_mm - m_limits.minimum_width_mm) > 1e-9 ||
        std::abs(*m_requestedFingers->maximum_task_aperture_mm - m_limits.maximum_width_mm) > 1e-9)
      throw std::invalid_argument("RG contact map, device settings and control limits do not agree");
  }
  const int slave = integer(m_info, "slave_id", 65);
  const int connectTimeoutMs = integer(m_info, "connect_timeout_ms", 1000);
  const int readTimeoutMs = integer(m_info, "read_timeout_ms", 1000);
  const int writeTimeoutMs = integer(m_info, "write_timeout_ms", 1000);
  if (slave < 65 || slave > 67 || connectTimeoutMs <= 0 ||
      readTimeoutMs <= 0 || writeTimeoutMs <= 0) {
    throw std::invalid_argument("RG slave id or Modbus timeout is invalid");
  }
  m_transportTimeout = {
      connectTimeoutMs, readTimeoutMs, writeTimeoutMs};
  const auto selectedSlave = static_cast<onrobot::ModbusSlaveId>(slave);
  const auto transport = parameter(m_info, "transport", "tcp");
  if (transport == "tcp") {
    const auto host = parameter(m_info, "host", "127.0.0.1");
    const int port = integer(m_info, "port", 502);
    if (host.empty() || port < 1 || port > 65535) {
      throw std::invalid_argument("RG TCP host or port is invalid");
    }
    m_connection = onrobot::tcp(
        host, static_cast<uint16_t>(port), selectedSlave, m_transportTimeout);
  } else if (transport == "rtu") {
    const auto device = parameter(m_info, "serial_device", "/dev/ttyUSB0");
    const int baud = integer(m_info, "baud_rate", 1000000);
    const auto parity = parameter(m_info, "rtu_parity", "even");
    if (device.empty() || (baud != 115200 && baud != 1000000) ||
        parity != "even") {
      throw std::invalid_argument(
          "RG serial device, baud rate, or RTU parity is invalid");
    }
    m_connection = onrobot::rtu(
        device,
        baud == 115200 ? onrobot::ModbusBaudRate::B115200
                       : onrobot::ModbusBaudRate::B1000000,
        selectedSlave, m_transportTimeout, onrobot::ModbusRtuParity::Even);
  } else {
    throw std::invalid_argument("transport must be 'tcp' or 'rtu'");
  }
  return true;
}

} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotRgSystem,
                       hardware_interface::SystemInterface)
