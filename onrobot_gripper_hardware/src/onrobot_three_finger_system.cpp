#include "onrobot_gripper_hardware/onrobot_three_finger_system.hpp"
#include "onrobot_gripper_hardware/task_resources.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace onrobot_gripper_hardware {
namespace tf = onrobot_gripper_msgs::three_finger;
namespace {
std::string parameter(const hardware_interface::HardwareInfo &info,
                      const std::string &name, const std::string &fallback) {
  const auto it = info.hardware_parameters.find(name);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}
double number(const hardware_interface::HardwareInfo &info,
              const std::string &name, double fallback) {
  const auto text = parameter(info, name, std::to_string(fallback));
  size_t consumed = 0;
  const double value = std::stod(text, &consumed);
  if (consumed != text.size() || !std::isfinite(value))
    throw std::invalid_argument(name + " must be finite");
  return value;
}
int integer(const hardware_interface::HardwareInfo &info,
            const std::string &name, int fallback) {
  const auto text = parameter(info, name, std::to_string(fallback));
  size_t consumed = 0;
  const long value = std::stol(text, &consumed);
  if (consumed != text.size() || value < std::numeric_limits<int>::min() ||
      value > std::numeric_limits<int>::max())
    throw std::invalid_argument(name + " must be an integer in range");
  return static_cast<int>(value);
}
void set_nan(double &value) {
  value = std::numeric_limits<double>::quiet_NaN();
}

using DiagnosticInterface = onrobot_gripper_msgs::DiagnosticInterface;

void resetDiagnostics(
    std::array<double, onrobot_gripper_msgs::kDiagnosticInterfaceCount>
        &o_values) {
  for (double &value : o_values) {
    set_nan(value);
  }
  o_values[diagnosticIndex(DiagnosticInterface::StatusValid)] = 0.0;
}
} // namespace

OnRobotThreeFingerSystem::~OnRobotThreeFingerSystem() {
  requestStop();
  stopWorker();
}

hardware_interface::CallbackReturn OnRobotThreeFingerSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS)
    return hardware_interface::CallbackReturn::ERROR;
  m_info = params.hardware_info;
  const hardware_interface::ComponentInfo *diameter = nullptr;
  try {
    const auto resources =
        taskResources(m_info, "grip_diameter", "finger_angle");
    diameter = &resources.task;
    m_diameterJoint = diameter->name;
    m_fingerJoint = resources.physical->name;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"), "%s",
                 error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  m_hasForceCommand = hasCommand(*diameter, hardware_interface::HW_IF_EFFORT);
  size_t extended = 0;
  for (const auto *name : tf::command_names)
    extended += hasCommand(*diameter, name);
  if (extended != 0 && extended != tf::CommandCount)
    return hardware_interface::CallbackReturn::ERROR;
  m_hasExtendedCommands = extended == tf::CommandCount;
  set_nan(m_diameterState);
  set_nan(m_diameterVelocity);
  set_nan(m_fingerAngleState);
  set_nan(m_fingerAngleVelocity);
  set_nan(m_minimumExternalDiameterState);
  set_nan(m_maximumExternalDiameterState);
  resetDiagnostics(m_diagnosticStates);
  try {
    parseParameters();
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                 "Invalid 3FG parameters: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OnRobotThreeFingerSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> out;
  out.emplace_back(m_diameterJoint, hardware_interface::HW_IF_POSITION,
                   &m_diameterState);
  out.emplace_back(m_diameterJoint, hardware_interface::HW_IF_VELOCITY,
                   &m_diameterVelocity);
  out.emplace_back(m_fingerJoint, hardware_interface::HW_IF_POSITION,
                   &m_fingerAngleState);
  out.emplace_back(m_fingerJoint, hardware_interface::HW_IF_VELOCITY,
                   &m_fingerAngleVelocity);
  out.emplace_back(m_diameterJoint, "minimum_external_diameter",
                   &m_minimumExternalDiameterState);
  out.emplace_back(m_diameterJoint, "maximum_external_diameter",
                   &m_maximumExternalDiameterState);
  const auto diameter = std::find_if(
      m_info.gpios.begin(), m_info.gpios.end(),
      [this](const auto &joint) { return joint.name == m_diameterJoint; });
  if (diameter != m_info.gpios.end()) {
    const auto addDiameterState = [&out, this, &diameter](const char *name,
                                                          double *value) {
      if (hasState(*diameter, name))
        out.emplace_back(m_diameterJoint, name, value);
    };
    for (size_t i = 0; i < tf::StateCount; ++i)
      addDiameterState(tf::state_names[i], &m_extraStates[i]);
    addDiameterState("task_position_valid", &m_taskPositionValidState);
    addDiameterState("force_valid", &m_forceValidState);
    addDiameterState("busy", &m_busyState);
    addDiameterState("grip_detected", &m_gripDetectedState);
    addDiameterState("active_mode", &m_activeModeState);
    addDiameterState("connection_state", &m_connectionState);
    addDiameterState("faulted", &m_faultedState);
    addDiameterState("fault_code", &m_faultCodeState);
    addDiameterState("firmware_qualification", &m_firmwareQualificationState);
    addDiameterState("sample_sequence", &m_sampleSequenceState);
    addDiameterState("sample_age", &m_sampleAgeState);
    addDiameterState("successful_cycles", &m_successfulCyclesState);
    addDiameterState("failed_cycles", &m_failedCyclesState);
    addDiameterState("missed_deadlines", &m_missedDeadlinesState);
    addDiameterState("watchdog_stops", &m_watchdogStopsState);
    addDiameterState("reconnects", &m_reconnectsState);
    addDiameterState("last_cycle_duration", &m_lastCycleDurationState);
    for (std::size_t index = 0;
         index < onrobot_gripper_msgs::kDiagnosticInterfaceCount; ++index) {
      if (hasState(*diameter,
                   onrobot_gripper_msgs::kDiagnosticInterfaceNames[index])) {
        out.emplace_back(m_diameterJoint,
                         onrobot_gripper_msgs::kDiagnosticInterfaceNames[index],
                         &m_diagnosticStates[index]);
      }
    }
  }
  const auto angle = std::find_if(
      m_info.joints.begin(), m_info.joints.end(),
      [this](const auto &joint) { return joint.name == m_fingerJoint; });
  if (angle != m_info.joints.end()) {
    if (hasState(*angle, "measured_angular_position"))
      out.emplace_back(m_fingerJoint, "measured_angular_position",
                       &m_measuredFingerAngleState);
    if (hasState(*angle, "measured_angular_velocity"))
      out.emplace_back(m_fingerJoint, "measured_angular_velocity",
                       &m_measuredFingerVelocityState);
    if (hasState(*angle, "position_valid"))
      out.emplace_back(m_fingerJoint, "position_valid",
                       &m_mechanismPositionValidState);
    if (hasState(*angle, "velocity_valid"))
      out.emplace_back(m_fingerJoint, "velocity_valid",
                       &m_mechanismVelocityValidState);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface>
OnRobotThreeFingerSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(m_diameterJoint, hardware_interface::HW_IF_POSITION,
                   &m_diameterCommand);
  if (m_hasForceCommand)
    out.emplace_back(m_diameterJoint, hardware_interface::HW_IF_EFFORT,
                     &m_forceCommand);
  if (m_hasExtendedCommands)
    for (size_t i = 0; i < tf::CommandCount; ++i)
      out.emplace_back(m_diameterJoint, tf::command_names[i],
                       &m_extraCommands[i]);
  return out;
}

hardware_interface::CallbackReturn
OnRobotThreeFingerSystem::on_configure(const rclcpp_lifecycle::State &) {
  if (!stopWorker())
    return hardware_interface::CallbackReturn::ERROR;
  try {
    m_gripper =
        std::make_unique<onrobot::ThreeFingerGripper>(m_model, m_connection);
    reconcileConfiguration();
    const auto initial_state = m_gripper->state();
    publishState(initial_state);
    try {
      publishDiagnostics(m_gripper->diagnostics());
    } catch (const std::exception &error) {
      RCLCPP_WARN(rclcpp::get_logger("onrobot_three_finger_system"),
                  "Initial 3FG diagnostics unavailable: %s", error.what());
    }
    m_diameterCommand = m_diameterState;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                 "3FG configure failed: %s", error.what());
    invalidate();
    m_gripper.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
OnRobotThreeFingerSystem::on_activate(const rclcpp_lifecycle::State &) {
  if (!m_gripper)
    return hardware_interface::CallbackReturn::ERROR;
  if (!stopWorker())
    return hardware_interface::CallbackReturn::ERROR;
  try {
    reconcileConfiguration();
    m_gripper->stop();
    publishState(m_gripper->state());
    m_ioFault.store(false);
    if (read(rclcpp::Time{}, rclcpp::Duration::from_seconds(0.0)) !=
        hardware_interface::return_type::OK)
      return hardware_interface::CallbackReturn::ERROR;
    m_ioFault.store(false);
    m_claimed = m_explicitClaim = false;
    m_seenRequest = m_seenStop = 0;
    m_extraCommands.fill(0);
    {
      std::lock_guard<std::mutex> lock(m_stateMutex);
      m_state.extra[tf::Applied] = m_state.extra[tf::StopAck] =
          m_state.extra[tf::Rejected] = 0;
    }
    m_diameterCommand = m_diameterState;
    m_forceCommand = m_defaultForcePercent;
    {
      std::lock_guard<std::mutex> lock(m_commandMutex);
      // Sequence zero is already applied. Initial read/write cycles do not
      // constitute a new user command.
      m_command = {m_diameterState, m_defaultForcePercent, 0, true, false};
    }
    m_stopPending.store(false);
    m_shutdown.store(false);
    m_worker = std::thread(&OnRobotThreeFingerSystem::workerLoop, this);
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                 "3FG activate failed: %s", error.what());
    invalidate();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
OnRobotThreeFingerSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  return stopWorker() ? hardware_interface::CallbackReturn::SUCCESS
                      : hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::return_type
OnRobotThreeFingerSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
  State state;
  {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    state = m_state;
  }
  if (!state.valid || m_ioFault.load()) {
    m_extraStates.fill(std::numeric_limits<double>::quiet_NaN());
    set_nan(m_diameterState);
    set_nan(m_diameterVelocity);
    set_nan(m_fingerAngleState);
    set_nan(m_fingerAngleVelocity);
    set_nan(m_minimumExternalDiameterState);
    set_nan(m_maximumExternalDiameterState);
    set_nan(m_taskPositionValidState);
    set_nan(m_forceValidState);
    set_nan(m_busyState);
    set_nan(m_gripDetectedState);
    set_nan(m_activeModeState);
    set_nan(m_connectionState);
    set_nan(m_faultedState);
    set_nan(m_faultCodeState);
    set_nan(m_firmwareQualificationState);
    set_nan(m_sampleSequenceState);
    set_nan(m_sampleAgeState);
    set_nan(m_successfulCyclesState);
    set_nan(m_failedCyclesState);
    set_nan(m_missedDeadlinesState);
    set_nan(m_watchdogStopsState);
    set_nan(m_reconnectsState);
    set_nan(m_lastCycleDurationState);
    set_nan(m_measuredFingerAngleState);
    set_nan(m_measuredFingerVelocityState);
    set_nan(m_mechanismPositionValidState);
    set_nan(m_mechanismVelocityValidState);
    resetDiagnostics(m_diagnosticStates);
    return hardware_interface::return_type::ERROR;
  }
  m_extraStates = state.extra;
  m_diameterState = state.diameter_m;
  m_fingerAngleState = state.finger_angle_rad;
  m_minimumExternalDiameterState = state.minimum_external_diameter_m;
  m_maximumExternalDiameterState = state.maximum_external_diameter_m;
  m_taskPositionValidState = 1.0;
  m_forceValidState = 0.0; // 3FG force is a percentage, not Newtons.
  m_activeModeState = 0.0;
  m_connectionState = 3.0; // connected and idle; 3FG has no realtime mode.
  m_faultedState = 0.0;
  m_faultCodeState = 0.0;
  m_firmwareQualificationState = 0.0;
  m_measuredFingerAngleState = state.finger_angle_rad;
  m_mechanismPositionValidState = 1.0;
  m_sampleSequenceState = static_cast<double>(state.sample_sequence);
  m_sampleAgeState = std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - state.stamp)
                         .count();
  m_busyState = state.busy ? 1.0 : 0.0;
  m_gripDetectedState = state.grip_detected ? 1.0 : 0.0;
  if (state.velocity_valid) {
    m_diameterVelocity = state.diameter_velocity_m_s;
    m_fingerAngleVelocity = state.angle_velocity_rad_s;
    m_measuredFingerVelocityState = state.angle_velocity_rad_s;
    m_mechanismVelocityValidState = 1.0;
  } else {
    set_nan(m_diameterVelocity);
    set_nan(m_fingerAngleVelocity);
    set_nan(m_measuredFingerVelocityState);
    m_mechanismVelocityValidState = 0.0;
  }
  resetDiagnostics(m_diagnosticStates);
  if (state.diagnostics_valid) {
    const auto age =
        std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                      state.diagnostics_stamp)
            .count();
    const auto &diagnostics = state.diagnostics;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::StatusValid)] =
        diagnostics.status_valid ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::RawStatus)] =
        diagnostics.raw_status;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::Busy)] =
        diagnostics.busy ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::GripDetected)] =
        diagnostics.grip_detected ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(
        DiagnosticInterface::ThreeFingerForceGripDetected)] =
        diagnostics.force_grip_detected ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(
        DiagnosticInterface::ThreeFingerCalibrationValid)] =
        diagnostics.calibration_valid ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(
        DiagnosticInterface::ThreeFingerGripLost)] =
        diagnostics.grip_lost ? 1.0 : 0.0;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::SampleSequence)] =
        static_cast<double>(state.diagnostics_sequence);
    if (std::isfinite(age) && age >= 0.0)
      m_diagnosticStates[diagnosticIndex(DiagnosticInterface::Age)] = age;
    auto put = [this](DiagnosticInterface i_interface,
                      const onrobot::DiagnosticValue &i_value) {
      if (i_value.valid && std::isfinite(i_value.value))
        m_diagnosticStates[diagnosticIndex(i_interface)] = i_value.value;
    };
    put(DiagnosticInterface::ForcePercent, diagnostics.force_percent);
    if (diagnostics.force_percent.valid &&
        std::isfinite(diagnostics.force_percent.value)) {
      m_diagnosticStates[diagnosticIndex(
          DiagnosticInterface::ForceProvenance)] =
          static_cast<double>(
              static_cast<uint8_t>(diagnostics.force_percent.provenance));
    }
    put(DiagnosticInterface::FingerAngle, diagnostics.finger_angle_rad);
    put(DiagnosticInterface::Diameter, diagnostics.diameter_mm);
    put(DiagnosticInterface::DiameterWithTipOffset,
        diagnostics.diameter_with_tip_offset_mm);
    put(DiagnosticInterface::Voltage24V, diagnostics.voltage_24v_v);
    put(DiagnosticInterface::MotorCurrent, diagnostics.current_24v_a);
    put(DiagnosticInterface::Temperature, diagnostics.temperature_c);
    put(DiagnosticInterface::MinimumExternalAperture,
        diagnostics.minimum_external_diameter_mm);
    put(DiagnosticInterface::MaximumExternalAperture,
        diagnostics.maximum_external_diameter_mm);
    put(DiagnosticInterface::MinimumInternalAperture,
        diagnostics.minimum_internal_diameter_mm);
    put(DiagnosticInterface::MaximumInternalAperture,
        diagnostics.maximum_internal_diameter_mm);
    put(DiagnosticInterface::CurrentExternalAperture,
        diagnostics.current_external_diameter_mm);
    put(DiagnosticInterface::CurrentInternalAperture,
        diagnostics.current_internal_diameter_mm);
    put(DiagnosticInterface::FingertipOffset, diagnostics.fingertip_offset_mm);
    put(DiagnosticInterface::BoostPowerLimit, diagnostics.boost_power_limit_w);
    m_diagnosticStates[diagnosticIndex(
        DiagnosticInterface::ThreeFingerPosition)] =
        diagnostics.fingertip_position;
    m_diagnosticStates[diagnosticIndex(DiagnosticInterface::StatisticsValid)] =
        0.0;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn
OnRobotThreeFingerSystem::on_error(const rclcpp_lifecycle::State &state) {
  return on_deactivate(state);
}
hardware_interface::CallbackReturn
OnRobotThreeFingerSystem::on_shutdown(const rclcpp_lifecycle::State &state) {
  return on_deactivate(state);
}
hardware_interface::return_type
OnRobotThreeFingerSystem::perform_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &stop) {
  auto contains = [this](const auto &names, const char *name) {
    return std::find(names.begin(), names.end(),
                     m_diameterJoint + "/" + name) != names.end();
  };
  if (contains(stop, "position")) {
    m_claimed = m_explicitClaim = false;
    requestStop();
  }
  if (contains(start, "position")) {
    m_diameterCommand = m_diameterState;
    m_forceCommand = m_defaultForcePercent;
    {
      std::lock_guard<std::mutex> lock(m_commandMutex);
      // Seed the old position-only interface without issuing a Move. Preserve
      // any Stop still waiting for the worker during a controller switch.
      m_command.diameter_m = m_diameterCommand;
      m_command.force_percent = m_forceCommand;
      m_command.available = false;
    }
    m_claimed = true;
    m_explicitClaim = contains(start, tf::command_names[tf::Request]);
    // The next owner must issue a new request; old numeric handles are not
    // commands.
    if (tf::sequence(m_extraCommands[tf::Request]))
      m_seenRequest = m_extraCommands[tf::Request];
    if (tf::sequence(m_extraCommands[tf::Stop]))
      m_seenStop = m_extraCommands[tf::Stop];
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
OnRobotThreeFingerSystem::write(const rclcpp::Time &,
                                const rclcpp::Duration &) {
  if (!m_gripper || m_ioFault.load())
    return hardware_interface::return_type::ERROR;
  if (m_hasExtendedCommands && !m_claimed)
    return hardware_interface::return_type::OK;
  const bool explicit_request = m_explicitClaim;
  if (explicit_request) {
    if (!tf::sequence(m_extraCommands[tf::Stop]) ||
        !tf::sequence(m_extraCommands[tf::Request])) {
      requestStop();
      return hardware_interface::return_type::ERROR;
    }
    if (m_extraCommands[tf::Stop] > m_seenStop) {
      m_seenStop = m_extraCommands[tf::Stop];
      m_seenRequest = std::max(m_seenRequest, m_extraCommands[tf::Request]);
      requestStop(static_cast<uint64_t>(m_seenStop));
      return hardware_interface::return_type::OK;
    }
    if (m_extraCommands[tf::Request] <= m_seenRequest)
      return hardware_interface::return_type::OK;
    if (m_stopPending.load())
      return hardware_interface::return_type::OK;
    m_seenRequest = m_extraCommands[tf::Request];
  }
  if (m_stopPending.load())
    return hardware_interface::return_type::OK;
  State state;
  {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    state = m_state;
  }
  const bool internal = explicit_request && m_extraCommands[tf::GripType] == 1;
  const double low = internal ? state.extra[tf::MinimumInternal]
                              : state.minimum_external_diameter_m;
  const double high = internal ? state.extra[tf::MaximumInternal]
                               : state.maximum_external_diameter_m;
  const double force =
      m_hasForceCommand ? m_forceCommand : m_defaultForcePercent;
  if (!explicit_request && !std::isfinite(m_diameterCommand)) {
    m_diameterCommand = state.diameter_m;
    std::lock_guard<std::mutex> lock(m_commandMutex);
    m_command.diameter_m = m_diameterCommand;
    m_command.force_percent = force;
    m_command.available = false;
    return hardware_interface::return_type::OK;
  }
  const bool valid_kind =
      !explicit_request || ((m_extraCommands[tf::GripType] == 0 ||
                             m_extraCommands[tf::GripType] == 1) &&
                            (m_extraCommands[tf::Operation] == 0 ||
                             m_extraCommands[tf::Operation] == 1));
  const auto age = std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - state.stamp)
                       .count();
  if (!state.valid || age > 0.5 || !valid_kind ||
      !std::isfinite(m_diameterCommand) || m_diameterCommand < low ||
      m_diameterCommand > high || !std::isfinite(force) || force < 1 ||
      force > 100 ||
      (explicit_request && state.extra[tf::CalibrationValid] != 1)) {
    if (explicit_request) {
      {
        std::lock_guard<std::mutex> lock(m_stateMutex);
        m_state.extra[tf::Rejected] = m_seenRequest;
      }
      requestStop();
    }
    if (!m_hasRejectedDiameterCommand ||
        m_lastRejectedDiameterCommand != m_diameterCommand) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                   "Rejected 3FG command: check feedback, calibration, "
                   "diameter bounds and force (1-100 percent)");
      m_lastRejectedDiameterCommand = m_diameterCommand;
      m_hasRejectedDiameterCommand = true;
    }
    return hardware_interface::return_type::OK;
  }
  m_hasRejectedDiameterCommand = false;
  std::lock_guard<std::mutex> lock(m_commandMutex);
  if (!explicit_request && m_command.diameter_m == m_diameterCommand &&
      m_command.force_percent == force)
    return hardware_interface::return_type::OK;
  m_command = {m_diameterCommand,
               force,
               m_command.seq + 1,
               true,
               false,
               internal ? onrobot::ThreeFingerGripType::Internal
                        : onrobot::ThreeFingerGripType::External,
               explicit_request && m_extraCommands[tf::Operation] == 1
                   ? onrobot::ThreeFingerDiameterCommand::Grip
                   : onrobot::ThreeFingerDiameterCommand::Move,
               explicit_request ? static_cast<uint64_t>(m_seenRequest) : 0,
               0};
  return hardware_interface::return_type::OK;
}

void OnRobotThreeFingerSystem::workerLoop() {
  uint64_t applied = 0;
  auto next = std::chrono::steady_clock::now();
  auto nextDiagnostics = next;
  while (true) {
    Command command;
    {
      std::lock_guard<std::mutex> lock(m_commandMutex);
      command = m_command;
    }
    try {
      if (command.stop && command.seq != applied) {
        m_gripper->stop();
        applied = command.seq;
        {
          std::lock_guard<std::mutex> lock(m_commandMutex);
          if (m_command.seq == command.seq)
            m_stopPending.store(false);
        }
      } else if (command.available && command.seq != applied) {
        m_gripper->moveDiameter({command.grip_type, command.operation,
                                 command.diameter_m * 1000.0,
                                 command.force_percent});
        applied = command.seq;
      }
      publishState(m_gripper->state());
      {
        std::lock_guard<std::mutex> lock(m_stateMutex);
        if (command.stop_request && command.seq == applied)
          m_state.extra[tf::StopAck] = command.stop_request;
        if (command.request && command.seq == applied && !command.stop)
          m_state.extra[tf::Applied] = command.request;
      }
      if (std::chrono::steady_clock::now() >= nextDiagnostics) {
        try {
          publishDiagnostics(m_gripper->diagnostics());
        } catch (const std::exception &error) {
          std::lock_guard<std::mutex> lock(m_stateMutex);
          m_state.diagnostics_valid = false;
          RCLCPP_WARN(rclcpp::get_logger("onrobot_three_finger_system"),
                      "3FG diagnostics unavailable: %s", error.what());
        }
        nextDiagnostics =
            std::chrono::steady_clock::now() + std::chrono::seconds(1);
      }
    } catch (const onrobot::DeviceError &error) {
      applied = command.seq;
      if (error.code() == onrobot::ErrorCode::InvalidArgument) {
        {
          std::lock_guard<std::mutex> lock(m_stateMutex);
          m_state.extra[tf::Rejected] = command.request;
        }
        requestStop();
        RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                     "Rejected 3FG command: %s", error.what());
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                     "3FG worker failed: %s", error.what());
        m_ioFault.store(true);
        invalidate();
      }
    } catch (const std::exception &error) {
      RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                   "3FG worker failed: %s", error.what());
      m_ioFault.store(true);
      invalidate();
    }
    if (m_ioFault.load()) {
      try {
        m_gripper->stop();
      } catch (...) { /* Reported fault remains latched. */
      }
      break;
    }
    if (m_shutdown.load())
      break;
    next += m_pollPeriod;
    const auto now = std::chrono::steady_clock::now();
    if (now < next)
      std::this_thread::sleep_until(next);
    else
      next = now;
  }
}

void OnRobotThreeFingerSystem::publishState(
    const onrobot::ThreeFingerState &source) {
  State state;
  state.diameter_m = source.current_external_diameter_mm / 1000.0;
  // A model travel limit must not replace measured feedback. Small differences
  // from CAD are useful for diagnosing mounting or calibration mismatches.
  state.finger_angle_rad = m_urdfFingerAngleScale * source.finger_angle_rad +
                           m_urdfFingerAngleOffset;
  state.minimum_external_diameter_m =
      source.minimum_external_diameter_mm / 1000.0;
  state.maximum_external_diameter_m =
      source.maximum_external_diameter_mm / 1000.0;
  if (m_minimumCenterDiameter > 0.0) {
    // Derive the configured tip offset from fixed limits. The separately
    // rounded moving diameters differ by one count at some positions; using
    // those would make a stationary carrier limit fluctuate during motion.
    const double tip_offset =
        (source.maximum_diameter_mm - source.maximum_external_diameter_mm) / 1000.0;
    state.minimum_external_diameter_m = std::max(
        state.minimum_external_diameter_m,
        std::ceil((m_minimumCenterDiameter - tip_offset) * 10000.0) / 10000.0);
  }
  state.extra[tf::InternalDiameter] =
      source.current_internal_diameter_mm / 1000.0;
  state.extra[tf::MinimumInternal] =
      source.minimum_internal_diameter_mm / 1000.0;
  state.extra[tf::MaximumInternal] =
      source.maximum_internal_diameter_mm / 1000.0;
  if (m_minimumCenterDiameter > 0.0) {
    const double offset =
        (source.maximum_internal_diameter_mm - source.maximum_diameter_mm) / 1000.0;
    state.extra[tf::MinimumInternal] = std::max(
        state.extra[tf::MinimumInternal],
        std::ceil((m_minimumCenterDiameter + offset) * 10000.0) / 10000.0);
  }
  state.extra[tf::ForcePercent] = source.force_percent;
  state.extra[tf::ForceGripDetected] = source.force_grip_detected ? 1 : 0;
  state.extra[tf::CalibrationValid] = source.calibration_valid ? 1 : 0;
  state.extra[tf::GripLost] = source.grip_lost ? 1 : 0;
  state.extra[tf::MoveObstructed] = 0;
  state.extra[tf::GripSupported] = 1;
  state.extra[tf::RecoveredStop] = 0;
  state.fingertip_position = source.fingertip_position;
  state.stamp = std::chrono::steady_clock::now();
  state.busy = source.busy;
  state.grip_detected = source.grip_detected;
  state.valid =
      std::isfinite(state.diameter_m) &&
      std::isfinite(state.finger_angle_rad) &&
      std::isfinite(state.minimum_external_diameter_m) &&
      std::isfinite(state.maximum_external_diameter_m) &&
      state.minimum_external_diameter_m >= 0.0 &&
      state.maximum_external_diameter_m >= state.minimum_external_diameter_m;
  if (m_hasExtendedCommands)
    state.valid =
        state.valid && std::isfinite(state.extra[tf::InternalDiameter]) &&
        std::isfinite(state.extra[tf::MinimumInternal]) &&
        std::isfinite(state.extra[tf::MaximumInternal]) &&
        state.extra[tf::MinimumInternal] >= 0 &&
        state.extra[tf::MaximumInternal] >= state.extra[tf::MinimumInternal] &&
        state.extra[tf::InternalDiameter] >= state.diameter_m;
  if (m_minimumCenterDiameter > 0.0)
    state.valid = state.valid && std::isfinite(source.diameter_mm) &&
                  source.diameter_mm >= source.current_external_diameter_mm &&
                  std::isfinite(source.maximum_diameter_mm) &&
                  source.maximum_diameter_mm >= source.maximum_external_diameter_mm &&
                  (!m_hasExtendedCommands ||
                   source.maximum_internal_diameter_mm >= source.maximum_diameter_mm);
  state.extra[tf::BackendReady] = state.valid ? 1 : 0;
  std::lock_guard<std::mutex> lock(m_stateMutex);
  for (auto i : {tf::Applied, tf::StopAck, tf::Rejected})
    state.extra[i] = m_state.extra[i];
  state.sample_sequence = m_state.sample_sequence + 1;
  if (m_state.valid) {
    const double seconds =
        std::chrono::duration<double>(state.stamp - m_state.stamp).count();
    if (seconds > 0.0) {
      state.diameter_velocity_m_s =
          (state.diameter_m - m_state.diameter_m) / seconds;
      state.angle_velocity_rad_s =
          (state.finger_angle_rad - m_state.finger_angle_rad) / seconds;
      state.velocity_valid = std::isfinite(state.diameter_velocity_m_s) &&
                             std::isfinite(state.angle_velocity_rad_s);
    }
  }
  // Diagnostics are refreshed at a lower rate than the motion state. Keep
  // the last coherent device snapshot while publishing the next state sample.
  state.diagnostics = m_state.diagnostics;
  state.diagnostics_stamp = m_state.diagnostics_stamp;
  state.diagnostics_sequence = m_state.diagnostics_sequence;
  state.diagnostics_valid = m_state.diagnostics_valid;
  m_state = state;
}

void OnRobotThreeFingerSystem::publishDiagnostics(
    const onrobot::ThreeFingerDiagnostics &source) {
  std::lock_guard<std::mutex> lock(m_stateMutex);
  m_state.diagnostics = source;
  m_state.diagnostics_stamp = std::chrono::steady_clock::now();
  ++m_state.diagnostics_sequence;
  m_state.diagnostics_valid = source.status_valid;
}

void OnRobotThreeFingerSystem::invalidate() noexcept {
  std::lock_guard<std::mutex> lock(m_stateMutex);
  m_state.valid = false;
}
void OnRobotThreeFingerSystem::requestStop(uint64_t sequence) noexcept {
  std::lock_guard<std::mutex> lock(m_commandMutex);
  m_command = {m_command.diameter_m, m_command.force_percent, m_command.seq + 1,
               false, true};
  m_command.stop_request = sequence;
  m_stopPending.store(true);
}
bool OnRobotThreeFingerSystem::stopWorker() noexcept {
  if (!m_worker.joinable())
    return true;
  requestStop();
  m_shutdown.store(true);
  m_worker.join();
  // Shutdown can arrive after the worker copied its command. Send Stop after
  // joining so even an in-flight MOVE is followed by Stop before we return.
  try {
    m_gripper->stop();
    return true;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_system"),
                 "3FG shutdown Stop failed: %s", error.what());
    invalidate();
    return false;
  }
}
bool OnRobotThreeFingerSystem::hasCommand(
    const hardware_interface::ComponentInfo &joint,
    const std::string &name) const {
  return std::any_of(
      joint.command_interfaces.begin(), joint.command_interfaces.end(),
      [&name](const auto &interface) { return interface.name == name; });
}
bool OnRobotThreeFingerSystem::hasState(
    const hardware_interface::ComponentInfo &joint,
    const std::string &name) const {
  return std::any_of(
      joint.state_interfaces.begin(), joint.state_interfaces.end(),
      [&name](const auto &interface) { return interface.name == name; });
}

void OnRobotThreeFingerSystem::reconcileConfiguration() {
  if (m_hasRequestedFingerSettings) {
    onrobot::ThreeFingerConfigurationReport report;
    try {
      report = m_gripper->configureFingers(m_requestedFingerSettings,
                                           m_configurationPolicy);
    } catch (const onrobot::ThreeFingerConfigurationError &error) {
      if (error.report().writes_attempted != 0)
        RCLCPP_WARN(rclcpp::get_logger("onrobot_three_finger_system"),
                     "3FG configuration failed after attempting to update settings; "
                     "check the device settings before restarting");
      throw;
    }
    if (report.status == onrobot::FingerConfigurationStatus::Updated)
      RCLCPP_WARN(rclcpp::get_logger("onrobot_three_finger_system"),
                   "Updated 3FG finger settings to match the selected assembly; "
                   "verified device readback");
  } else {
    // Compatibility with control descriptions that declare only a mounting.
    const auto state = m_gripper->state();
    if (state.fingertip_position != m_expectedFingertipPosition)
      throw std::invalid_argument(
          "fingertip_position does not match the device; verify the physical "
          "mounting and relaunch with its matching configuration");
  }
}

bool OnRobotThreeFingerSystem::parseParameters() {
  const auto model = parameter(m_info, "model", "3fg25");
  if (model == "3fg25")
    m_model = onrobot::Model::ThreeFG25;
  else if (model == "3fg15")
    m_model = onrobot::Model::ThreeFG15;
  else
    throw std::invalid_argument("model must be '3fg15' or '3fg25'");
  m_defaultForcePercent = number(m_info, "default_force_percent", 20.0);
  m_urdfFingerAngleScale = number(m_info, "urdf_finger_angle_scale", -1.0);
  m_urdfFingerAngleOffset = number(m_info, "urdf_finger_angle_offset", 2.70526);
  m_urdfFingerAngleMinimum = number(m_info, "urdf_finger_angle_minimum", 0.0);
  m_urdfFingerAngleMaximum =
      number(m_info, "urdf_finger_angle_maximum", 2.70526);
  m_expectedFingertipPosition = integer(m_info, "fingertip_position", 3);
  m_minimumCenterDiameter = number(m_info, "minimum_center_diameter_m", 0.0);
  const auto policy = parameter(m_info, "configuration_mismatch_policy", "update");
  if (policy != "update" && policy != "reject")
    throw std::invalid_argument("configuration_mismatch_policy must be update or reject");
  m_configurationPolicy = policy == "update"
      ? onrobot::ConfigurationMismatchPolicy::Update
      : onrobot::ConfigurationMismatchPolicy::Reject;
  const std::array<std::string, 3> setting_names{
      "finger_length_m", "finger_height_m", "fingertip_diameter_m"};
  size_t supplied = 0;
  for (const auto &name : setting_names)
    supplied += m_info.hardware_parameters.count(name);
  if (supplied != 0 && supplied != setting_names.size())
    throw std::invalid_argument("3FG finger settings require length, height and tip diameter together");
  m_hasRequestedFingerSettings = supplied != 0;
  if (m_hasRequestedFingerSettings) {
    const double length = number(m_info, "finger_length_m", 0.0) * 1000.0;
    const double height = number(m_info, "finger_height_m", 0.0) * 1000.0;
    const double diameter = number(m_info, "fingertip_diameter_m", 0.0) * 1000.0;
    if (length <= 0 || height <= 0 || diameter <= 0)
      throw std::invalid_argument("3FG finger dimensions must be positive");
    m_requestedFingerSettings.finger_length_mm = length;
    m_requestedFingerSettings.finger_height_mm = height;
    m_requestedFingerSettings.fingertip_diameter_mm = diameter;
    m_requestedFingerSettings.fingertip_position = m_expectedFingertipPosition;
  }
  const int poll_ms = integer(m_info, "poll_period_ms", 20);
  if (m_defaultForcePercent < 1.0 || m_defaultForcePercent > 100.0 ||
      poll_ms <= 0 || !std::isfinite(m_urdfFingerAngleScale) ||
      !std::isfinite(m_urdfFingerAngleOffset) ||
      !std::isfinite(m_urdfFingerAngleMinimum) ||
      !std::isfinite(m_urdfFingerAngleMaximum) ||
      m_urdfFingerAngleScale == 0.0 || m_expectedFingertipPosition < 1 ||
      m_expectedFingertipPosition > 3 ||
      !std::isfinite(m_minimumCenterDiameter) ||
      m_minimumCenterDiameter < 0.0 ||
      m_urdfFingerAngleMinimum >= m_urdfFingerAngleMaximum)
    throw std::invalid_argument("3FG force, visual-angle mapping, fingertip "
                                "position, or poll period is invalid");
  const int slave = integer(m_info, "slave_id", 65);
  const onrobot::Timeout timeout{integer(m_info, "connect_timeout_ms", 1000),
                                 integer(m_info, "read_timeout_ms", 1000),
                                 integer(m_info, "write_timeout_ms", 1000)};
  if (slave < 65 || slave > 67 || timeout.connect_ms <= 0 ||
      timeout.read_ms <= 0 || timeout.write_ms <= 0)
    throw std::invalid_argument(
        "3FG slave id or connection timeout is invalid");
  const auto selectedSlave = static_cast<onrobot::ModbusSlaveId>(slave);
  const auto transport = parameter(m_info, "transport", "tcp");
  if (transport == "tcp") {
    const auto host = parameter(m_info, "host", "127.0.0.1");
    const int port = integer(m_info, "port", 502);
    if (host.empty() || port < 1 || port > 65535)
      throw std::invalid_argument("3FG TCP host or port is invalid");
    m_connection =
        onrobot::tcp(host, static_cast<uint16_t>(port), selectedSlave, timeout);
  } else if (transport == "rtu") {
    const auto device = parameter(m_info, "serial_device", "/dev/ttyUSB0");
    const int baud = integer(m_info, "baud_rate", 1000000);
    const auto parity = parameter(m_info, "rtu_parity", "even");
    if (device.empty() || (baud != 115200 && baud != 1000000) ||
        parity != "even")
      throw std::invalid_argument(
          "3FG serial device, baud rate or RTU parity is invalid");
    m_connection =
        onrobot::rtu(device,
                     baud == 115200 ? onrobot::ModbusBaudRate::B115200
                                    : onrobot::ModbusBaudRate::B1000000,
                     selectedSlave, timeout, onrobot::ModbusRtuParity::Even);
  } else {
    throw std::invalid_argument("transport must be 'tcp' or 'rtu'");
  }
  m_pollPeriod = std::chrono::milliseconds(poll_ms);
  return true;
}
} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotThreeFingerSystem,
                       hardware_interface::SystemInterface)
