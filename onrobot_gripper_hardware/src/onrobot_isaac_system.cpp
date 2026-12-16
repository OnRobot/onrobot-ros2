#include "onrobot_gripper_hardware/task_resources.hpp"
#include "onrobot_gripper_hardware/onrobot_isaac_system.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <random>
#include <stdexcept>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include <onrobot_tool_api/result.hpp>

#include "onrobot_gripper_hardware/command_sequence.hpp"

namespace onrobot_gripper_hardware {
namespace {

double nan() { return std::numeric_limits<double>::quiet_NaN(); }

using DiagnosticInterface = onrobot_gripper_msgs::DiagnosticInterface;

void setDiagnostic(
    std::array<double, onrobot_gripper_msgs::kDiagnosticInterfaceCount> &
        io_values,
    DiagnosticInterface i_interface, double i_value) {
  io_values[onrobot_gripper_msgs::diagnosticIndex(i_interface)] = i_value;
}

int64_t sourceStampNanoseconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
}

double faultCode(onrobot::ErrorCode code) { return static_cast<double>(code); }

double finiteParameter(const hardware_interface::HardwareInfo &info,
                       const std::string &name, double fallback) {
  const auto item = info.hardware_parameters.find(name);
  if (item == info.hardware_parameters.end()) {
    return fallback;
  }
  size_t consumed = 0;
  const double value = std::stod(item->second, &consumed);
  if (consumed != item->second.size() || !std::isfinite(value)) {
    throw std::invalid_argument(name + " must be finite");
  }
  return value;
}

std::string stringParameter(const hardware_interface::HardwareInfo &info,
                            const std::string &name,
                            const std::string &fallback) {
  const auto item = info.hardware_parameters.find(name);
  return item == info.hardware_parameters.end() ? fallback : item->second;
}


} // namespace

hardware_interface::CallbackReturn OnRobotIsaacSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  info_ = params.hardware_info;
  if (info_.is_async) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_isaac_system"),
                 "Recovery protocol requires synchronous hardware read/update/write");
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    const auto model = stringParameter(info_, "model", "");
    if (model != "2fg7" && model != "2fg14" && model != "rg2" &&
        model != "rg6") {
      throw std::invalid_argument(
          "Isaac backend supports models 2fg7, 2fg14, rg2, and rg6");
    }
    rg_model_ = model == "rg2" || model == "rg6";
    if (model == "2fg14") {
      realtime_force_min_ = 40.0;
      realtime_force_max_ = 196.0;
    }
    const auto resources = taskResources(info_, "grip_stroke",
                                         rg_model_ ? "finger_joint" : "finger_stroke");
    task_gpio_ = resources.task;
    task_joint_ = resources.task.name;
    conventional_claim_.configure(task_joint_);
    physical_joint_ = resources.physical->name;
    isaac_joint_ = stringParameter(info_, "isaac_joint", "finger_stroke");
    command_topic_ = stringParameter(info_, "isaac_joint_commands_topic",
                                     "isaac_joint_commands");
    state_topic_ = stringParameter(info_, "isaac_joint_states_topic",
                                   "isaac_joint_states");
    task_min_m_ = finiteParameter(info_, "task_min_m", 0.0);
    task_max_m_ = finiteParameter(info_, "task_max_m", 0.073);
    physical_min_m_ = finiteParameter(info_, "physical_min_m", 0.0);
    physical_max_m_ = finiteParameter(info_, "physical_max_m", 0.019);
    raw_min_m_ = finiteParameter(info_, "raw_linear_min_mm", 1.0) / 1000.0;
    raw_max_m_ = finiteParameter(info_, "raw_linear_max_mm", 39.0) / 1000.0;
    const double timeout_ms =
        finiteParameter(info_, "isaac_state_timeout_ms", 250.0);
    if (task_max_m_ <= task_min_m_ || physical_max_m_ <= physical_min_m_ ||
        raw_max_m_ <= raw_min_m_ || timeout_ms <= 0.0 || isaac_joint_.empty() ||
        command_topic_.empty() || state_topic_.empty()) {
      throw std::invalid_argument(
          "Isaac coordinate or topic parameters invalid");
    }
    state_timeout_ = std::chrono::milliseconds(
        static_cast<std::chrono::milliseconds::rep>(timeout_ms));
    if (info_.hardware_parameters.count("assembly_profile_yaml")) {
      assembly_profile_ = std::make_unique<onrobot_gripper_description::GripperProfile>(
          onrobot_gripper_description::GripperProfile::loadText(
              info_.hardware_parameters.at("assembly_profile_yaml")));
      if (!rg_model_ || assembly_profile_->model() != model ||
          assembly_profile_->map().law() != onrobot_gripper_description::LawType::RgSine ||
          std::abs(task_min_m_ - assembly_profile_->safeAperture().minimum) > 1e-12 ||
          std::abs(task_max_m_ - assembly_profile_->safeAperture().maximum) > 1e-12 ||
          std::abs(physical_min_m_ - assembly_profile_->safeJoint().minimum) > 1e-12 ||
          std::abs(physical_max_m_ - assembly_profile_->safeJoint().maximum) > 1e-12)
        throw std::invalid_argument("Isaac RG consumer differs from assembly profile");
    } else if (rg_model_) {
      rg_kinematics_ = std::make_unique<RgCadKinematics>(model == "rg6");
      // The standard USD and URDF share CAD joint frames. Restrict the usable
      // gap to their physical travel; never rescale the linkage to a rating.
      if (physical_min_m_ < 0.0 ||
          physical_max_m_ >= rg_kinematics_->cadZeroPhase() + std::acos(0.0)) {
        throw std::invalid_argument("RG physical travel must be in its opening branch");
      }
      task_min_m_ = std::max({0.0, task_min_m_,
          rg_kinematics_->fingerAngleToWidth(physical_min_m_)});
      task_max_m_ = std::min(task_max_m_,
          rg_kinematics_->fingerAngleToWidth(physical_max_m_));
      if (task_min_m_ >= task_max_m_) {
        throw std::invalid_argument("RG task range does not intersect the fingertip gap range");
      }
      physical_min_m_ = rg_kinematics_->widthToFingerAngle(task_min_m_);
      physical_max_m_ = rg_kinematics_->widthToFingerAngle(task_max_m_);
    }
    if (info_.hardware_parameters.count("internal_span_offset_m") &&
        std::abs((task_max_m_ - task_min_m_) / (physical_max_m_ - physical_min_m_) - 2.0) > 1e-10)
      throw std::invalid_argument("internal contact mapping requires the unscaled 2FG physical travel");
    contact_spans_.configure(info_, !rg_model_, task_min_m_, task_max_m_);
    internal_grip_command_.configure(task_gpio_, !rg_model_ && contact_spans_.enabled());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_logger(), "Invalid Isaac backend parameters: %s",
                 error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // No simulator state is implied before a received sample. In particular,
  // do not seed the command with the maximum aperture: Isaac may start with a
  // closed or unknown articulation and moving it would be unsolicited.
  position_state_ = nan();
  position_command_ = nan();
  physical_position_state_ = nan();
  measured_mechanism_position_state_ = nan();
  minimum_task_aperture_state_ = task_min_m_;
  maximum_task_aperture_state_ = task_max_m_;
  realtime_mode_command_ = nan();
  realtime_task_position_command_ = nan();
  realtime_task_velocity_command_ = nan();
  realtime_force_command_ = nan();
  realtime_sequence_command_ = nan();
  fault_recovery_sequence_command_ = nan();
  fault_recovery_sequence_ack_state_ = 0.0;
  fault_recovery_admission_state_ = 0.0;
  stop_sequence_command_ = nan();
  received_physical_velocity_ = nan();
  sample_age_state_ = nan();
  effort_state_ = nan();
  diagnostic_states_.fill(nan());
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OnRobotIsaacSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  contact_spans_.exportDeclared(task_gpio_, result);
  for (std::size_t i = 0; i < onrobot_gripper_msgs::recovery::Count; ++i) {
    const auto name = onrobot_gripper_msgs::recovery::names[i];
    if (hasState(task_gpio_, name)) result.emplace_back(task_joint_, name, &recovery_state_.values[i]);
  }
  result.emplace_back(task_joint_, hardware_interface::HW_IF_POSITION,
                      &position_state_);
  result.emplace_back(task_joint_, hardware_interface::HW_IF_VELOCITY,
                      &velocity_state_);
  if (hasState(task_gpio_, hardware_interface::HW_IF_EFFORT)) {
    result.emplace_back(task_joint_, hardware_interface::HW_IF_EFFORT,
                        &effort_state_);
  }
  if (hasState(task_gpio_, "task_position_valid")) {
    result.emplace_back(task_joint_, "task_position_valid",
                        &task_position_valid_state_);
    result.emplace_back(task_joint_, "force_valid", &force_valid_state_);
    result.emplace_back(task_joint_, "busy", &busy_state_);
    result.emplace_back(task_joint_, "grip_detected", &grip_detected_state_);
    if (hasState(task_gpio_, "safety_status_valid")) {
      result.emplace_back(task_joint_, "safety_status_valid",
                          &safety_status_valid_state_);
      result.emplace_back(task_joint_, "safety_1_pushed",
                          &safety_1_pushed_state_);
      result.emplace_back(task_joint_, "safety_1_triggered",
                          &safety_1_triggered_state_);
      result.emplace_back(task_joint_, "safety_2_pushed",
                          &safety_2_pushed_state_);
      result.emplace_back(task_joint_, "safety_2_triggered",
                          &safety_2_triggered_state_);
      result.emplace_back(task_joint_, "safety_dc_error",
                          &safety_dc_error_state_);
    }
    result.emplace_back(task_joint_, "active_mode", &active_mode_state_);
    result.emplace_back(task_joint_, "connection_state", &connection_state_);
    result.emplace_back(task_joint_, "faulted", &faulted_state_);
    if (hasState(task_gpio_,
                 "fault_recovery_command_sequence_ack")) {
      result.emplace_back(task_joint_,
                          "fault_recovery_command_sequence_ack",
                          &fault_recovery_sequence_ack_state_);
    }
    if (hasState(task_gpio_, "fault_recovery_command_admission")) {
      result.emplace_back(task_joint_, "fault_recovery_command_admission",
                          &fault_recovery_admission_state_);
    }
    result.emplace_back(task_joint_, "fault_code", &fault_code_state_);
    if (hasState(task_gpio_, "firmware_qualification")) {
      result.emplace_back(task_joint_, "firmware_qualification",
                          &firmware_qualification_state_);
    }
    if (hasState(task_gpio_, "realtime_force_control_available")) {
      result.emplace_back(task_joint_, "realtime_force_control_available",
                          &realtime_force_control_available_);
    }
    result.emplace_back(task_joint_, "sample_sequence",
                        &sample_sequence_state_);
    result.emplace_back(task_joint_, "sample_age", &sample_age_state_);
    result.emplace_back(task_joint_, "requested_command_sequence",
                        &requested_command_sequence_state_);
    if (hasState(task_gpio_, "realtime_stop_ack_sequence"))
      result.emplace_back(task_joint_, "realtime_stop_ack_sequence", &realtime_stop_ack_);
    result.emplace_back(task_joint_, "applied_command_sequence",
                        &applied_command_sequence_state_);
    result.emplace_back(task_joint_, "successful_cycles",
                        &successful_cycles_state_);
    result.emplace_back(task_joint_, "failed_cycles", &failed_cycles_state_);
    result.emplace_back(task_joint_, "missed_deadlines",
                        &missed_deadlines_state_);
    result.emplace_back(task_joint_, "watchdog_stops", &watchdog_stops_state_);
    result.emplace_back(task_joint_, "reconnects", &reconnects_state_);
    result.emplace_back(task_joint_, "last_cycle_duration",
                        &last_cycle_duration_state_);
  }
  result.emplace_back(task_joint_, "minimum_task_aperture",
                      &minimum_task_aperture_state_);
  result.emplace_back(task_joint_, "maximum_task_aperture",
                      &maximum_task_aperture_state_);
  result.emplace_back(physical_joint_, hardware_interface::HW_IF_POSITION,
                      &physical_position_state_);
  result.emplace_back(physical_joint_, hardware_interface::HW_IF_VELOCITY,
                      &physical_velocity_state_);
  result.emplace_back(physical_joint_,
                      rg_model_ ? "measured_angular_position"
                                : "measured_position",
                      &measured_mechanism_position_state_);
  result.emplace_back(physical_joint_,
                      rg_model_ ? "measured_angular_velocity"
                                : "measured_velocity",
                      &measured_mechanism_velocity_state_);
  result.emplace_back(physical_joint_, "position_valid",
                      &mechanism_position_valid_state_);
  result.emplace_back(physical_joint_, "velocity_valid",
                      &mechanism_velocity_valid_state_);
  for (std::size_t index = 0;
       index < onrobot_gripper_msgs::kDiagnosticInterfaceCount; ++index) {
    const auto name = onrobot_gripper_msgs::kDiagnosticInterfaceNames[index];
    if (hasState(task_gpio_, name)) {
      result.emplace_back(task_joint_, name, &diagnostic_states_[index]);
    }
  }
  return result;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
OnRobotIsaacSystem::on_export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  internal_grip_command_.exportInterfaces(task_joint_, result);
  result.emplace_back(task_joint_, hardware_interface::HW_IF_POSITION,
                      &position_command_);
  if (hasCommand(task_gpio_, hardware_interface::HW_IF_EFFORT)) {
    result.emplace_back(task_joint_, hardware_interface::HW_IF_EFFORT,
                        &effort_command_);
  }
  if (hasCommand(task_gpio_, "realtime_mode")) {
    result.emplace_back(task_joint_, "realtime_mode", &realtime_mode_command_);
    result.emplace_back(task_joint_, "realtime_task_position",
                        &realtime_task_position_command_);
    if (hasCommand(task_gpio_, "realtime_task_velocity")) {
      result.emplace_back(task_joint_, "realtime_task_velocity",
                          &realtime_task_velocity_command_);
    }
    if (hasCommand(task_gpio_,
                   "realtime_mechanism_angular_velocity")) {
      result.emplace_back(task_joint_, "realtime_mechanism_angular_velocity",
                          &realtime_task_velocity_command_);
    }
    result.emplace_back(task_joint_, "realtime_force",
                        &realtime_force_command_);
    result.emplace_back(task_joint_, "realtime_command_sequence",
                        &realtime_sequence_command_);
  }
  if (hasCommand(task_gpio_, "fault_recovery_command_sequence")) {
    result.emplace_back(task_joint_, "fault_recovery_command_sequence",
                        &fault_recovery_sequence_command_);
  }
  if (hasCommand(task_gpio_, "stop_command_sequence")) {
    result.emplace_back(task_joint_, "stop_command_sequence",
                        &stop_sequence_command_);
  }
  if (hasCommand(task_gpio_, "conventional_command_sequence")) {
    result.emplace_back(task_joint_, "conventional_command_sequence",
                        &conventional_sequence_command_);
  }
  return command_stop_gate_.export_interfaces(std::move(result));
}

hardware_interface::return_type OnRobotIsaacSystem::perform_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &stop) {
  const auto realtime_interface = task_joint_ + "/realtime_command_sequence";
  if (std::find(start.begin(), start.end(), realtime_interface) != start.end() ||
      std::find(stop.begin(), stop.end(), realtime_interface) != stop.end()) {
    last_realtime_sequence_ = 0;
    requested_command_sequence_state_ = applied_command_sequence_state_ = 0.0;
    drive_stop_realtime_sequence_ = 0.0;
    realtime_sequence_command_ = nan();
    deferred_realtime_stop_.clear();
    if (bridge_epoch_ != 0) {
      requestDriveStop();
    }
  }
  if (conventional_claim_.perform_switch(start, stop)) {
    seedConventionalHold();
    effort_command_ = 0.0;
    conventional_sequence_command_ = nan();
    force_conventional_command_ = false;
    internal_grip_command_.reset();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn
OnRobotIsaacSystem::on_configure(const rclcpp_lifecycle::State &) {
  const auto node = get_node();
  if (drive_client_id_ == 0) {
    std::random_device random;
    drive_client_id_ = std::uniform_int_distribution<uint64_t>{1}(random);
  }
  command_publisher_ = node->create_publisher<sensor_msgs::msg::JointState>(
      command_topic_, rclcpp::QoS(1).reliable().lifespan(state_timeout_));
  drive_publisher_ = node->create_publisher<DriveCommand>(
      command_topic_ + "/drive", rclcpp::QoS(1).reliable().lifespan(state_timeout_));
  state_subscription_ = node->create_subscription<sensor_msgs::msg::JointState>(
      state_topic_, rclcpp::QoS(1).reliable(),
      [this](const sensor_msgs::msg::JointState &message) {
        receiveJointState(message);
      });
  stop_state_subscription_ = node->create_subscription<DriveStopState>(
      command_topic_ + "/stop_state", rclcpp::QoS(1).reliable(),
      [this](const DriveStopState &message) {
        receiveStopState(message);
      });
  connection_state_ = 2.0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
OnRobotIsaacSystem::on_activate(const rclcpp_lifecycle::State &) {
  contact_spans_.update(nan(), false);
  active_ = true;
  // Activation always returns through waiting-for-feedback. The next read()
  // evaluates monotonic receipt freshness and seeds the idle hold. This also
  // prevents a cached pre-deactivation validity bit from publishing stale
  // state.
  if (!realtime_active_ && !std::isfinite(retired_position_command_) &&
      std::isfinite(conventionalPosition())) {
    retired_position_command_ = conventionalPosition();
  }
  feedback_ready_ = false;
  feedback_seeded_ = false;
  realtime_stop_ack_ = 0;
  applied_feedback_available_ = false;
  position_command_ = nan();
  conventional_target_ = nan();
  task_position_valid_state_ = 0.0;
  mechanism_position_valid_state_ = 0.0;
  mechanism_velocity_valid_state_ = 0.0;
  position_state_ = nan();
  velocity_state_ = nan();
  effort_state_ = nan();
  physical_position_state_ = nan();
  physical_velocity_state_ = nan();
  measured_mechanism_position_state_ = nan();
  measured_mechanism_velocity_state_ = nan();
  connection_state_ = 2.0;
  realtime_active_ = false;
  realtime_mode_ = -1;
  active_mode_state_ = 0.0;
  realtime_mode_command_ = nan();
  realtime_task_position_command_ = nan();
  realtime_task_velocity_command_ = nan();
  realtime_force_command_ = nan();
  realtime_sequence_command_ = nan();
  last_realtime_sequence_ = 0;
  requested_command_sequence_state_ = applied_command_sequence_state_ = 0.0;
  drive_stop_realtime_sequence_ = 0.0;
  deferred_realtime_stop_.clear();
  fault_recovery_sequence_command_ = nan();
  stop_sequence_command_ = nan();
  conventional_sequence_command_ = nan();
  force_conventional_command_ = false;
  drive_stop_conventional_sequence_ = 0.0;
  retired_drive_stop_sequence_ = 0.0;
  if (bridge_epoch_ != 0) {
    requestDriveStop();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
OnRobotIsaacSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  contact_spans_.update(nan(), false);
  recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] = 0;
  if (!realtime_active_ && !std::isfinite(retired_position_command_) &&
      std::isfinite(conventionalPosition())) {
    retired_position_command_ = conventionalPosition();
  }
  if (command_publisher_) {
    if (bridge_epoch_ != 0 || drive_stop_pending_) {
      requestDriveStop();
      publishDriveStop();
    } else if (feedback_ready_ && currentFeedbackAvailable()) {
      publishPhysicalCommand(measured_physical_position_, nan());
    } else {
      // Lifecycle deactivation can occur without a preceding read(). Never
      // refresh an expired cached position merely because its validity bit has
      // not yet been retired by the update loop.
      publishPhysicalCommand(nan(), 0.0);
    }
  }
  active_ = false;
  deferred_realtime_stop_.clear();
  feedback_ready_ = false;
  feedback_seeded_ = false;
  realtime_active_ = false;
  realtime_mode_ = -1;
  active_mode_state_ = 0.0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type
OnRobotIsaacSystem::read(const rclcpp::Time &, const rclcpp::Duration &) {
  double position = nan();
  double velocity = nan();
  std::chrono::steady_clock::time_point received_at;
  bool received = false;
  bool velocity_valid = false;
  bool fault_pending = false;
  bool source_reset = false;
  uint64_t sample_sequence = 0;
  bool ever_received = false;
  uint64_t stop_epoch = 0;
  uint64_t stop_client = 0;
  uint64_t stop_id = 0;
  double hold_position = nan();
  std::chrono::steady_clock::time_point stop_state_at;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    position = received_physical_position_;
    velocity = received_physical_velocity_;
    received_at = received_at_;
    received = received_state_;
    velocity_valid = received_velocity_valid_;
    fault_pending = feedback_fault_pending_;
    feedback_fault_pending_ = false;
    source_reset = source_reset_pending_;
    source_reset_pending_ = false;
    sample_sequence = received_sample_sequence_;
    ever_received = ever_received_state_;
    stop_epoch = received_stop_epoch_;
    stop_client = received_stop_client_id_;
    stop_id = received_stop_id_;
    hold_position = received_hold_position_;
    stop_state_at = received_stop_state_at_;
  }

  const auto now = std::chrono::steady_clock::now();
  const bool status_fresh =
      stop_epoch != 0 && now - stop_state_at <= state_timeout_;
  bool epoch_changed = false;
  if (status_fresh && stop_epoch != bridge_epoch_) {
    source_reset |= bridge_epoch_ != 0;
    bridge_epoch_ = stop_epoch;
    epoch_changed = true;
  }
  const bool status_lost = bridge_status_fresh_ && !status_fresh;
  bridge_status_fresh_ = status_fresh;
  const auto age = received ? now - received_at
                            : std::chrono::steady_clock::duration::zero();
  sample_age_state_ =
      received ? std::chrono::duration<double>(age).count() : nan();
  const bool valid = received && age <= state_timeout_ &&
                     (bridge_epoch_ == 0 || status_fresh);
  const bool lost = fault_pending || source_reset || status_lost ||
                    (received && !valid);
  if (lost) {
    const bool latch_fault = motion_command_seen_ || faulted_state_ > 0.5 ||
                             fault_pending || source_reset;
    const bool had_usable_feedback = feedback_ready_;
    if (had_usable_feedback && !realtime_active_ &&
        !conventional_recovery_gate_ && std::isfinite(conventionalPosition())) {
      retired_position_command_ = conventionalPosition();
    }
    feedback_ready_ = false;
    feedback_seeded_ = false;
    applied_feedback_available_ = false;
    conventional_recovery_gate_ = false;
    realtime_active_ = false;
    realtime_mode_ = -1;
    active_mode_state_ = 0.0;
    busy_state_ = 0.0;
    position_command_ = nan();
    conventional_target_ = nan();
    realtime_mode_command_ = nan();
    realtime_task_position_command_ = nan();
    realtime_task_velocity_command_ = nan();
    realtime_force_command_ = nan();
    realtime_sequence_command_ = nan();
    conventional_sequence_command_ = nan();
    force_conventional_command_ = false;
    if (had_usable_feedback || fault_pending || source_reset || status_lost ||
        epoch_changed) {
      feedback_loss_stop_pending_ = active_;
      feedback_loss_stop_sent_ = false;
      if (active_ && bridge_epoch_ != 0) {
        // A hold installed after an interruption cannot confirm a request
        // from the previous drive session.
        if (drive_stop_id_ != 0) {
          drive_stop_realtime_sequence_ = 0.0;
          if (drive_stop_conventional_sequence_ > 0.0) {
            retired_drive_stop_sequence_ = drive_stop_conventional_sequence_;
            drive_stop_conventional_sequence_ = 0.0;
          }
          deferred_realtime_stop_.clear();
        }
        requestDriveStop();
      }
    }
    if (latch_fault && faulted_state_ == 0.0) {
      RCLCPP_ERROR(get_logger(),
                   "Isaac feedback %s; motion stopped. Restore valid feedback "
                   "and request recovery through recovery_controller/recover",
                   source_reset ? "clock reset" : fault_pending
                       ? "is invalid" : "timed out");
    } else if (!latch_fault && had_usable_feedback) {
      RCLCPP_WARN(get_logger(),
                  "Waiting for Isaac joint feedback during startup; "
                  "motion commands are disabled until feedback returns");
    }
    faulted_state_ = latch_fault ? 1.0 : 0.0;
    fault_code_state_ = !latch_fault ? 0.0 : source_reset || fault_pending
                            ? faultCode(onrobot::ErrorCode::Protocol)
                            : faultCode(onrobot::ErrorCode::Timeout);
    task_position_valid_state_ = 0.0;
    mechanism_position_valid_state_ = 0.0;
    mechanism_velocity_valid_state_ = 0.0;
    position_state_ = nan();
    velocity_state_ = nan();
    effort_state_ = nan();
    physical_position_state_ = nan();
    physical_velocity_state_ = nan();
    measured_mechanism_position_state_ = nan();
    measured_mechanism_velocity_state_ = nan();
    connection_state_ = latch_fault && ever_received ? 1.0 : 2.0;
    updateDiagnosticStates();
    return hardware_interface::return_type::OK;
  }

  if (epoch_changed) {
    requestDriveStop();
  }

  if (!valid) {
    // Waiting for the first sample is not itself a fault.
    task_position_valid_state_ = 0.0;
    mechanism_position_valid_state_ = 0.0;
    mechanism_velocity_valid_state_ = 0.0;
    position_state_ = nan();
    velocity_state_ = nan();
    effort_state_ = nan();
    physical_position_state_ = nan();
    physical_velocity_state_ = nan();
    measured_mechanism_position_state_ = nan();
    measured_mechanism_velocity_state_ = nan();
    connection_state_ = 2.0;
    updateDiagnosticStates();
    return hardware_interface::return_type::OK;
  }

  const bool reconnected = connection_state_ == 1.0;
  updateDerivedState(position, velocity);
  applied_feedback_received_at_ = received_at;
  applied_feedback_available_ = true;
  task_position_valid_state_ = 1.0;
  mechanism_position_valid_state_ = 1.0;
  mechanism_velocity_valid_state_ = velocity_valid ? 1.0 : 0.0;
  if (!velocity_valid) {
    velocity_state_ = nan();
    physical_velocity_state_ = nan();
    measured_mechanism_velocity_state_ = nan();
  }
  if (!feedback_seeded_) {
    // Commands queued before feedback cannot become new motion merely because
    // a first (or resumed startup) sample arrived. Seed only a measured hold.
    seedConventionalHold();
    realtime_active_ = false;
    realtime_mode_ = -1;
    realtime_mode_command_ = nan();
    realtime_task_position_command_ = nan();
    realtime_task_velocity_command_ = nan();
    realtime_force_command_ = nan();
    realtime_sequence_command_ = nan();
    conventional_recovery_gate_ = std::isfinite(retired_position_command_);
    feedback_seeded_ = true;
  }
  if (drive_stop_pending_ && status_fresh && stop_client == drive_client_id_ &&
      stop_id == drive_stop_id_ && std::isfinite(hold_position)) {
    // read() precedes the controllers' next update. Any motion still in the
    // slots belongs to the wait, including a write skipped under contention.
    deferred_realtime_stop_.retain(realtime_mode_command_, realtime_sequence_command_,
                                   last_realtime_sequence_);
    discardMotionDuringDriveStop();
    drive_stop_pending_ = false;
    startup_hold_physical_position_ = hold_position;
    startup_hold_position_ = taskPositionForPhysical(hold_position);
    if (!conventional_claim_.active()) {
      position_command_ = startup_hold_position_;
    }
    if (drive_stop_realtime_sequence_ > 0.0) {
      applied_command_sequence_state_ = drive_stop_realtime_sequence_;
      realtime_stop_ack_ = drive_stop_realtime_sequence_;
      drive_stop_realtime_sequence_ = 0.0;
    }
    busy_state_ = 0.0;
  }
  connection_state_ = active_mode_state_ > 0.0 ? 4.0 : 3.0;
  if (reconnected) {
    reconnects_state_ += 1.0;
  }
  sample_sequence_state_ = static_cast<double>(sample_sequence);
  feedback_ready_ = faulted_state_ == 0.0;
  updateDiagnosticStates();
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
OnRobotIsaacSystem::write(const rclcpp::Time &, const rclcpp::Duration &) {
  auto stop_lock = command_stop_gate_.try_lock();
  if (!stop_lock.owns_lock()) {
    if (active_) {
      deferred_realtime_stop_.retain(realtime_mode_command_, realtime_sequence_command_,
                                     last_realtime_sequence_);
    }
    return hardware_interface::return_type::OK;
  }
  if (!active_ || !command_publisher_) {
    return hardware_interface::return_type::OK;
  }

  if (retired_drive_stop_sequence_ > 0.0) {
    if (stop_sequence_command_ == retired_drive_stop_sequence_) {
      stop_sequence_command_ = nan();
    }
    retired_drive_stop_sequence_ = 0.0;
  }

  deferred_realtime_stop_.retain(realtime_mode_command_, realtime_sequence_command_,
                                 last_realtime_sequence_);
  if (const auto stop = deferred_realtime_stop_.pending();
      stop && drive_stop_realtime_sequence_ == 0.0) {
    last_realtime_sequence_ = stop;
    requested_command_sequence_state_ = static_cast<double>(stop);
    requestDriveStop(requested_command_sequence_state_);
    deferred_realtime_stop_.clear();
  }

  if (drive_stop_pending_) {
    // The single command writer refreshes the same Stop until physics reports
    // its token. Retire intent presented while waiting. A controller can send
    // a fresh command after observing the acknowledgement.
    discardMotionDuringDriveStop();
    publishDriveStop();
    return hardware_interface::return_type::OK;
  }

  if (drive_stop_conventional_sequence_ > 0.0) {
    if (stop_sequence_command_ == drive_stop_conventional_sequence_) {
      stop_sequence_command_ = nan();
    }
    drive_stop_conventional_sequence_ = 0.0;
  }

  if (!std::isnan(fault_recovery_sequence_command_)) {
    uint64_t sequence = 0;
    const bool valid_sequence =
        decodeCommandSequence(fault_recovery_sequence_command_, sequence);
    const bool fresh_sequence =
        valid_sequence && sequence > last_fault_recovery_sequence_;
    fault_recovery_sequence_command_ = nan();
    if (!valid_sequence) {
      return hardware_interface::return_type::ERROR;
    }
    if (fresh_sequence) {
      last_fault_recovery_sequence_ = sequence;
      fault_recovery_sequence_ack_state_ = static_cast<double>(sequence);
    }
    if (fresh_sequence && faulted_state_ > 0.5 &&
        task_position_valid_state_ > 0.0 && std::isfinite(position_state_) &&
        currentFeedbackAvailable()) {
      fault_recovery_admission_state_ = 1.0;
      recovery_state_.accept(sequence);
      faulted_state_ = 0.0;
      fault_code_state_ = 0.0;
      feedback_ready_ = true;
      feedback_seeded_ = true;
      if (bridge_epoch_ == 0) {
        seedConventionalHold();
      } else {
        position_command_ = startup_hold_position_;
        conventional_target_ = nan();
      }
      realtime_active_ = false;
      realtime_mode_ = -1;
      realtime_mode_command_ = nan();
      realtime_task_position_command_ = nan();
      realtime_task_velocity_command_ = nan();
      realtime_force_command_ = nan();
      realtime_sequence_command_ = nan();
      deferred_realtime_stop_.clear();
      conventional_sequence_command_ = nan();
      force_conventional_command_ = false;
      feedback_loss_stop_pending_ = false;
      feedback_loss_stop_sent_ = false;
      conventional_recovery_gate_ = std::isfinite(retired_position_command_);
      // Recovery itself may only seed the measured idle hold. Return before
      // any retained command interface value can be interpreted as new intent.
      publishPhysicalCommand(startup_hold_physical_position_, nan());
      active_mode_state_ = 0.0;
      busy_state_ = 0.0;
      recovery_state_.finish(onrobot_gripper_msgs::recovery::Result::Succeeded);
      return hardware_interface::return_type::OK;
    }
    if (fresh_sequence) {
      fault_recovery_admission_state_ = 2.0;
    }
    return hardware_interface::return_type::OK;
  }

  if (!feedback_ready_) {
    if (!realtime_active_ && !std::isfinite(retired_position_command_) &&
        std::isfinite(conventionalPosition())) {
      retired_position_command_ = conventionalPosition();
    }
    // Mirror the conventional admission protocol: a negative event rejects
    // this goal. Retaining its positive identity would replay it on reconnect.
    if (std::isfinite(conventional_sequence_command_) &&
        conventional_sequence_command_ > 0.0) {
      conventional_sequence_command_ = -conventional_sequence_command_;
    }
    realtime_sequence_command_ = nan();
    if (bridge_epoch_ != 0) {
      if (currentFeedbackAvailable() &&
          std::isfinite(startup_hold_physical_position_)) {
        // Keep the acknowledged hold bound while waiting for explicit recovery.
        publishPhysicalCommand(startup_hold_physical_position_, nan());
      }
    } else if (feedback_loss_stop_pending_ && !feedback_loss_stop_sent_) {
      // Do not send a stale position target after feedback loss. One explicit
      // zero velocity lets the simulator stop, then the watchdog is allowed to
      // expire because no further commands are refreshed.
      publishPhysicalCommand(nan(), 0.0);
      feedback_loss_stop_sent_ = true;
    }
    return hardware_interface::return_type::OK;
  }
  bool stop_issued = false;

  if (!std::isnan(stop_sequence_command_)) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(stop_sequence_command_, sequence)) {
      stop_sequence_command_ = nan();
      return hardware_interface::return_type::ERROR;
    }
    if (bridge_epoch_ != 0) {
      drive_stop_conventional_sequence_ = static_cast<double>(sequence);
      requestDriveStop();
      publishDriveStop();
      conventional_sequence_command_ = nan();
      realtime_sequence_command_ = nan();
      return hardware_interface::return_type::OK;
    }
    realtime_active_ = false;
    seedConventionalHold();
    conventional_sequence_command_ = nan();
    force_conventional_command_ = false;
    realtime_sequence_command_ = nan();
    deferred_realtime_stop_.clear();
    publishPhysicalCommand(measured_physical_position_, nan());
    active_mode_state_ = 0.0;
    busy_state_ = 0.0;
    stop_issued = true;
    stop_sequence_command_ = nan();
  }

  if (!stop_issued && std::isfinite(conventional_sequence_command_) &&
      conventional_sequence_command_ >= 0.0) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(conventional_sequence_command_, sequence)) {
      conventional_sequence_command_ = nan();
      return hardware_interface::return_type::ERROR;
    }
    (void)sequence;
    if (!internal_grip_command_.prepare(
            position_command_, position_state_, contact_spans_.span(),
            contact_spans_.valid(), contact_spans_.minimum(), contact_spans_.maximum(),
            task_min_m_, task_max_m_)) {
      position_command_ = position_state_;
      if (conventional_claim_.active()) {
        seedConventionalHold();
      }
      conventional_sequence_command_ = -conventional_sequence_command_;
      return hardware_interface::return_type::OK;
    }
    conventional_target_ = position_command_;
    force_conventional_command_ = true;
    startup_hold_position_ = nan();
    motion_command_seen_ = true;
    conventional_sequence_command_ = nan();
  }

  if (!stop_issued && std::isfinite(realtime_sequence_command_)) {
    uint64_t sequence = 0;
    const bool valid_sequence = decodeCommandSequence(realtime_sequence_command_, sequence);
    if (!valid_sequence) {
      if (!realtime_active_ && !conventional_recovery_gate_ &&
          std::isfinite(conventionalPosition())) {
        retired_position_command_ = conventionalPosition();
      }
      realtime_active_ = false;
      position_command_ = position_state_;
      faulted_state_ = 1.0;
      fault_code_state_ = faultCode(onrobot::ErrorCode::InvalidArgument);
      failed_cycles_state_ += 1.0;
      feedback_ready_ = false;
      feedback_loss_stop_pending_ = active_;
      feedback_loss_stop_sent_ = false;
      realtime_sequence_command_ = nan();
    } else if (sequence != last_realtime_sequence_) {
      const auto mode = realtime_mode_command_;
      const bool mode_numeric = std::isfinite(mode);
      const bool mode_in_range =
          mode_numeric &&
          mode >= static_cast<double>(std::numeric_limits<int>::min()) &&
          mode <= static_cast<double>(std::numeric_limits<int>::max());
      realtime_mode_ = mode_in_range ? static_cast<int>(mode) : -2;
      const bool mode_integral =
          mode_in_range && mode == static_cast<double>(realtime_mode_);
      const bool valid_payload =
          std::isfinite(realtime_task_position_command_) &&
          std::isfinite(realtime_task_velocity_command_) &&
          std::isfinite(realtime_force_command_) &&
          (rg_model_ || realtime_mode_ == 1 ||
           (realtime_force_command_ >= realtime_force_min_ &&
            realtime_force_command_ <= realtime_force_max_));
      if (mode_integral && valid_payload &&
          (realtime_mode_ == 0 || realtime_mode_ == 1)) {
        requested_command_sequence_state_ = static_cast<double>(sequence);
        realtime_active_ = true;
        conventional_target_ = nan();
        startup_hold_position_ = nan();
        motion_command_seen_ = true;
        applied_command_sequence_state_ = static_cast<double>(sequence);
      } else {
        // Reject unsupported modes and incomplete payloads instead of silently
        // falling through to conventional motion.
        if (!realtime_active_ && !conventional_recovery_gate_ &&
            std::isfinite(conventionalPosition())) {
          retired_position_command_ = conventionalPosition();
        }
        realtime_active_ = false;
        position_command_ = position_state_;
        faulted_state_ = 1.0;
        fault_code_state_ =
            mode_integral && valid_payload &&
                    (realtime_mode_ == 2 || realtime_mode_ == 3)
                ? faultCode(onrobot::ErrorCode::Unsupported)
                : faultCode(onrobot::ErrorCode::InvalidArgument);
        failed_cycles_state_ += 1.0;
        feedback_ready_ = false;
        feedback_loss_stop_pending_ = active_;
        feedback_loss_stop_sent_ = false;
        RCLCPP_ERROR(get_logger(),
                     "Isaac rejected realtime mode %g with force %g N; "
                     "use a supported position/velocity command, then request "
                     "recovery through recovery_controller/recover",
                     realtime_mode_command_, realtime_force_command_);
      }
      last_realtime_sequence_ = sequence;
      realtime_sequence_command_ = nan();
    }
  }

  if (!feedback_ready_) {
    if (feedback_loss_stop_pending_ && !feedback_loss_stop_sent_) {
      if (bridge_epoch_ == 0) {
        publishPhysicalCommand(nan(), 0.0);
      } else {
        requestDriveStop();
        publishDriveStop();
      }
      feedback_loss_stop_sent_ = true;
    }
    return hardware_interface::return_type::OK;
  }

  if (realtime_active_ && realtime_mode_ == 0 &&
      std::isfinite(realtime_task_position_command_)) {
    publishPosition(realtime_task_position_command_);
    active_mode_state_ = 2.0;
    busy_state_ = 1.0;
    successful_cycles_state_ += 1.0;
  } else if (realtime_active_ && realtime_mode_ == 1 &&
             std::isfinite(realtime_task_velocity_command_)) {
    publishVelocity(realtime_task_velocity_command_);
    active_mode_state_ = 3.0;
    busy_state_ = std::abs(realtime_task_velocity_command_) > 1e-9 ? 1.0 : 0.0;
    successful_cycles_state_ += 1.0;
  } else {
    const double position = conventionalPosition();
    if (!force_conventional_command_ && conventional_recovery_gate_ &&
        (position == retired_position_command_ || position == startup_hold_position_ ||
         position == position_state_)) {
      // Keep the pose captured at recovery. Following each new measurement
      // would turn small physics drift into a continually moving target.
      // Normalize an accepted measured-idle command to that captured hold.
      // Otherwise a later read can make the retained idle value look like a
      // new target and accidentally release the recovery gate.
      if (!conventional_claim_.active()) {
        position_command_ = startup_hold_position_;
      }
      publishPhysicalCommand(startup_hold_physical_position_, nan());
      active_mode_state_ = 0.0;
      busy_state_ = 0.0;
      return hardware_interface::return_type::OK;
    }
    if (conventional_recovery_gate_ && std::isfinite(position)) {
      conventional_recovery_gate_ = false;
      retired_position_command_ = nan();
    }
    if (!stop_issued && std::isfinite(position) && position != startup_hold_position_) {
      motion_command_seen_ = true;
      startup_hold_position_ = nan();
    }
    if (stop_issued) {
      publishPhysicalCommand(measured_physical_position_, nan());
    } else if (position == startup_hold_position_) {
      publishPhysicalCommand(startup_hold_physical_position_, nan());
    } else {
      publishPosition(position);
    }
    // Startup and Stop hold the received pose, even outside a cropped command
    // interval. Compare feedback with that hold, not an uncommanded boundary.
    const double effective_target = position == startup_hold_position_
        ? startup_hold_position_
        : std::clamp(position, task_min_m_, task_max_m_);
    // A driven articulation can settle with a small residual position error.
    // Use 0.1 mm and 0.1 mm/s for this motion indicator, without changing the
    // target or feedback. The action controller has its own goal tolerance.
    const bool settled =
        std::abs(effective_target - position_state_) <= 1e-4 &&
        std::isfinite(velocity_state_) && std::abs(velocity_state_) <= 1e-4;
    active_mode_state_ =
        !stop_issued && !settled ? 1.0 : 0.0;
    busy_state_ = active_mode_state_;
    if (!stop_issued) {
      force_conventional_command_ = false;
    }
  }
  return hardware_interface::return_type::OK;
}

void OnRobotIsaacSystem::seedConventionalHold() {
  conventional_target_ = nan();
  position_command_ = startup_hold_position_ = position_state_;
  startup_hold_physical_position_ = measured_physical_position_;
}

double OnRobotIsaacSystem::conventionalPosition() const {
  if (!conventional_claim_.active()) {
    return position_command_;
  }
  return std::isfinite(conventional_target_) ? conventional_target_ : startup_hold_position_;
}

bool OnRobotIsaacSystem::currentFeedbackAvailable() {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!applied_feedback_available_ || feedback_fault_pending_ ||
      source_reset_pending_) {
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  return now >= applied_feedback_received_at_ &&
         now - applied_feedback_received_at_ <= state_timeout_;
}

void OnRobotIsaacSystem::receiveStopState(const DriveStopState &message) {
  const bool has_ack = message.stop_id != 0;
  if (message.joint_name != isaac_joint_ || message.epoch == 0 ||
      has_ack != (message.client_id != 0) ||
      (has_ack ? !std::isfinite(message.hold_position)
               : !std::isnan(message.hold_position))) {
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  received_stop_epoch_ = message.epoch;
  received_stop_client_id_ = message.client_id;
  received_stop_id_ = message.stop_id;
  received_hold_position_ = message.hold_position;
  received_stop_state_at_ = std::chrono::steady_clock::now();
}

void OnRobotIsaacSystem::requestDriveStop(double realtime_sequence) {
  if (!realtime_active_ && !conventional_claim_.active() &&
      std::isfinite(position_command_) && position_command_ != startup_hold_position_) {
    retired_position_command_ = position_command_;
    conventional_recovery_gate_ = true;
  }
  drive_stop_pending_ = true;
  if (realtime_sequence > 0.0) {
    drive_stop_realtime_sequence_ = realtime_sequence;
  }
  if (bridge_epoch_ != 0) {
    ++drive_stop_id_;
  } else {
    unbound_hold_position_ =
        currentFeedbackAvailable() ? measured_physical_position_ : nan();
  }
  startup_hold_position_ = position_state_;
  startup_hold_physical_position_ = measured_physical_position_;
  if (!conventional_claim_.active()) {
    position_command_ = startup_hold_position_;
  }
  conventional_target_ = nan();
  force_conventional_command_ = false;
  realtime_active_ = false;
  realtime_mode_ = -1;
  active_mode_state_ = 0.0;
  busy_state_ = 1.0;
}

void OnRobotIsaacSystem::publishDriveStop() {
  if (bridge_epoch_ == 0) {
    // Older peers may already have a plain joint target. Refresh only the
    // captured hold while waiting for the paired bridge to advertise its session.
    publishPhysicalCommand(unbound_hold_position_,
                           std::isfinite(unbound_hold_position_) ? nan() : 0.0);
    return;
  }
  DriveCommand stop;
  stop.operation = DriveCommand::STOP;
  stop.epoch = bridge_epoch_;
  stop.client_id = drive_client_id_;
  stop.stop_id = drive_stop_id_;
  stop.joint_name = isaac_joint_;
  stop.position = nan();
  stop.velocity = nan();
  drive_publisher_->publish(std::move(stop));
}

void OnRobotIsaacSystem::discardMotionDuringDriveStop() {
  realtime_sequence_command_ = nan();
  if (std::isfinite(conventional_sequence_command_) &&
      conventional_sequence_command_ > 0.0) {
    conventional_sequence_command_ = -conventional_sequence_command_;
  }
  if (!conventional_claim_.active() && std::isfinite(position_command_) &&
      position_command_ != startup_hold_position_) {
    retired_position_command_ = position_command_;
    conventional_recovery_gate_ = true;
    position_command_ = startup_hold_position_;
  }
}

void OnRobotIsaacSystem::receiveJointState(
    const sensor_msgs::msg::JointState &message) {
  const auto item =
      std::find(message.name.begin(), message.name.end(), isaac_joint_);
  if (item == message.name.end() ||
      std::find(std::next(item), message.name.end(), isaac_joint_) !=
          message.name.end()) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    received_state_ = false;
    feedback_fault_pending_ = true;
    return;
  }
  const auto index = static_cast<size_t>(item - message.name.begin());
  if (index >= message.position.size() ||
      !std::isfinite(message.position[index])) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    received_state_ = false;
    feedback_fault_pending_ = true;
    return;
  }
  const double velocity =
      index < message.velocity.size() && std::isfinite(message.velocity[index])
          ? message.velocity[index]
          : nan();
  const bool velocity_valid = std::isfinite(velocity);
  const bool timestamp_well_formed = message.header.stamp.nanosec < 1000000000U;
  const int64_t source_stamp_ns =
      timestamp_well_formed ? sourceStampNanoseconds(message.header.stamp) : 0;
  if (!timestamp_well_formed || source_stamp_ns <= 0) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    received_state_ = false;
    feedback_fault_pending_ = true;
    return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  // Source timestamps order one simulator stream. Receipt time remains a
  // separate monotonic freshness clock; never compare the two directly.
  if (source_stamp_valid_ && source_stamp_ns == last_source_stamp_ns_) {
    return;
  }
  if (source_stamp_valid_ && source_stamp_ns < last_source_stamp_ns_) {
    last_source_stamp_ns_ = source_stamp_ns;
    received_state_ = false;
    source_reset_pending_ = true;
    feedback_fault_pending_ = true;
    return;
  }
  source_stamp_valid_ = true;
  last_source_stamp_ns_ = source_stamp_ns;
  received_physical_position_ = message.position[index];
  received_physical_velocity_ = velocity;
  received_velocity_valid_ = velocity_valid;
  received_at_ = std::chrono::steady_clock::now();
  received_state_ = true;
  ever_received_state_ = true;
  ++received_sample_sequence_;
}

void OnRobotIsaacSystem::publishPosition(double task_position_m) {
  if (rg_model_) {
    task_position_m = std::clamp(task_position_m, task_min_m_, task_max_m_);
    publishPhysicalCommand(assembly_profile_
                             ? assembly_profile_->map().apertureToJoint(task_position_m)
                             : rg_kinematics_->widthToFingerAngle(task_position_m),
                           nan());
    return;
  }
  const double ratio = std::clamp(
      (std::clamp(task_position_m, task_min_m_, task_max_m_) - task_min_m_) /
          (task_max_m_ - task_min_m_),
      0.0, 1.0);
  publishPhysicalCommand(
      physical_min_m_ + ratio * (physical_max_m_ - physical_min_m_), nan());
}

void OnRobotIsaacSystem::publishVelocity(double task_velocity_m_s) {
  if (rg_model_) {
    // RG realtime velocity is the physical mechanism's angular velocity.
    if (task_velocity_m_s != 0.0) {
      const double bound = task_velocity_m_s < 0.0 ? physical_min_m_ : physical_max_m_;
      const double remaining = task_velocity_m_s < 0.0
          ? measured_physical_position_ - bound : bound - measured_physical_position_;
      // Reduce speed before reaching the limit. Waiting for measured contact
      // lets physics advance through the pads during the feedback round trip.
      // The last 0.1 mrad uses a position hold, avoiding velocity/hold chatter.
      if (remaining <= 1e-4) {
        publishPhysicalCommand(bound, nan());
        return;
      }
      constexpr double approach_time_s = 0.2;
      task_velocity_m_s = std::copysign(
          std::min(std::abs(task_velocity_m_s), remaining / approach_time_s),
          task_velocity_m_s);
    }
    publishPhysicalCommand(nan(), task_velocity_m_s);
    return;
  }
  const double scale =
      (physical_max_m_ - physical_min_m_) / (task_max_m_ - task_min_m_);
  publishPhysicalCommand(nan(), task_velocity_m_s * scale);
}

void OnRobotIsaacSystem::publishPhysicalCommand(double physical_position_m,
                                                double physical_velocity_m_s) {
  if (bridge_epoch_ != 0) {
    DriveCommand target;
    target.operation = DriveCommand::TARGET;
    target.epoch = bridge_epoch_;
    target.client_id = drive_client_id_;
    target.stop_id = drive_stop_id_;
    target.joint_name = isaac_joint_;
    target.position = physical_position_m;
    target.velocity = physical_velocity_m_s;
    drive_publisher_->publish(std::move(target));
    return;
  }
  sensor_msgs::msg::JointState command;
  command.header.stamp = get_clock()->now();
  command.name = {isaac_joint_};
  command.position = {physical_position_m};
  command.velocity = {physical_velocity_m_s};
  command.effort = {nan()};
  command_publisher_->publish(std::move(command));
}

double OnRobotIsaacSystem::taskPositionForPhysical(double physical_position) const {
  const double joint = rg_model_
      ? std::clamp(physical_position, physical_min_m_, physical_max_m_)
      : physical_position;
  if (assembly_profile_) {
    return assembly_profile_->map().jointToAperture(joint);
  }
  if (rg_model_) {
    return rg_kinematics_->fingerAngleToWidth(joint);
  }
  const double ratio = (joint - physical_min_m_) /
                       (physical_max_m_ - physical_min_m_);
  return task_min_m_ + ratio * (task_max_m_ - task_min_m_);
}

void OnRobotIsaacSystem::updateDerivedState(double physical_position_m,
                                            double physical_velocity_m_s) {
  measured_physical_position_ = physical_position_m;
  // RG visuals retain their contact clamp. For 2FG, these bounds can be a
  // narrower user command range; a starting pose or overshoot outside that
  // range is still measured motion, not a different joint position.
  physical_position_state_ = rg_model_
      ? std::clamp(physical_position_m, physical_min_m_, physical_max_m_)
      : physical_position_m;
  physical_velocity_state_ = physical_velocity_m_s;
  position_state_ = taskPositionForPhysical(physical_position_m);
  if (assembly_profile_) {
    const auto &map = assembly_profile_->map();
    velocity_state_ = map.apertureJacobian(physical_position_state_) * physical_velocity_m_s;
    // Visual contact/travel clamping must not rewrite native feedback.
    measured_mechanism_position_state_ =
        map.scale() * physical_position_m + map.thetaReference();
    measured_mechanism_velocity_state_ = physical_velocity_m_s * map.scale();
    effort_state_ = nan();
    return;
  }
  if (rg_model_) {
    const double width_derivative =
        rg_kinematics_->apertureJacobian(physical_position_m);
    velocity_state_ = width_derivative * physical_velocity_m_s;
    physical_velocity_state_ = physical_velocity_m_s;
    measured_mechanism_position_state_ = physical_position_m - rg_kinematics_->cadZeroPhase();
    measured_mechanism_velocity_state_ = physical_velocity_m_s;
    // Isaac does not provide a calibrated gripper-force measurement.
    effort_state_ = nan();
    return;
  }
  const double ratio = (physical_position_m - physical_min_m_) /
                       (physical_max_m_ - physical_min_m_);
  const double velocity_scale =
      (task_max_m_ - task_min_m_) / (physical_max_m_ - physical_min_m_);
  velocity_state_ = physical_velocity_m_s * velocity_scale;
  measured_mechanism_position_state_ =
      raw_min_m_ + ratio * (raw_max_m_ - raw_min_m_);
  measured_mechanism_velocity_state_ = physical_velocity_m_s *
                                       (raw_max_m_ - raw_min_m_) /
                                       (physical_max_m_ - physical_min_m_);
  // Isaac does not provide a calibrated gripper-force measurement.
  effort_state_ = nan();
}

void OnRobotIsaacSystem::updateDiagnosticStates() {
  contact_spans_.update(position_state_, active_ && faulted_state_ < .5 &&
      task_position_valid_state_ > .5);
  recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] =
      active_ && !drive_stop_pending_ && faulted_state_ > 0.5 &&
      task_position_valid_state_ > 0.5 &&
      std::isfinite(position_state_) && currentFeedbackAvailable();
  diagnostic_states_.fill(nan());
  setDiagnostic(diagnostic_states_, DiagnosticInterface::StatusValid,
                task_position_valid_state_ > 0.5 ? 1.0 : 0.0);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::RawStatus, 0.0);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::Busy, busy_state_);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::GripDetected,
                grip_detected_state_);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::SampleSequence,
                sample_sequence_state_);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::Age,
                sample_age_state_);
}

bool OnRobotIsaacSystem::hasState(
    const hardware_interface::ComponentInfo &joint,
    const std::string &name) const {
  return std::any_of(
      joint.state_interfaces.begin(), joint.state_interfaces.end(),
      [&name](const auto &interface) { return interface.name == name; });
}

bool OnRobotIsaacSystem::hasCommand(
    const hardware_interface::ComponentInfo &joint,
    const std::string &name) const {
  return std::any_of(
      joint.command_interfaces.begin(), joint.command_interfaces.end(),
      [&name](const auto &interface) { return interface.name == name; });
}

} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotIsaacSystem,
                       hardware_interface::SystemInterface)
