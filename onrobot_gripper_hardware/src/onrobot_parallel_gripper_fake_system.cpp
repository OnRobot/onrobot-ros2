#include "onrobot_gripper_hardware/task_resources.hpp"
#include "onrobot_gripper_hardware/rg2ft_kinematics.hpp"
#include "onrobot_gripper_hardware/onrobot_parallel_gripper_fake_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <onrobot_tool_api/diagnostics.hpp>
#include <onrobot_tool_api/model_capabilities.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "onrobot_gripper_hardware/command_sequence.hpp"

namespace onrobot_gripper_hardware {
namespace {

double parameter(const hardware_interface::HardwareInfo &info,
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

double nan() { return std::numeric_limits<double>::quiet_NaN(); }

using DiagnosticInterface = onrobot_gripper_msgs::DiagnosticInterface;

void setDiagnostic(
    std::array<double, onrobot_gripper_msgs::kDiagnosticInterfaceCount> &
        io_values,
    DiagnosticInterface i_interface, double i_value) {
  io_values[onrobot_gripper_msgs::diagnosticIndex(i_interface)] = i_value;
}

} // namespace

hardware_interface::CallbackReturn OnRobotParallelGripperFakeSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (hardware_interface::SystemInterface::on_init(params) !=
      hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  info_ = params.hardware_info;
  if (info_.is_async) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_parallel_gripper_fake_system"),
                 "Recovery protocol requires synchronous hardware read/update/write");
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto model = info_.hardware_parameters.find("model");
  model_ = model == info_.hardware_parameters.end() ? "" : model->second;
  is_2fg_ = model_ == "2fg7" || model_ == "2fg14";
  if (!is_2fg_ && model_ != "rg2" && model_ != "rg6" && model_ != "rg2ft") {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_parallel_gripper_fake_system"),
                 "fake model must be 2fg7, 2fg14, rg2, rg6, or rg2ft");
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    const auto resources = taskResources(info_, "grip_stroke",
                                         is_2fg_ ? "finger_stroke" : model_ == "rg2ft" ? "right_outer_proximal_finger_joint" : "finger_joint");
    task_gpio_ = resources.task;
    task_joint_ = resources.task.name;
    conventional_claim_.configure(task_joint_);
    visual_joint_ = resources.physical->name;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_parallel_gripper_fake_system"),
                 "%s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (is_2fg_) {
    const auto model = model_ == "2fg7" ? onrobot::Model::TwoFG7
                                        : onrobot::Model::TwoFG14;
    conventional_min_force_n_ = onrobot::minimumConventionalForceN(model);
    conventional_max_force_n_ = model == onrobot::Model::TwoFG7 ? 140.0 : 280.0;
  } else {
    conventional_min_force_n_ = model_ == "rg2ft" ? 0.1 : 0.0;
    conventional_max_force_n_ = model_ == "rg6" ? 120.0 : 40.0;
  }

  try {
    conventional_default_force_n_ = parameter(
        info_, "default_force_n", is_2fg_ ? conventional_min_force_n_ : 10.0);
    if (conventional_default_force_n_ < conventional_min_force_n_ ||
        conventional_default_force_n_ > conventional_max_force_n_)
      throw std::invalid_argument("default_force_n must be within the model's force limits");
    task_min_m_ = parameter(info_, "fake_task_min_m", 0.0);
    task_max_m_ = parameter(info_, "fake_task_max_m", 0.0);
    visual_joint_upper_ = parameter(
        info_, is_2fg_ ? "finger_joint_upper_m"
                       : "visual_finger_joint_upper_rad",
        0.0);
    raw_min_m_ = parameter(info_, "raw_linear_min_mm", 1.0) / 1000.0;
    raw_max_m_ = parameter(
                     info_, "raw_linear_max_mm",
                     model_ == "2fg14" ? 51.0 : 39.0) /
                 1000.0;
    geometry_aperture_at_zero_m_ = parameter(
        info_, "geometry_aperture_at_zero_m", model_ == "2fg14" ? 0.055 : 0.033);
    fake_motion_speed_m_s_ = parameter(info_, "fake_motion_speed_m_s", 0.0);
    const auto mode_it = info_.hardware_parameters.find("fake_motion_mode");
    const std::string motion_mode = mode_it == info_.hardware_parameters.end()
        ? "instant" : mode_it->second;
    if (motion_mode != "auto" && motion_mode != "instant" && motion_mode != "unloaded")
      throw std::invalid_argument("fake_motion_mode must be auto, unloaded or instant");
    if (motion_mode == "unloaded" && fake_motion_speed_m_s_ > 0)
      throw std::invalid_argument("Choose unloaded motion or a fixed fake_motion_speed_m_s");
    unloaded_motion_enabled_ = motion_mode != "instant" &&
        fake_motion_speed_m_s_ == 0.0;
    unloaded_motion_.configure(model_ == "2fg14");
    unloaded_rg_motion_.configure(model_ == "rg2ft" ? UnloadedRgMotion::Profile::Rg2Ft :
        model_ == "rg6" ? UnloadedRgMotion::Profile::Rg6 : UnloadedRgMotion::Profile::Rg2);
    motion_force_n_ = conventional_default_force_n_;
    conventional_default_speed_percent_ = parameter(info_, "conventional_speed_percent", 50.0);
    if (is_2fg_ && (conventional_default_speed_percent_ < 1 ||
                   conventional_default_speed_percent_ > 100 ||
                   std::floor(conventional_default_speed_percent_) != conventional_default_speed_percent_))
      throw std::invalid_argument("conventional_speed_percent must be an integer from 1 to 100");
    motion_speed_percent_ = conventional_default_speed_percent_;
    fake_stall_ = parameter(info_, "fake_stall", 0.0) != 0.0;
    if (task_min_m_ < 0.0 || task_max_m_ <= task_min_m_ ||
        visual_joint_upper_ <= 0.0 ||
        (is_2fg_ && raw_max_m_ <= raw_min_m_) ||
        fake_motion_speed_m_s_ < 0.0) {
      throw std::invalid_argument("fake coordinate ranges are invalid");
    }
    if (is_2fg_) {
      if (info_.hardware_parameters.count("assembly_profile_yaml"))
        throw std::invalid_argument("assembly_profile_yaml is supported for RG consumers only");
      // Restrict the usable fake envelope; do not rescale the physical stroke
      // when the caller narrows the task aperture. Standard jaws move equally.
      task_min_m_ = std::max(task_min_m_, geometry_aperture_at_zero_m_);
      task_max_m_ = std::min(task_max_m_,
                            geometry_aperture_at_zero_m_ + 2.0 * visual_joint_upper_);
      if (task_max_m_ <= task_min_m_)
        throw std::invalid_argument("fake 2FG task envelope has no physical geometry overlap");
    } else if (model_ == "rg2ft") {
      if (info_.hardware_parameters.count("assembly_profile_yaml") ||
          task_max_m_ > .100 || visual_joint_upper_ < rg2ftCadJoint(rgAngle(task_min_m_)))
        throw std::invalid_argument("fake RG2-FT requires native width bounds within 0-0.100 m and its supplied geometry");
    } else if (info_.hardware_parameters.count("assembly_profile_yaml")) {
      assembly_profile_ = std::make_unique<onrobot_gripper_description::GripperProfile>(
          onrobot_gripper_description::GripperProfile::loadText(
              info_.hardware_parameters.at("assembly_profile_yaml")));
      if (assembly_profile_->model() != model_ ||
          assembly_profile_->map().law() != onrobot_gripper_description::LawType::RgSine ||
          std::abs(task_min_m_ - assembly_profile_->safeAperture().minimum) > 1e-12 ||
          std::abs(task_max_m_ - assembly_profile_->safeAperture().maximum) > 1e-12 ||
          std::abs(visual_joint_upper_ - assembly_profile_->safeJoint().maximum) > 1e-12)
        throw std::invalid_argument("fake RG consumer differs from assembly profile");
    } else {
      rg_kinematics_ = std::make_unique<RgCadKinematics>(model_ == "rg6");
      if (visual_joint_upper_ >= 1.5707963267948966 + rg_kinematics_->cadZeroPhase()) {
        throw std::invalid_argument("fake RG joint range must remain monotonic");
      }
      // A fake measurement must match the gap the supplied CAD can display.
      // Narrowing the task envelope must not rescale the linkage geometry.
      task_max_m_ = std::min(task_max_m_,
          rg_kinematics_->fingerAngleToWidth(visual_joint_upper_));
      if (task_max_m_ <= task_min_m_) {
        throw std::invalid_argument("fake RG aperture exceeds CAD joint range");
      }
    }
    contact_spans_.configure(info_, is_2fg_, task_min_m_, task_max_m_);
    internal_grip_command_.configure(task_gpio_, is_2fg_ && contact_spans_.enabled());
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_parallel_gripper_fake_system"),
                 "invalid fake parameters: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  has_effort_ = hasCommand(task_gpio_,
                           hardware_interface::HW_IF_EFFORT);
  position_state_ = task_max_m_;
  position_command_ = position_state_;
  minimum_task_aperture_state_ = task_min_m_;
  maximum_task_aperture_state_ = task_max_m_;
  realtime_mode_command_ = nan();
  realtime_task_position_command_ = nan();
  realtime_task_velocity_command_ = nan();
  realtime_mechanism_angular_velocity_command_ = nan();
  realtime_force_command_ = nan();
  realtime_sequence_command_ = nan();
  fault_recovery_sequence_command_ = nan();
  fault_recovery_sequence_ack_state_ = 0.0;
  fault_recovery_admission_state_ = 0.0;
  stop_sequence_command_ = nan();
  conventional_sequence_command_ = nan();
  // Kinematics-only backend: requested effort is not a force measurement.
  force_valid_state_ = 0.0;
  effort_state_ = nan();
  realtime_force_control_available_ = is_2fg_ ? 1.0 : 0.0;
  updateDerivedState(0.0);
  updateDiagnosticStates();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OnRobotParallelGripperFakeSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  contact_spans_.exportDeclared(task_gpio_, result);
  for (std::size_t i = 0; i < onrobot_gripper_msgs::recovery::Count; ++i) {
    const auto name = onrobot_gripper_msgs::recovery::names[i];
    if (hasState(task_gpio_, name)) result.emplace_back(task_joint_, name, &recovery_state_.values[i]);
  }
  if (hasState(task_gpio_, "realtime_force_control_available")) {
    result.emplace_back(task_joint_, "realtime_force_control_available",
                        &realtime_force_control_available_);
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
    result.emplace_back(task_joint_, "grip_detected",
                        &grip_detected_state_);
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
    result.emplace_back(task_joint_, "connection_state",
                        &connection_state_);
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
    result.emplace_back(task_joint_, "watchdog_stops",
                        &watchdog_stops_state_);
    result.emplace_back(task_joint_, "reconnects", &reconnects_state_);
    result.emplace_back(task_joint_, "last_cycle_duration",
                        &last_cycle_duration_state_);
  }
  result.emplace_back(task_joint_, "minimum_task_aperture",
                      &minimum_task_aperture_state_);
  result.emplace_back(task_joint_, "maximum_task_aperture",
                      &maximum_task_aperture_state_);
  result.emplace_back(visual_joint_, hardware_interface::HW_IF_POSITION,
                      &visual_position_state_);
  result.emplace_back(visual_joint_, hardware_interface::HW_IF_VELOCITY,
                      &visual_velocity_state_);
  if (is_2fg_ && hasState(info_.joints.back(), "measured_position")) {
    result.emplace_back(visual_joint_, "measured_position",
                        &measured_mechanism_position_state_);
    result.emplace_back(visual_joint_, "measured_velocity",
                        &measured_mechanism_velocity_state_);
    result.emplace_back(visual_joint_, "position_valid",
                        &mechanism_position_valid_state_);
    result.emplace_back(visual_joint_, "velocity_valid",
                        &mechanism_velocity_valid_state_);
  } else if (!is_2fg_ &&
             hasState(info_.joints.back(), "measured_angular_position")) {
    result.emplace_back(visual_joint_, "measured_angular_position",
                        &measured_mechanism_angular_position_state_);
    result.emplace_back(visual_joint_, "measured_angular_velocity",
                        &measured_mechanism_angular_velocity_state_);
    result.emplace_back(visual_joint_, "position_valid",
                        &mechanism_position_valid_state_);
    result.emplace_back(visual_joint_, "velocity_valid",
                        &mechanism_velocity_valid_state_);
  }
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
OnRobotParallelGripperFakeSystem::on_export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  internal_grip_command_.exportInterfaces(task_joint_, result);
  result.emplace_back(task_joint_, hardware_interface::HW_IF_POSITION,
                      &position_command_);
  if (has_effort_) {
    result.emplace_back(task_joint_, hardware_interface::HW_IF_EFFORT,
                        &effort_command_);
  }
  if (hasCommand(task_gpio_, "realtime_mode")) {
    result.emplace_back(task_joint_, "realtime_mode",
                        &realtime_mode_command_);
    result.emplace_back(task_joint_, "realtime_task_position",
                        &realtime_task_position_command_);
    if (is_2fg_) {
      result.emplace_back(task_joint_, "realtime_task_velocity",
                          &realtime_task_velocity_command_);
    } else {
      result.emplace_back(task_joint_,
                          "realtime_mechanism_angular_velocity",
                          &realtime_mechanism_angular_velocity_command_);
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
  if (hasCommand(task_gpio_, "conventional_speed_percent")) {
    result.emplace_back(task_joint_, "conventional_speed_percent",
                        &conventional_speed_percent_command_);
  }
  return command_stop_gate_.export_interfaces(std::move(result));
}

hardware_interface::return_type OnRobotParallelGripperFakeSystem::perform_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &stop) {
  if (conventional_claim_.perform_switch(start, stop)) {
    resetMotion();
    position_command_ = position_state_;
    effort_command_ = 0.0;
    motion_force_n_ = conventional_default_force_n_;
    motion_speed_percent_ = conventional_default_speed_percent_;
    conventional_speed_percent_command_ = conventional_default_speed_percent_;
    conventional_sequence_command_ = nan();
    internal_grip_command_.reset();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn OnRobotParallelGripperFakeSystem::on_activate(
    const rclcpp_lifecycle::State &) {
  recovery_lifecycle_active_ = true;
  realtime_stop_ack_ = 0;
  resetMotion();
  position_command_ = position_state_;
  velocity_state_ = 0.0;
  visual_velocity_state_ = 0.0;
  measured_mechanism_velocity_state_ = 0.0;
  realtime_active_ = false;
  active_mode_state_ = 0.0;
  conventional_sequence_command_ = nan();
  realtime_sequence_command_ = nan();
  deferred_realtime_stop_.clear();
  stop_sequence_command_ = nan();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type OnRobotParallelGripperFakeSystem::read(
    const rclcpp::Time &, const rclcpp::Duration &) {
  contact_spans_.update(position_state_, recovery_lifecycle_active_ &&
      faulted_state_ < .5 && task_position_valid_state_ > .5);
  recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] =
      recovery_lifecycle_active_ && faulted_state_ > 0.5 &&
      std::isfinite(position_state_);
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn OnRobotParallelGripperFakeSystem::on_deactivate(
    const rclcpp_lifecycle::State &) {
  recovery_lifecycle_active_ = false;
  resetMotion();
  velocity_state_ = visual_velocity_state_ = 0.0;
  measured_mechanism_velocity_state_ = 0.0;
  busy_state_ = active_mode_state_ = 0.0;
  contact_spans_.update(position_state_, false);
  recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] = 0;
  realtime_active_ = false;
  position_command_ = position_state_;
  conventional_sequence_command_ = nan();
  realtime_sequence_command_ = nan();
  deferred_realtime_stop_.clear();
  stop_sequence_command_ = nan();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type OnRobotParallelGripperFakeSystem::write(
    const rclcpp::Time &, const rclcpp::Duration &period) {
  auto stop_lock = command_stop_gate_.try_lock();
  if (!stop_lock.owns_lock()) {
    if (recovery_lifecycle_active_ && faulted_state_ <= 0.5) {
      deferred_realtime_stop_.retain(realtime_mode_command_, realtime_sequence_command_,
                                     last_realtime_sequence_);
    }
    return hardware_interface::return_type::OK;
  }
  const double seconds = std::max(0.0, period.seconds());
  const double previous_position = position_state_;
  const double previous_visual = visual_position_state_;
  const double previous_mechanism = measured_mechanism_position_state_;
  bool stop_issued = false;

  if (faulted_state_ > 0.5 || !recovery_lifecycle_active_) {
    resetMotion();
    // Logical faults inhibit motion just as transport faults do. Retire old
    // intent even when no recovery request accompanies this write.
    position_command_ = position_state_;
    conventional_sequence_command_ = nan();
    realtime_sequence_command_ = nan();
    deferred_realtime_stop_.clear();
    realtime_active_ = false;
    active_mode_state_ = 0.0;
    busy_state_ = 0.0;
    velocity_state_ = visual_velocity_state_ = 0.0;
  }

  if (!std::isnan(fault_recovery_sequence_command_)) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(fault_recovery_sequence_command_, sequence)) {
      fault_recovery_sequence_command_ = nan();
      return hardware_interface::return_type::ERROR;
    }
    if (sequence > last_fault_recovery_sequence_) {
      last_fault_recovery_sequence_ = sequence;
      fault_recovery_sequence_ack_state_ = static_cast<double>(sequence);
      (void)read(rclcpp::Time(0), period);
      if (recovery_state_.values[onrobot_gripper_msgs::recovery::Ready] > 0.5) {
        fault_recovery_admission_state_ = 1.0;
        recovery_state_.accept(sequence);
        faulted_state_ = 0.0;
        fault_code_state_ = 0.0;
        realtime_active_ = false;
        active_mode_state_ = 0.0;
        busy_state_ = 0.0;
        position_command_ = position_state_;
        resetMotion();
        velocity_state_ = 0.0;
        visual_velocity_state_ = 0.0;
        conventional_sequence_command_ = nan();
        realtime_sequence_command_ = nan();
        recovery_state_.finish(onrobot_gripper_msgs::recovery::Result::Succeeded);
      } else {
        fault_recovery_admission_state_ = 2.0;
      }
    }
    fault_recovery_sequence_command_ = nan();
    return hardware_interface::return_type::OK;
  }

  if (!std::isnan(stop_sequence_command_)) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(stop_sequence_command_, sequence)) {
      stop_sequence_command_ = nan();
      return hardware_interface::return_type::ERROR;
    }
    (void)sequence;
    realtime_active_ = false;
    active_mode_state_ = 0.0;
    busy_state_ = 0.0;
    // Stop is a one-shot event, not a mode value. Drop every stale command
    // that could otherwise replay motion on the next fake write cycle.
    position_command_ = position_state_;
    resetMotion();
    conventional_sequence_command_ = nan();
    realtime_sequence_command_ = nan();
    deferred_realtime_stop_.clear();
    stop_issued = true;
    stop_sequence_command_ = nan();
  }

  if (faulted_state_ > 0.5 || !recovery_lifecycle_active_)
    return hardware_interface::return_type::OK;

  const auto deferred_stop = deferred_realtime_stop_.pending();
  if (!stop_issued && !deferred_stop && conventional_sequence_command_ < 0.0 &&
      !std::isfinite(realtime_sequence_command_)) {
    return hardware_interface::return_type::OK;
  }
  if (!stop_issued && !deferred_stop && conventional_sequence_command_ > 0.0) {
    uint64_t sequence = 0;
    if (!decodeCommandSequence(conventional_sequence_command_, sequence)) {
      conventional_sequence_command_ = nan();
      return hardware_interface::return_type::ERROR;
    }
    if (!internal_grip_command_.prepare(
            position_command_, position_state_, contact_spans_.span(),
            contact_spans_.valid(), contact_spans_.minimum(), contact_spans_.maximum(),
            task_min_m_, task_max_m_) ||
        !std::isfinite(effort_command_) || effort_command_ < 0.0 ||
        !std::isfinite(position_command_) || position_command_ < task_min_m_ ||
        position_command_ > task_max_m_) {
      position_command_ = position_state_;
      conventional_sequence_command_ = -conventional_sequence_command_;
      resetMotion();
      return hardware_interface::return_type::OK;
    }
    const double force = std::isfinite(effort_command_) && effort_command_ > 0.0
                             ? effort_command_
                             : (is_2fg_ ? conventional_min_force_n_
                                        : conventional_default_force_n_);
    if (force < conventional_min_force_n_ || force > conventional_max_force_n_) {
      // The action controller may already have written the target position
      // before the one-shot intent marker reaches this backend.  Retire that
      // target as well as the marker; otherwise a rejected force request
      // would still move on the next fake write cycle.
      position_command_ = position_state_;
      conventional_sequence_command_ = -conventional_sequence_command_;
      resetMotion();
      return hardware_interface::return_type::OK;
    }
    if (is_2fg_ && (!std::isfinite(conventional_speed_percent_command_) ||
                    conventional_speed_percent_command_ < 1.0 ||
                    conventional_speed_percent_command_ > 100.0 ||
                    std::floor(conventional_speed_percent_command_) !=
                        conventional_speed_percent_command_)) {
      position_command_ = position_state_;
      conventional_sequence_command_ = -conventional_sequence_command_;
      resetMotion();
      return hardware_interface::return_type::OK;
    }
    (void)sequence;
    motion_force_n_ = force;
    motion_speed_percent_ = conventional_speed_percent_command_;
    realtime_active_ = false;
    conventional_target_ = position_command_;
    conventional_sequence_command_ = nan();
  }

  if (!stop_issued && (deferred_stop || std::isfinite(realtime_sequence_command_))) {
    uint64_t sequence = deferred_stop;
    if (!deferred_stop && !decodeCommandSequence(realtime_sequence_command_, sequence)) {
      realtime_sequence_command_ = nan();
      realtime_active_ = false;
      position_command_ = position_state_;
      resetMotion();
      return hardware_interface::return_type::ERROR;
    }
    if (sequence != last_realtime_sequence_) {
      const auto mode = deferred_stop ? -1.0 : realtime_mode_command_;
      realtime_mode_ = std::isfinite(mode) && mode >= 0 && mode <= 3 &&
                              std::floor(mode) == mode
                           ? static_cast<int>(mode)
                           : -1;
      // Stop is an event marker and deliberately has no motion payload.  In
      // particular, do not run the 2FG positive-force validation for the
      // controller's activation/deactivation Stop, whose force interface is
      // normally unset.  Malformed values that merely map to the internal
      // sentinel -1 still go through validation because they are not the
      // exact Stop value written by the controller.
      const bool stop_command = mode == -1.0;
      if (is_2fg_ && !stop_command) {
        const double minimumForce = model_ == "2fg14" ? 40.0 : 0.0;
        const double maximumForce = model_ == "2fg14" ? 196.0 : 95.0;
        const bool validForce = std::isfinite(realtime_force_command_) &&
            realtime_force_command_ >= minimumForce &&
            realtime_force_command_ <= maximumForce;
        const bool positionMode = realtime_mode_ == 0 || realtime_mode_ == 2;
        const bool validVelocity = std::isfinite(realtime_task_velocity_command_) &&
            std::abs(realtime_task_velocity_command_) <= 0.3 &&
            (!positionMode || realtime_task_velocity_command_ >= 0.0);
        const bool validPosition = !positionMode ||
            (std::isfinite(realtime_task_position_command_) &&
             realtime_task_position_command_ >= task_min_m_ &&
             realtime_task_position_command_ <= task_max_m_);
        if (!is_2fg_ || !validForce || !validVelocity || !validPosition) {
          RCLCPP_ERROR(
              rclcpp::get_logger("onrobot_parallel_gripper_fake_system"),
              "realtime command rejected: mode=%d position=%g velocity=%g "
              "force=%g sequence=%g valid_force=%d valid_velocity=%d "
              "valid_position=%d task_range=[%g,%g]",
              realtime_mode_, realtime_task_position_command_,
              realtime_task_velocity_command_, realtime_force_command_,
              realtime_sequence_command_, validForce, validVelocity,
              validPosition, task_min_m_, task_max_m_);
          realtime_sequence_command_ = nan();
          realtime_active_ = false;
          position_command_ = position_state_;
          resetMotion();
          return hardware_interface::return_type::ERROR;
        }
      }
      if (!is_2fg_ && (unloaded_motion_enabled_ || model_ == "rg2ft") && !stop_command) {
        const bool valid_position = realtime_mode_ == 0 &&
            std::isfinite(realtime_task_position_command_) &&
            realtime_task_position_command_ >= task_min_m_ &&
            realtime_task_position_command_ <= task_max_m_ &&
            std::isfinite(realtime_force_command_) && realtime_force_command_ > 0.0 &&
            realtime_force_command_ <= conventional_max_force_n_;
        const double max_degrees_per_second =
            model_ == "rg6" ? 48.65 : model_ == "rg2ft" ? 67.4 : 67.35;
        const bool valid_velocity = realtime_mode_ == 1 &&
            std::isfinite(realtime_mechanism_angular_velocity_command_) &&
            std::abs(realtime_mechanism_angular_velocity_command_) <=
                max_degrees_per_second * std::acos(-1.0) / 180.0 &&
            (model_ != "rg2ft" || (std::isfinite(realtime_force_command_) &&
             (realtime_force_command_ == 0.0 ||
              (realtime_force_command_ >= 3.0 && realtime_force_command_ <= 40.0))));
        if (!valid_position && !valid_velocity) {
          realtime_sequence_command_ = nan();
          position_command_ = position_state_;
          resetMotion();
          return hardware_interface::return_type::ERROR;
        }
      }
      realtime_active_ = realtime_mode_ >= 0 &&
                         realtime_mode_ <= (is_2fg_ ? 3 : 1);
      // The new conventional owner may already have published its first goal
      // while the prior realtime owner's Stop was deferred.
      const bool retain_conventional = deferred_stop && conventional_claim_.active();
      // A fresh realtime operation supersedes a rejected conventional marker.
      // Otherwise the marker would freeze subsequent cycles of this operation.
      if (!retain_conventional) conventional_sequence_command_ = nan();
      if (!realtime_active_) {
        if (!retain_conventional) position_command_ = position_state_;
        resetMotion();
        stop_issued = deferred_stop != 0;
      }
      last_realtime_sequence_ = sequence;
      if (stop_command) realtime_stop_ack_ = static_cast<double>(sequence);
      requested_command_sequence_state_ = static_cast<double>(sequence);
      applied_command_sequence_state_ = static_cast<double>(sequence);
      if (!deferred_stop) realtime_sequence_command_ = nan();
    }
    deferred_realtime_stop_.clear();
  }

  if (realtime_active_) {
    if ((realtime_mode_ == 0 || realtime_mode_ == 2) &&
        std::isfinite(realtime_task_position_command_)) {
      const double target = std::clamp(realtime_task_position_command_,
                                       task_min_m_, task_max_m_);
      if (is_2fg_) {
        const double speed = std::isfinite(realtime_task_velocity_command_)
                                 ? std::clamp(realtime_task_velocity_command_, 0.0, 0.3)
                                 : 0.0;
        if (unloaded_motion_enabled_)
          position_state_ = unloaded_motion_.position(
              position_state_, target, speed, seconds, false);
        else
          position_state_ += std::clamp(target - position_state_,
                                        -speed * seconds, speed * seconds);
      } else {
        position_state_ = unloaded_motion_enabled_
            ? advanceRgPosition(target, realtime_force_command_, seconds) : target;
      }
    } else if (realtime_mode_ == 1 || realtime_mode_ == 3) {
      // Velocity motion changes the starting position. A later position
      // command must recheck the deadzone even if its numeric target repeats.
      rg2ft_target_seen_ = rg2ft_position_inhibited_ = false;
      if (is_2fg_ && std::isfinite(realtime_task_velocity_command_)) {
        if (unloaded_motion_enabled_)
          position_state_ = unloaded_motion_.velocity(position_state_,
              realtime_task_velocity_command_, seconds, task_min_m_, task_max_m_);
        else
          position_state_ = std::clamp(
              position_state_ + realtime_task_velocity_command_ * seconds,
              task_min_m_, task_max_m_);
      } else if (!is_2fg_ &&
                 std::isfinite(
                     realtime_mechanism_angular_velocity_command_)) {
        const double angle = unloaded_motion_enabled_
            ? unloaded_rg_motion_.velocity(rgAngle(position_state_),
                realtime_mechanism_angular_velocity_command_, rgAngle(task_min_m_),
                rgAngle(task_max_m_), seconds)
            : std::clamp(rgAngle(position_state_) +
                realtime_mechanism_angular_velocity_command_ * seconds,
                rgAngle(task_min_m_), rgAngle(task_max_m_));
        position_state_ = angle <= rgAngle(task_min_m_) ? task_min_m_
            : angle >= rgAngle(task_max_m_) ? task_max_m_
            : std::clamp(rgAperture(angle), task_min_m_, task_max_m_);
      }
    }
    effort_state_ = nan();
    const bool position_pending = (realtime_mode_ == 0 || realtime_mode_ == 2) &&
        (!is_2fg_ || realtime_task_velocity_command_ > 0) &&
        std::abs(realtime_task_position_command_ - position_state_) > (model_ == "rg2ft" && rg2ft_position_inhibited_ ? .0023 : .00005);
    const double velocity_command = is_2fg_ ? realtime_task_velocity_command_
        : realtime_mechanism_angular_velocity_command_;
    const bool velocity_pending = (realtime_mode_ == 1 || realtime_mode_ == 3) &&
        ((velocity_command > 0 && position_state_ < task_max_m_) ||
         (velocity_command < 0 && position_state_ > task_min_m_));
    busy_state_ = std::abs(position_state_ - previous_position) > 1e-12 ||
        (unloaded_motion_enabled_ && (position_pending || velocity_pending)) ? 1.0 : 0.0;
    active_mode_state_ = static_cast<double>(realtime_mode_ + 2);
    successful_cycles_state_ += 1.0;
  } else {
    const double position = conventional_claim_.active() ? conventional_target_ : position_command_;
    if (std::isfinite(position)) {
      const double target =
          std::clamp(position, task_min_m_, task_max_m_);
      if (!fake_stall_ && !stop_issued) {
        if (unloaded_motion_enabled_ && !is_2fg_) {
          position_state_ = advanceRgPosition(target, motion_force_n_, seconds);
        } else if (unloaded_motion_enabled_) {
          const auto direction = target >= position_state_
              ? onrobot::ConventionalVelocityDirection::Opening
              : onrobot::ConventionalVelocityDirection::Closing;
          const auto speed = onrobot::conventionalVelocityMmS(
              model_ == "2fg14" ? onrobot::Model::TwoFG14 : onrobot::Model::TwoFG7,
              onrobot::ConventionalVelocityCalibration::B,
              direction, motion_force_n_, conventional_max_force_n_, motion_speed_percent_);
          if (!speed) {
            resetMotion();
            return hardware_interface::return_type::ERROR;
          }
          position_state_ = unloaded_motion_.position(
              position_state_, target, *speed / 1000.0, seconds, true);
        } else if (fake_motion_speed_m_s_ > 0.0 && seconds > 0.0) {
          const double maximum_step = fake_motion_speed_m_s_ * seconds;
          position_state_ += std::clamp(
              target - position_state_, -maximum_step, maximum_step);
        } else {
          position_state_ = target;
        }
      }
    }
    effort_state_ = nan();
    active_mode_state_ = !stop_issued &&
                                 std::abs(position - position_state_) >
                                     (model_ == "rg2ft" && rg2ft_position_inhibited_ ? .0023 : 1e-9)
                             ? 1.0
                             : 0.0;
    busy_state_ = active_mode_state_;
  }

  position_state_ = std::clamp(position_state_, task_min_m_, task_max_m_);
  updateDerivedState(seconds);
  sample_sequence_state_ += 1.0;
  contact_spans_.update(position_state_, recovery_lifecycle_active_ &&
      faulted_state_ < .5 && task_position_valid_state_ > .5);
  if (seconds > 0.0) {
    velocity_state_ = (position_state_ - previous_position) / seconds;
    visual_velocity_state_ =
        (visual_position_state_ - previous_visual) / seconds;
    measured_mechanism_velocity_state_ =
        (measured_mechanism_position_state_ - previous_mechanism) / seconds;
    measured_mechanism_angular_velocity_state_ = model_ == "rg2ft" ? -visual_velocity_state_ : visual_velocity_state_;
  } else {
    velocity_state_ = visual_velocity_state_ = 0.0;
    measured_mechanism_velocity_state_ = measured_mechanism_angular_velocity_state_ = 0.0;
  }
  updateDiagnosticStates();
  connection_state_ = active_mode_state_ > 0.0 ? 4.0 : 3.0;
  return hardware_interface::return_type::OK;
}

void OnRobotParallelGripperFakeSystem::resetMotion() {
  unloaded_motion_.stop();
  unloaded_rg_motion_.stop();
  conventional_target_ = position_state_;
  rg2ft_target_seen_ = rg2ft_position_inhibited_ = false;
  velocity_state_ = visual_velocity_state_ = 0.0;
  measured_mechanism_velocity_state_ = measured_mechanism_angular_velocity_state_ = 0.0;
  busy_state_ = active_mode_state_ = 0.0;
  realtime_active_ = false;
  connection_state_ = faulted_state_ > .5 ? 6.0 : 3.0;
  updateDiagnosticStates();
}

double OnRobotParallelGripperFakeSystem::rgAngle(double aperture) const {
  if (model_ == "rg2ft") return rg2ftMechanismAngle(aperture);
  return assembly_profile_ ? assembly_profile_->map().apertureToJoint(aperture)
                           : rg_kinematics_->widthToFingerAngle(aperture);
}

double OnRobotParallelGripperFakeSystem::rgAperture(double angle) const {
  if (model_ == "rg2ft") return rg2ftMechanismWidth(angle);
  return assembly_profile_ ? assembly_profile_->map().jointToAperture(angle)
                           : rg_kinematics_->fingerAngleToWidth(angle);
}

double OnRobotParallelGripperFakeSystem::advanceRgPosition(
    double target, double force, double period) {
  if (model_ == "rg2ft" && (!rg2ft_target_seen_ || target != rg2ft_motion_target_)) {
    rg2ft_target_seen_ = true;
    rg2ft_motion_target_ = target;
    rg2ft_position_inhibited_ = std::abs(velocity_state_) < .0005 &&
        std::abs(target-position_state_) <= .0023;
  }
  if (model_ == "rg2ft" && rg2ft_position_inhibited_) return position_state_;
  const double target_angle = rgAngle(target);
  const double approach_width = std::clamp(
      target + std::copysign(.010, position_state_-target), task_min_m_, task_max_m_);
  const double approach_angle = std::abs(rgAngle(approach_width)-target_angle);
  const double angle = unloaded_rg_motion_.position(
      rgAngle(position_state_), target_angle, force, approach_angle, period);
  // Reversing a moving linkage preserves momentum. Bound the integrated angle
  // before the selected assembly converts it, and retire outward momentum.
  if (angle <= rgAngle(task_min_m_)) {
    if (angle < rgAngle(task_min_m_)) unloaded_rg_motion_.stop();
    return task_min_m_;
  }
  if (angle >= rgAngle(task_max_m_)) {
    if (angle > rgAngle(task_max_m_)) unloaded_rg_motion_.stop();
    return task_max_m_;
  }
  return rgAperture(angle);
}

void OnRobotParallelGripperFakeSystem::updateDerivedState(double) {
  if (is_2fg_) {
    visual_position_state_ = (position_state_ - geometry_aperture_at_zero_m_) / 2.0;
    measured_mechanism_position_state_ =
        raw_min_m_ + 2.0 * visual_position_state_;
  } else if (model_ == "rg2ft") {
    measured_mechanism_angular_position_state_ = rgAngle(position_state_);
    visual_position_state_ = rg2ftCadJointFromWidth(position_state_);
  } else if (assembly_profile_) {
    visual_position_state_ = assembly_profile_->map().apertureToJoint(position_state_);
    measured_mechanism_angular_position_state_ =
        assembly_profile_->map().jointToMechanism(visual_position_state_);
  } else {
    visual_position_state_ = rg_kinematics_->widthToFingerAngle(position_state_);
    measured_mechanism_angular_position_state_ =
        visual_position_state_ - rg_kinematics_->cadZeroPhase();
  }
}

void OnRobotParallelGripperFakeSystem::updateDiagnosticStates() {
  diagnostic_states_.fill(nan());
  setDiagnostic(diagnostic_states_, DiagnosticInterface::StatusValid, 1.0);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::RawStatus, 0.0);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::Busy, busy_state_);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::GripDetected,
                grip_detected_state_);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::SampleSequence,
                sample_sequence_state_);
  setDiagnostic(diagnostic_states_, DiagnosticInterface::Age, 0.0);
  if (is_2fg_) {
    setDiagnostic(diagnostic_states_, DiagnosticInterface::ConventionalPowerValid,
                  1.0);
    setDiagnostic(diagnostic_states_, DiagnosticInterface::MaximumForce,
                  conventional_max_force_n_);
    setDiagnostic(diagnostic_states_,
                  DiagnosticInterface::ConventionalVelocityCalibration,
                  model_ == "2fg7" && !unloaded_motion_enabled_ ? 1.0 : 2.0);
    setDiagnostic(diagnostic_states_,
                  DiagnosticInterface::ConventionalVelocityCalibrationValid, 1.0);
    setDiagnostic(diagnostic_states_,
                  DiagnosticInterface::ConventionalDefaultForce,
                  conventional_default_force_n_);
  } else {
    setDiagnostic(diagnostic_states_, DiagnosticInterface::ConventionalPowerValid,
                  0.0);
    setDiagnostic(diagnostic_states_,
                  DiagnosticInterface::ConventionalVelocityCalibrationValid, 0.0);
  }
  if (std::isfinite(realtime_force_command_)) {
    setDiagnostic(diagnostic_states_, DiagnosticInterface::CommandForce,
                  realtime_force_command_);
    setDiagnostic(diagnostic_states_,
                  DiagnosticInterface::CommandForceValid, 1.0);
    setDiagnostic(diagnostic_states_, DiagnosticInterface::ForceProvenance,
                  static_cast<double>(onrobot::DiagnosticProvenance::CommandDerived));
  }
  if (force_valid_state_ > 0.5 && std::isfinite(effort_state_)) {
    setDiagnostic(diagnostic_states_, DiagnosticInterface::MeasuredForce,
                  effort_state_);
    setDiagnostic(diagnostic_states_,
                  DiagnosticInterface::MeasuredForceValid, 1.0);
    setDiagnostic(diagnostic_states_, DiagnosticInterface::ForceProvenance,
                  static_cast<double>(onrobot::DiagnosticProvenance::Measured));
  }
}

bool OnRobotParallelGripperFakeSystem::hasState(
    const hardware_interface::ComponentInfo &joint,
    const std::string &name) const {
  return std::any_of(joint.state_interfaces.begin(), joint.state_interfaces.end(),
                     [&name](const auto &interface) {
                       return interface.name == name;
                     });
}

bool OnRobotParallelGripperFakeSystem::hasCommand(
    const hardware_interface::ComponentInfo &joint,
    const std::string &name) const {
  return std::any_of(joint.command_interfaces.begin(),
                     joint.command_interfaces.end(),
                     [&name](const auto &interface) {
                       return interface.name == name;
                     });
}

} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(
    onrobot_gripper_hardware::OnRobotParallelGripperFakeSystem,
    hardware_interface::SystemInterface)
