#include "onrobot_gripper_hardware/onrobot_three_finger_fake_system.hpp"
#include "onrobot_gripper_hardware/task_resources.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

namespace onrobot_gripper_hardware {
namespace tf = onrobot_gripper_msgs::three_finger;
using Return = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;

Return OnRobotThreeFingerFakeSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (SystemInterface::on_init(params) != Return::SUCCESS)
    return Return::ERROR;
  try {
    const auto &info = params.hardware_info;
    auto value = [&](const std::string &key, const std::string &fallback) {
      auto it = info.hardware_parameters.find(key);
      return it == info.hardware_parameters.end() ? fallback : it->second;
    };
    const auto model = value("model", "3fg25");
    if (model != "3fg15" && model != "3fg25")
      throw std::invalid_argument("Fake 3FG motion supports 3FG15 and 3FG25");
    const auto product = model == "3fg15" ? ThreeFingerModel::ThreeFG15
                                          : ThreeFingerModel::ThreeFG25;
    motion_ = UnloadedThreeFingerMotion(product);
    const auto mode = value("fake_motion_mode", "auto");
    if (mode != "auto" && mode != "unloaded" && mode != "instant")
      throw std::invalid_argument(
          "fake_motion_mode must be auto, unloaded or instant");
    instant_ = mode == "instant";
    const auto position =
        value("fingertip_position", model == "3fg15" ? "2" : "3");
    if (position != "1" && position != "2" && position != "3")
      throw std::invalid_argument("Invalid fingertip_position");
    const auto material = value("fingertip_material",
                                model == "3fg15" ? "13_silicone" : "silicone");
    geometry_ = ThreeFingerGeometry::stock(
        ament_index_cpp::get_package_share_directory("onrobot_gripper_description") +
            "/config/three_finger_configurations.yaml", model, std::stoi(position), material);
    const auto diameter_text = value("fingertip_diameter_m", "");
    if (!diameter_text.empty()) {
      size_t used = 0;
      const double diameter = std::stod(diameter_text, &used);
      if (used != diameter_text.size() || !std::isfinite(diameter) ||
          std::abs(diameter - geometry_.tipDiameter()) > 1e-9)
        throw std::invalid_argument("Tip diameter does not match the stock fingertip selection");
    }
    const auto lower_text = value("urdf_finger_angle_minimum", "");
    if (lower_text.empty() && model == "3fg15")
      throw std::invalid_argument("3FG15 requires the mounting-specific "
                                  "closing limit from its description");
    if (!lower_text.empty()) {
      size_t parsed = 0;
      const double lower = std::stod(lower_text, &parsed);
      if (parsed != lower_text.size())
        throw std::invalid_argument("Invalid urdf_finger_angle_minimum");
      geometry_.limitClosure(geometry_.visualOffset() - lower);
    }
    // Force is a native percentage. MOVE speed does not depend on this value.
    const auto force_text = value("default_force_percent", "20");
    size_t used = 0;
    default_force_ = std::stod(force_text, &used);
    if (used != force_text.size() || !std::isfinite(default_force_) ||
        default_force_ < 1 || default_force_ > 100)
      throw std::invalid_argument("default_force_percent must be 1-100");
    const auto resources = taskResources(info, "grip_diameter", "finger_angle");
    task_name_ = resources.task.name;
    physical_name_ = resources.physical->name;
    states_.clear();
    has_force_ = false;
    size_t extended = 0;
    for (const auto *component : {&resources.task, resources.physical}) {
      const auto &joint = *component;
      if (joint.name != task_name_ && joint.name != physical_name_)
        throw std::invalid_argument("Unexpected 3FG joint");
      if (states_.count(joint.name))
        throw std::invalid_argument("Duplicate joint");
      for (const auto &s : joint.state_interfaces)
        if (!states_[joint.name]
                 .emplace(s.name, std::numeric_limits<double>::quiet_NaN())
                 .second)
          throw std::invalid_argument("Duplicate state interface");
      if (!states_[joint.name].count("position") ||
          !states_[joint.name].count("velocity"))
        throw std::invalid_argument(
            "3FG joints require position and velocity state");
      bool has_position = false;
      for (const auto &c : joint.command_interfaces) {
        if (joint.name != task_name_)
          throw std::invalid_argument("finger_angle is state-only");
        if (c.name == "position" && !has_position)
          has_position = true;
        else if (c.name == "effort" && !has_force_)
          has_force_ = true;
        else if (std::find(tf::command_names.begin(), tf::command_names.end(),
                           c.name) != tf::command_names.end())
          ++extended;
        else
          throw std::invalid_argument("Unexpected command interface");
      }
      if (joint.name == task_name_ && !has_position)
        throw std::invalid_argument("Diameter command missing");
    }
    if (!states_.count(task_name_) || !states_.count(physical_name_))
      throw std::invalid_argument("3FG joint missing");
    if (extended != 0 && extended != tf::CommandCount)
      throw std::invalid_argument(
          "Incomplete conventional 3FG command interfaces");
    extended_ = extended == tf::CommandCount;
    applied_force_ = default_force_;
    diameter_ = geometry_.maximum();
    angle_ = geometry_.angle(diameter_);
    hold();
    publish();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_fake_system"),
                 "Invalid fake 3FG configuration: %s", e.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}
std::vector<hardware_interface::StateInterface>
OnRobotThreeFingerFakeSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> out;
  for (auto &[joint, interfaces] : states_)
    for (auto &[name, value] : interfaces)
      out.emplace_back(joint, name, &value);
  return out;
}
std::vector<hardware_interface::CommandInterface>
OnRobotThreeFingerFakeSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(task_name_, "position", &command_);
  if (has_force_)
    out.emplace_back(task_name_, "effort", &force_);
  if (extended_)
    for (size_t i = 0; i < tf::CommandCount; ++i)
      out.emplace_back(task_name_, tf::command_names[i], &extra_[i]);
  return out;
}
void OnRobotThreeFingerFakeSystem::set(const std::string &joint,
                                       const std::string &name, double value) {
  auto j = states_.find(joint);
  if (j == states_.end())
    return;
  auto s = j->second.find(name);
  if (s != j->second.end())
    s->second = value;
}
void OnRobotThreeFingerFakeSystem::hold() {
  motion_.stop();
  command_ = target_external_ = diameter_;
  force_ = default_force_;
}
Return
OnRobotThreeFingerFakeSystem::on_activate(const rclcpp_lifecycle::State &) {
  active_ = true;
  claimed_ = explicit_claim_ = false;
  request_ = stop_ = applied_ = stopped_ = rejected_ = 0;
  extra_.fill(0);
  hold();
  publish();
  return Return::SUCCESS;
}
Return
OnRobotThreeFingerFakeSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  active_ = claimed_ = false;
  hold();
  publish();
  return Return::SUCCESS;
}
Result OnRobotThreeFingerFakeSystem::perform_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &stop) {
  auto contains = [this](const auto &items) {
    return std::find(items.begin(), items.end(), task_name_ + "/position") !=
           items.end();
  };
  if (contains(stop)) {
    claimed_ = explicit_claim_ = false;
    hold();
    publish();
  }
  if (contains(start)) {
    hold();
    claimed_ = true;
    explicit_claim_ =
        std::find(start.begin(), start.end(),
                  task_name_ + "/" + tf::command_names[tf::Request]) !=
        start.end();
    if (tf::sequence(extra_[tf::Request]))
      request_ = extra_[tf::Request];
    if (tf::sequence(extra_[tf::Stop]))
      stop_ = extra_[tf::Stop];
    publish();
  }
  return Result::OK;
}
Result OnRobotThreeFingerFakeSystem::read(const rclcpp::Time &,
                                          const rclcpp::Duration &) {
  if (active_)
    ++sequence_;
  set(task_name_, "sample_sequence", sequence_);
  set(task_name_, "sample_age", 0);
  return Result::OK;
}
Result OnRobotThreeFingerFakeSystem::write(const rclcpp::Time &,
                                           const rclcpp::Duration &period) {
  if (!active_ || !claimed_) {
    hold();
    publish();
    return Result::OK;
  }
  const double dt = period.seconds();
  if (!std::isfinite(dt) || dt <= 0 || dt > 1) {
    hold();
    publish();
    return Result::OK;
  }
  bool new_request = !explicit_claim_;
  if (explicit_claim_) {
    if (!tf::sequence(extra_[tf::Stop]) || !tf::sequence(extra_[tf::Request])) {
      hold();
      publish();
      return Result::ERROR;
    }
    if (extra_[tf::Stop] > stop_) {
      stop_ = stopped_ = extra_[tf::Stop];
      request_ = std::max(request_, extra_[tf::Request]);
      hold();
      publish();
      return Result::OK;
    }
    new_request = extra_[tf::Request] > request_;
    if (new_request)
      request_ = extra_[tf::Request];
  }
  if (new_request) {
    const bool internal = explicit_claim_ && extra_[tf::GripType] == 1;
    const double target =
        command_ - (internal ? 2 * geometry_.tipDiameter() : 0);
    if (!std::isfinite(target) || target < geometry_.minimum() - 1e-10 ||
        target > geometry_.maximum() + 1e-10 || !std::isfinite(force_) ||
        force_ < 1 || force_ > 100 ||
        (explicit_claim_ &&
         ((extra_[tf::GripType] != 0 && extra_[tf::GripType] != 1) ||
          (extra_[tf::Operation] != 0 && extra_[tf::Operation] != 1)))) {
      rejected_ = request_;
      RCLCPP_WARN(
          rclcpp::get_logger("onrobot_three_finger_fake_system"),
          "Rejected invalid 3FG diameter, force or command; holding position");
      hold();
      publish();
      return Result::OK;
    }
    applied_force_ = force_;
    target_external_ =
        std::clamp(target, geometry_.minimum(), geometry_.maximum());
    if (explicit_claim_)
      applied_ = request_;
  }
  const double previous_diameter = diameter_, previous_angle = angle_;
  const double target = geometry_.angle(target_external_);
  angle_ = instant_ ? target : motion_.position(angle_, target, dt);
  const double bounded = std::clamp(
      angle_, geometry_.openAngle(),
      std::min(geometry_.closedAngle(), geometry_.angle(geometry_.minimum())));
  if (bounded != angle_) {
    angle_ = bounded;
    motion_.stop();
  }
  diameter_ = std::clamp(geometry_.diameter(angle_), geometry_.minimum(),
                         geometry_.maximum());
  publish((diameter_ - previous_diameter) / dt,
          -(angle_ - previous_angle) / dt);
  return Result::OK;
}
void OnRobotThreeFingerFakeSystem::publish(double velocity,
                                           double angular_velocity) {
  set(task_name_, tf::state_names[tf::InternalDiameter],
      diameter_ + 2 * geometry_.tipDiameter());
  set(task_name_, tf::state_names[tf::MinimumInternal],
      geometry_.minimum() + 2 * geometry_.tipDiameter());
  set(task_name_, tf::state_names[tf::MaximumInternal],
      geometry_.maximum() + 2 * geometry_.tipDiameter());
  set(task_name_, tf::state_names[tf::ForcePercent], applied_force_);
  set(task_name_, tf::state_names[tf::ForceGripDetected], 0);
  set(task_name_, tf::state_names[tf::CalibrationValid], active_ ? 1 : 0);
  set(task_name_, tf::state_names[tf::GripLost], 0);
  set(task_name_, tf::state_names[tf::Applied], applied_);
  set(task_name_, tf::state_names[tf::StopAck], stopped_);
  set(task_name_, tf::state_names[tf::RecoveredStop], 0);
  set(task_name_, tf::state_names[tf::Rejected], rejected_);
  set(task_name_, tf::state_names[tf::BackendReady], active_ ? 1 : 0);
  set(task_name_, tf::state_names[tf::MoveObstructed], 0);
  set(task_name_, tf::state_names[tf::GripSupported], 1);
  set(task_name_, "position", diameter_);
  set(task_name_, "velocity", velocity);
  const double visual_angle = std::clamp(
      geometry_.visualOffset() - angle_,
      std::min(0.0, geometry_.visualOffset() - geometry_.closedAngle()),
      geometry_.visualOffset());
  set(physical_name_, "position", visual_angle);
  set(physical_name_, "velocity", angular_velocity);
  set(physical_name_, "measured_angular_position", visual_angle);
  set(physical_name_, "measured_angular_velocity", angular_velocity);
  set(physical_name_, "position_valid", active_ ? 1 : 0);
  set(physical_name_, "velocity_valid", active_ ? 1 : 0);
  set(task_name_, "minimum_external_diameter", geometry_.minimum());
  set(task_name_, "maximum_external_diameter", geometry_.maximum());
  const bool busy =
      active_ && claimed_ && std::abs(diameter_ - target_external_) > 1e-7;
  set(task_name_, "busy", busy ? 1 : 0);
  set(task_name_, "connection_state", active_ ? (busy ? 4 : 3) : 1);
  set(task_name_, "task_position_valid", active_ ? 1 : 0);
  for (const auto *name :
       {"force_valid", "grip_detected", "active_mode", "faulted", "fault_code",
        "firmware_qualification", "diagnostic_status_valid"})
    set(task_name_, name, 0);
}
} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotThreeFingerFakeSystem,
                       hardware_interface::SystemInterface)
