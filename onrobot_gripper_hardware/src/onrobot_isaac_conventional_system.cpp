#include "onrobot_gripper_hardware/onrobot_isaac_conventional_system.hpp"
#include "onrobot_gripper_hardware/task_resources.hpp"
#include "onrobot_gripper_hardware/rg2ft_kinematics.hpp"

#include "onrobot_gripper_hardware/command_sequence.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <onrobot_tool_api/model_capabilities.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace onrobot_gripper_hardware {
namespace rp = onrobot_gripper_msgs::recovery;
using Return = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
namespace {
constexpr double tolerance = 1e-5;
constexpr auto retry_period = std::chrono::milliseconds(10);
constexpr auto operation_timeout = std::chrono::seconds(2);
double nan() { return std::numeric_limits<double>::quiet_NaN(); }
std::string activationId() {
  static std::atomic<uint64_t> serial{0};
  std::random_device random;
  std::ostringstream out;
  out << std::hex << random() << '-' << random() << '-'
      << std::chrono::steady_clock::now().time_since_epoch().count() << '-'
      << ++serial;
  return out.str();
}
int64_t stamp(const onrobot_gripper_msgs::msg::ConventionalSimState &s) {
  return int64_t(s.header.stamp.sec) * 1000000000LL + s.header.stamp.nanosec;
}
} // namespace

Return OnRobotIsaacConventionalSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (SystemInterface::on_init(params) != Return::SUCCESS)
    return Return::ERROR;
  try {
    const auto &info = params.hardware_info;
    if (info.is_async)
      throw std::invalid_argument(
          "Conventional Isaac requires synchronous read/write");
    const auto value = [&](const std::string &key,
                           const std::string &fallback) {
      const auto it = info.hardware_parameters.find(key);
      return it == info.hardware_parameters.end() ? fallback : it->second;
    };
    const auto number = [&](const std::string &text) {
      size_t used = 0;
      const double v = std::stod(text, &used);
      if (used != text.size() || !std::isfinite(v))
        throw std::invalid_argument(
            "Invalid numeric Conventional setting");
      return v;
    };
    model_ = value("model", "2fg7");
    if (model_ != "2fg7" && model_ != "2fg14" && model_ != "rg2" && model_ != "rg6" && model_ != "rg2ft")
      throw std::invalid_argument("Native Isaac supports 2FG7, 2FG14, RG2, RG6 and RG2-FT");
    rg2ft_ = model_ == "rg2ft";
    configuration_ = value("isaac_conventional_configuration", "");
    const bool inward = configuration_ == "standard_inward" && (model_ == "2fg7" || model_ == "2fg14");
    const bool aluminum = model_ == "2fg7" &&
        (configuration_ == "aluminum_outward" || configuration_ == "aluminum_inward");
    std::string expected_configuration = aluminum ? configuration_ : "standard_outward";
    minimum_aperture_ = model_ == "2fg14" ? .055 : .033;
    maximum_aperture_ = model_ == "2fg14" ? .105 : .071;
    minimum_joint_ = 0.;
    maximum_stroke_ = model_ == "2fg14" ? .025 : .019;
    minimum_force_ = model_ == "2fg14" ? 40. : 20.;
    maximum_force_ = model_ == "2fg14" ? 280. : 140.;
    const bool x_tip = configuration_ == "x_rg" && (model_ == "rg2" || model_ == "rg6");
    if (inward || aluminum || x_tip) {
      if (!info.hardware_parameters.count("model") || !info.hardware_parameters.count("task_min_m"))
        throw std::invalid_argument("Configured conventional geometry requires an explicit model and aperture limits");
    }
    if (aluminum) {
      const bool outward = configuration_ == "aluminum_outward";
      minimum_aperture_ = outward ? .035 : .001;
      maximum_aperture_ = outward ? .073 : .039;
    } else if (inward) {
      expected_configuration = "standard_inward";
      minimum_aperture_ = model_ == "2fg14" ? .00498 : 0.;
      maximum_aperture_ = model_ == "2fg14" ? .05498 : .037;
      minimum_joint_ = model_ == "2fg14" ? 0. : .0005;
    }
    if (model_ == "rg2" || model_ == "rg6") {
      expected_configuration = x_tip ? "x_rg" : "standard_rg";
      rg_geometry_ = std::make_unique<RgCadKinematics>(model_ == "rg6",
          x_tip ? RgCadKinematics::Fingertip::X : RgCadKinematics::Fingertip::Standard);
      if (x_tip) {
        const double degrees = model_ == "rg6" ? 74.36125946044922 : 75.26380920410156;
        maximum_stroke_ = degrees * (std::acos(-1.) / 180.);
      } else {
        maximum_stroke_ = (model_ == "rg6" ? 68.3424072265625 : 70.05999755859375) * std::acos(-1.) / 180.;
      }
      minimum_joint_ = rg_geometry_->widthToFingerAngle(0.);
      minimum_aperture_ = 0.;
      maximum_aperture_ = x_tip ? (model_ == "rg6" ? .1508 : .1008) :
          rg_geometry_->fingerAngleToWidth(maximum_stroke_);
      minimum_force_ = 0.;
      maximum_force_ = model_ == "rg6" ? 120. : 40.;
    }
    if (rg2ft_) {
      expected_configuration = "standard_rg2ft";
      minimum_aperture_ = 0.; maximum_aperture_ = .100;
      minimum_joint_ = 0.; maximum_stroke_ = 1.1881;
      minimum_force_ = .05; maximum_force_ = 40.;
    }
    const double geometry_tolerance = x_tip ? 0. : 1e-12;
    if (configuration_ != expected_configuration ||
        std::abs(number(value("task_min_m", "0")) - minimum_aperture_) > geometry_tolerance ||
        std::abs(number(value("task_max_m", "0")) - maximum_aperture_) > geometry_tolerance ||
        std::abs(number(value("physical_min_m", "-1")) - minimum_joint_) > geometry_tolerance ||
        std::abs(number(value("physical_max_m", "0")) - maximum_stroke_) > geometry_tolerance)
      throw std::invalid_argument("Conventional Isaac requires standard "
                                  "finger geometry matching the selected model");
    default_effort_ = number(value("default_force_n", std::to_string((rg_geometry_ || rg2ft_) ? 10. : minimum_force_)));
    speed_ = number(value("speed_percent", "50"));
    const double lease = number(value("isaac_state_timeout_ms", "250"));
    if (default_effort_ <= 0 || default_effort_ < minimum_force_ || default_effort_ > maximum_force_ || speed_ < 1 ||
        speed_ > 100 || std::floor(speed_) != speed_ || lease < 20 ||
        lease > 2000)
      throw std::invalid_argument(
          "Invalid conventional force, speed or feedback timeout");
    timeout = std::chrono::milliseconds(static_cast<int>(lease));
    command_topic_ = value("isaac_conventional_commands_topic", command_topic_);
    state_topic_ = value("isaac_conventional_states_topic", state_topic_);
    if (command_topic_.empty() || state_topic_.empty() ||
        command_topic_ == state_topic_)
      throw std::invalid_argument(
          "Conventional command and state topics must differ");
    const auto resources = taskResources(info, "grip_stroke", rg2ft_ ? "right_outer_proximal_finger_joint" : (rg_geometry_ ? "finger_joint" : "finger_stroke"));
    task_name_ = resources.task.name;
    physical_name_ = resources.physical->name;
    for (const auto &c : resources.task.command_interfaces)
      if (!commands_.emplace(c.name, nan()).second)
        throw std::invalid_argument("Duplicate command interface");
    for (const auto *name :
         {"position", "effort", "conventional_speed_percent",
          "conventional_command_sequence", "stop_command_sequence",
          "fault_recovery_command_sequence"})
      if (!((rg_geometry_ || rg2ft_) && std::string(name) == "conventional_speed_percent") && !commands_.count(name))
        throw std::invalid_argument("Missing conventional command interface");
    if (rg2ft_) {
      for (const auto *name : {"realtime_mode", "realtime_task_position",
           "realtime_mechanism_angular_velocity", "realtime_force", "realtime_command_sequence"})
        if (!commands_.count(name)) throw std::invalid_argument("Missing RG2-FT realtime interface");
    }
    for (const auto *resource : {&resources.task, resources.physical}) {
      for (const auto &s : resource->state_interfaces)
        if (!states_[resource->name].emplace(s.name, nan()).second)
          throw std::invalid_argument("Duplicate state interface");
      for (const auto *name : {"position", "velocity"})
        if (!states_[resource->name].count(name))
          throw std::invalid_argument(
              "Conventional requires position and velocity state");
    }
    for (const auto *name :
         {"faulted", "connection_state", "reconnects", "failed_cycles",
          "fault_recovery_command_sequence_ack",
          "fault_recovery_command_admission"})
      if (!states_[task_name_].count(name))
        throw std::invalid_argument("Missing recovery core state");
    for (const auto *name : rp::names)
      if (!states_[task_name_].count(name))
        throw std::invalid_argument("Missing recovery protocol state");
    for (const auto *name :
         {"task_position_valid", "sample_age", "sample_sequence", "force_valid",
          "busy", "grip_detected"})
      if (!states_[task_name_].count(name))
        throw std::invalid_argument("Missing feedback validity state");
    // A finite initial display pose is not a measurement.
    q_ = nan();
    aperture_ = nan();
    command_ = nan();
    effort_ = default_effort_;
    recovery_command_ = conventional_ = stop_command_ = nan();
    expose(Clock::now());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_isaac_conventional_system"), "%s",
                 e.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OnRobotIsaacConventionalSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> out;
  for (auto &[resource, interfaces] : states_)
    for (auto &[name, value] : interfaces)
      out.emplace_back(resource, name, &value);
  return out;
}
std::vector<hardware_interface::CommandInterface::SharedPtr>
OnRobotIsaacConventionalSystem::on_export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> out;
  for (auto &[name, value] : commands_) {
    double *pointer = &value;
    if (name == "position")
      pointer = &command_;
    else if (name == "effort")
      pointer = &effort_;
    else if (name == "conventional_command_sequence")
      pointer = &conventional_;
    else if (name == "stop_command_sequence")
      pointer = &stop_command_;
    else if (name == "conventional_speed_percent")
      pointer = &speed_;
    else if (name == "fault_recovery_command_sequence")
      pointer = &recovery_command_;
    out.emplace_back(task_name_, name, pointer);
  }
  return stop_gate_.export_interfaces(std::move(out));
}

Return
OnRobotIsaacConventionalSystem::on_configure(const rclcpp_lifecycle::State &) {
  try {
    const auto node = get_node();
    if (!node)
      return Return::ERROR;
    const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    publisher_ = node->create_publisher<Command>(command_topic_, qos);
    subscription_ = node->create_subscription<State>(
        state_topic_, qos, [this](const State &s) { receive(s); });
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_isaac_conventional_system"), "%s",
                 e.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}
Return
OnRobotIsaacConventionalSystem::on_activate(const rclcpp_lifecycle::State &) {
  try {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    client_ = activationId();
  } catch (...) {
    return Return::ERROR;
  }
  {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    inbox_.clear();
    invalid_inbox_sample_.reset();
    simulation_.clear();
    bound_ = false;
  }
  retireMotion();
  if (recovery_.values[rp::Active])
    recovery_.finish(rp::Result::Aborted, rp::Code::Cancelled);
  recovery_command_ = conventional_ = stop_command_ = nan();
  claimed_realtime_ = false;
  claimed_ = sample_valid_ = standstill_ = standing_ = false;
  task_feedback_ready_ = false;
  stop_handshake_ = stop_required_ = controller_stop_ = false;
  pending_.reset();
  peer_ = State{};
  source_sequence_ = 0;
  source_stamp_ = -1;
  applied_ = stopped_ = 0;
  active_ = true;
  expose(Clock::now());
  return Return::SUCCESS;
}
Return
OnRobotIsaacConventionalSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  if (!active_)
    return local_fault_ ? Return::FAILURE : Return::SUCCESS;
  claimed_ = false;
  stop();
  const auto deadline = Clock::now() + operation_timeout;
  bool confirmed = false;
  while (Clock::now() < deadline) {
    auto now = Clock::now();
    consume(now);
    now = Clock::now();
    transmit(now);
    if (bound_ && fresh(now) && standstill_ && !stop_required_ && !pending_) {
      confirmed = true;
      break;
    }
    std::this_thread::sleep_for(retry_period);
  }
  if (!confirmed)
    fault(rp::Code::Timeout);
  active_ = false;
  expose(Clock::now());
  return confirmed ? Return::SUCCESS : Return::FAILURE;
}
OnRobotIsaacConventionalSystem::~OnRobotIsaacConventionalSystem() {
  // Destruction cannot establish peer standstill. The simulator lease remains
  // required.
  try {
    if (active_ && bound_ && publisher_) {
      stop();
      sent_ = {};
      transmit(Clock::now());
    }
  } catch (...) {
  }
}

bool OnRobotIsaacConventionalSystem::touchesMotion(
    const std::vector<std::string> &names) const {
  for (const auto &name : names)
    if (name.rfind(task_name_ + "/", 0) == 0 &&
        name != task_name_ + "/fault_recovery_command_sequence")
      return true;
  return false;
}
bool OnRobotIsaacConventionalSystem::realtimeClaim(const std::vector<std::string> &names) const {
  if (!rg2ft_) return false;
  for (const auto *name : {"position", "effort", "realtime_mode", "realtime_task_position",
       "realtime_mechanism_angular_velocity", "realtime_force", "realtime_command_sequence"})
    if (std::count(names.begin(), names.end(), task_name_ + "/" + name) != 1) return false;
  for (const auto &name : names)
    if (name.rfind(task_name_ + "/conventional_", 0) == 0 || name == task_name_ + "/stop_command_sequence") return false;
  return true;
}
bool OnRobotIsaacConventionalSystem::fullClaim(
    const std::vector<std::string> &names) const {
  for (const auto &name : names)
    if (name.rfind(task_name_ + "/realtime_", 0) == 0)
      return false;
  for (const auto *name :
       {"position", "effort", "conventional_command_sequence",
        "stop_command_sequence", "conventional_speed_percent"})
    if (!((rg_geometry_ || rg2ft_) && std::string(name) == "conventional_speed_percent") &&
        std::count(names.begin(), names.end(), task_name_ + "/" + name) != 1)
      return false;
  return true;
}
Result OnRobotIsaacConventionalSystem::prepare_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &) {
  return touchesMotion(start) && !fullClaim(start) && !realtimeClaim(start) ? Result::ERROR : Result::OK;
}
Result OnRobotIsaacConventionalSystem::perform_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &end) {
  if (touchesMotion(end)) {
    claimed_ = false;
    stop();
  }
  if (touchesMotion(start)) {
    if (!fullClaim(start) && !realtimeClaim(start)) {
      claimed_ = false;
      stop();
      expose(Clock::now());
      return Result::ERROR;
    }
    retireMotion();
    // Controller events are scoped to a claim and may restart at one after
    // unload/reload. The wire sequence remains monotonic for this ROS client.
    seen_request_ = seen_stop_ = stopped_ = seen_realtime_ = applied_ = 0;
    // Keep an in-flight wire Stop, but its caller no longer owns the claim.
    controller_stop_ = false;
    claimed_realtime_ = realtimeClaim(start);
    claimed_ = true;
    // Retain valid measured position for the departing controller's Stop/hold.
    // The new claim still waits for stop_handshake_ before sending motion.
    stop(); // Establish measured Stop at startup as well as after switching.
  }
  expose(Clock::now());
  return Result::OK;
}

bool OnRobotIsaacConventionalSystem::validate(const State &s) const {
  if (s.protocol_version != (rg2ft_ ? 2U : 1U) || s.model != model_ ||
      s.configuration != configuration_ || s.simulation_id.empty() ||
      s.simulation_id.size() > 128 || s.client_id.size() > 128 ||
      s.header.stamp.sec < 0 || s.header.stamp.nanosec >= 1000000000 ||
      !s.sample_sequence || s.sample_sequence > rp::maximum_sequence ||
      s.command_sequence > rp::maximum_sequence ||
      s.applied_request > rp::maximum_sequence ||
      s.rejected_request > rp::maximum_sequence ||
      s.stop_ack > rp::maximum_sequence ||
      s.recovery_request > rp::maximum_sequence || s.motion > State::FAULT || s.active_mode > (rg2ft_ ? 3 : 1) ||
      s.recovery_result > static_cast<unsigned>(rp::Result::Aborted) ||
      (s.recovery_reason > static_cast<unsigned>(rp::Code::Cancelled) &&
       s.recovery_reason != 255))
    return false;
  if (!std::isfinite(s.force_n) || s.force_n < 0)
    return false;
  // Small native solver limit residuals are measurements, not command limits.
  // Match the bridge's 0.001 rad allowance (under 0.11 mm in native width).
  const double joint_tolerance = rg2ft_ ? .001 : 1e-6;
  for (size_t i = 0; i < 2; ++i)
    if (!std::isfinite(s.finger_positions[i]) ||
        !std::isfinite(s.finger_velocities[i]) ||
        s.finger_positions[i] < minimum_joint_ - joint_tolerance || s.finger_positions[i] > maximum_stroke_ + joint_tolerance)
      return false;
  const double aperture = rg2ft_ ? rg2ftNativeWidth(s.finger_positions[0]) : rg_geometry_ ? rg_geometry_->fingerAngleToWidth(s.finger_positions[0])
                                       : minimum_aperture_ + 2 * (s.finger_positions[0] - minimum_joint_);
  const double velocity = (rg2ft_ ? rg2ftNativeJacobian(s.finger_positions[0]) : (rg_geometry_ ? rg_geometry_->apertureJacobian(s.finger_positions[0]) : 2.)) * s.finger_velocities[0];
  if (std::abs(s.position - aperture) > 1e-8 || std::abs(s.velocity - velocity) > 1e-8)
    return false;
  const bool configured = configuration_ == "standard_inward" ||
      configuration_ == "aluminum_outward" || configuration_ == "aluminum_inward";
  const double limit_tolerance = configuration_ == "x_rg" ? 0. : (configured ? 1e-12 : tolerance);
  return s.valid && std::isfinite(s.position) && std::isfinite(s.velocity) &&
         std::isfinite(s.minimum_position) &&
         std::isfinite(s.maximum_position) &&
         std::abs(s.minimum_position - minimum_aperture_) <= limit_tolerance &&
         std::abs(s.maximum_position - maximum_aperture_) <= limit_tolerance &&
         s.minimum_position < s.maximum_position &&
         s.position >= (rg2ft_ ? rg2ftNativeWidth(maximum_stroke_+joint_tolerance) : minimum_aperture_) - tolerance &&
         s.position <= (rg2ft_ ? rg2ftNativeWidth(minimum_joint_-joint_tolerance) : maximum_aperture_) + tolerance;
}
void OnRobotIsaacConventionalSystem::receive(const State &s) {
  Incoming incoming{s, Clock::now(), validate(s)};
  std::lock_guard<std::mutex> lock(inbox_mutex_);
  // Discard irrelevant traffic before it can evict current measurements. Keep
  // valid unbound announcements so a simulator restart can still be discovered.
  if ((!s.client_id.empty() &&
       (s.client_id != client_ || s.simulation_id != simulation_)) ||
      (bound_ && s.client_id.empty() && s.simulation_id == simulation_) ||
      retired_epochs_.count(s.simulation_id))
    return;
  if (!incoming.valid &&
      (s.client_id.empty() || simulation_.empty() ||
       s.simulation_id != simulation_))
    return;
  // Identity and binding writes share this lock. Only the selected peer can
  // latch the extra slot; unrelated or retired publishers cannot displace it.
  // consume() still decides eligibility and performs the fault/Stop transition.
  if (!incoming.valid && !client_.empty() && s.client_id == client_ &&
      !simulation_.empty() && s.simulation_id == simulation_ && !invalid_inbox_sample_)
    invalid_inbox_sample_ = incoming;
  if (inbox_.size() == 10)
    inbox_.pop_front();
  inbox_.push_back(std::move(incoming));
}
bool OnRobotIsaacConventionalSystem::fresh(Time now) const {
  return active_ && bound_ && sample_valid_ && now >= received_ &&
         now - received_ <= timeout;
}
bool OnRobotIsaacConventionalSystem::ready(Time now) const {
  return fresh(now) && peer_.ready && !peer_.faulted && !local_fault_ &&
         peer_.motion != State::FAULT && !recovery_.values[rp::Active];
}
void OnRobotIsaacConventionalSystem::retireMotion(uint64_t preserve_realtime_after) {
  deferred_realtime_stop_.clear();
  uint64_t token = 0;
  if (decodeCommandSequence(conventional_, token)) {
    seen_request_ = std::max(seen_request_, token);
    conventional_ = -static_cast<double>(token);
  }
  if (rg2ft_) {
    uint64_t rt = 0;
    decodeCommandSequence(commands_["realtime_command_sequence"], rt);
    if (!preserve_realtime_after || rt <= preserve_realtime_after) {
      seen_realtime_ = std::max(seen_realtime_, rt);
      commands_["realtime_command_sequence"] = nan();
      commands_["realtime_mode"] = -1.;
    }
  }
  command_ = nan();
  effort_ = default_effort_;
}
void OnRobotIsaacConventionalSystem::operation(uint8_t op, uint64_t request,
                                               double position) {
  if (wire_sequence_ >= rp::maximum_sequence) {
    local_fault_ = true;
    fault_code_ = rp::Code::Protocol;
    retireMotion();
    recovery_.finish(rp::Result::Failed, rp::Code::Protocol);
    stop_required_ = true;
    pending_.reset();
    return;
  }
  Command c;
  c.protocol_version = rg2ft_ ? 2 : 1;
  c.model = model_;
  c.configuration = configuration_;
  c.simulation_id = simulation_;
  c.client_id = client_;
  c.sequence = ++wire_sequence_;
  c.operation = op;
  c.request_sequence = request;
  c.position = position;
  c.force_n = std::isfinite(effort_) && effort_ > 0 ? effort_ : default_effort_;
  c.speed_m_s = (rg_geometry_ || rg2ft_) ? 0. : .08;
  if (op == Command::REALTIME_POSITION || op == Command::REALTIME_VELOCITY) {
    c.force_n = commands_.at("realtime_force");
    c.mechanism_angular_velocity = commands_.at("realtime_mechanism_angular_velocity");
  }
  if (op == Command::MOVE && !rg_geometry_ && !rg2ft_) {
    const auto speed = onrobot::conventionalVelocityMmS(
        model_ == "2fg14" ? onrobot::Model::TwoFG14 : onrobot::Model::TwoFG7,
        onrobot::ConventionalVelocityCalibration::B,
        position < aperture_ ? onrobot::ConventionalVelocityDirection::Closing
                             : onrobot::ConventionalVelocityDirection::Opening,
        c.force_n, maximum_force_, speed_);
    if (!speed)
      throw std::invalid_argument("Invalid simulated speed profile context");
    c.speed_m_s = *speed / 1000.;
  }
  c.state_sequence = source_sequence_;
  if (op == Command::STOP)
    standing_ = standstill_ = false;
  pending_ = c;
  pending_sample_ = source_sequence_;
  pending_since_ = Clock::now();
}
void OnRobotIsaacConventionalSystem::stop(uint64_t request, bool preserve_newer_realtime) {
  retireMotion(preserve_newer_realtime ? request : 0);
  stop_handshake_ = false;
  stop_required_ = true;
  if (recovery_.values[rp::Active])
    recovery_.finish(rp::Result::Aborted, rp::Code::Cancelled);
  if (request)
    seen_stop_ = request; // BIND completion must preserve either controller's Stop.
  if (!bound_)
    return;
  // Only retry the same caller's Stop. A different claim may reuse its number.
  if (pending_ && pending_->operation == Command::STOP &&
      (request == 0 || (controller_stop_ && request == pending_->request_sequence)))
    return;
  controller_stop_ = request != 0;
  // Internal Stop has no controller caller. It still needs a positive peer ID;
  // command_sequence distinguishes it from any earlier Stop using that ID.
  operation(Command::STOP,
            request ? request : std::max(uint64_t{1}, seen_stop_));
}
void OnRobotIsaacConventionalSystem::fault(rp::Code code, const char *detail) {
  if (!local_fault_) {
    ++failures_;
    fault_code_ = code;
    const char *reason = "invalid simulation state";
    switch (code) {
    case rp::Code::Timeout:
      reason = "simulation feedback or command acknowledgement timed out";
      break;
    case rp::Code::NotConnected:
      reason = "simulation session changed";
      break;
    case rp::Code::Protocol:
      reason = "simulation feedback did not match the expected protocol or "
               "configuration";
      break;
    case rp::Code::DeviceFault:
      reason = "simulation controller reported a fault";
      break;
    case rp::Code::InvalidArgument:
      reason = "invalid command value or sequence";
      break;
    case rp::Code::Transport:
      reason = "simulation command could not be published";
      break;
    default:
      break;
    }
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_isaac_conventional_system"),
                 "%s: %s. Restore feedback and request recovery.",
                 model_.c_str(), detail ? detail : reason);
  }
  local_fault_ = true;
  applied_ = 0;
  if (recovery_.values[rp::Active])
    recovery_.finish(rp::Result::Failed, code);
  // Do not repeatedly replace an acknowledged Stop merely because the fault is
  // latched.
  if (!stop_required_)
    stop();
  else
    retireMotion();
}

void OnRobotIsaacConventionalSystem::consume(Time now) {
  std::deque<Incoming> samples;
  {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    samples.swap(inbox_);
    if (invalid_inbox_sample_) {
      // Process after any bind acknowledgement in this batch. A generation
      // change still filters the saved packet through the usual owner checks.
      samples.push_back(std::move(*invalid_inbox_sample_));
      invalid_inbox_sample_.reset();
    }
  }
  // The executor can receive a sample after the caller captured its cycle
  // time. Check freshness after taking the inbox, otherwise a new sample can
  // appear to come from the future and incorrectly latch a timeout.
  now = Clock::now();
  for (const auto &incoming : samples) {
    const auto &s = incoming.state;
    // A competing or retired owner cannot supply evidence for this activation.
    if ((!s.client_id.empty() && s.client_id != client_) ||
        retired_epochs_.count(s.simulation_id))
      continue;
    if (!incoming.valid) {
      if (bound_ && s.simulation_id == simulation_ && s.client_id == client_) {
        sample_valid_ = false;
        standing_ = standstill_ = false;
        fault(rp::Code::Protocol);
      }
      continue;
    }
    if (simulation_ != s.simulation_id) {
      if (!s.client_id.empty())
        continue;
      const bool restart = bound_ || ever_bound_;
      if (!simulation_.empty()) {
        if (retired_epochs_.size() >= 128) {
          sample_valid_ = false;
          fault(rp::Code::Protocol);
          continue; // Restart this backend after exhausting its bounded epoch
                    // history.
        }
      }
      if (restart)
        fault(rp::Code::NotConnected);
      ++reconnects_;
      {
        std::lock_guard<std::mutex> lock(inbox_mutex_);
        if (!simulation_.empty())
          retired_epochs_.insert(simulation_);
        simulation_ = s.simulation_id;
        bound_ = false;
        // The generation transition already faults the old session. Its
        // queued invalid packet must not occupy the new generation's slot.
        invalid_inbox_sample_.reset();
      }
      sample_valid_ = standing_ = standstill_ = stop_handshake_ = false;
      task_feedback_ready_ = false;
      pending_.reset();
      source_sequence_ = 0;
      source_stamp_ = -1;
      applied_ = stopped_ = 0;
      retireMotion();
    }
    if (bound_ && s.client_id != client_)
      continue;
    if (s.sample_sequence <= source_sequence_)
      continue;
    if (stamp(s) <= source_stamp_) {
      if (bound_) {
        sample_valid_ = false;
        fault(rp::Code::Protocol);
      }
      continue;
    }
    source_sequence_ = s.sample_sequence;
    source_stamp_ = stamp(s);
    peer_ = s;
    received_ = incoming.receipt;
    sample_valid_ = true;
    if (public_sequence_ >= rp::maximum_sequence) {
      sample_valid_ = false;
      fault(rp::Code::Protocol);
      continue;
    }
    ++public_sequence_;
    q_ = s.finger_positions[0];
    qdot_ = s.finger_velocities[0];
    aperture_ = s.position;
    velocity_ = s.velocity;
    const double joint_stop = (rg_geometry_ || rg2ft_) ? .01 : .001;
    if (std::abs(qdot_) <= joint_stop && std::abs(s.finger_velocities[1]) <= joint_stop &&
        std::abs(s.velocity) <= .002 && (!(rg_geometry_ || rg2ft_) || s.recovery_ready) &&
        s.motion != State::MOVING && s.motion != State::STOPPING) {
      if (!standing_) {
        standing_since_ = received_;
        standing_ = true;
      }
      standstill_ =
          received_ - standing_since_ >= std::chrono::milliseconds(100);
    } else {
      standing_ = standstill_ = false;
    }
    if (!bound_) {
      if (pending_ && pending_->operation == Command::BIND &&
          s.client_id == client_ && s.command_sequence == pending_->sequence &&
          s.sample_sequence > pending_sample_) {
        // The peer has bound, but a delayed reply cannot revive a queued target.
        if (now - pending_since_ > operation_timeout)
          retireMotion();
        {
          std::lock_guard<std::mutex> lock(inbox_mutex_);
          bound_ = true;
        }
        ever_bound_ = true;
        pending_.reset();
        if (stop_required_) {
          controller_stop_ = seen_stop_ != 0;
          operation(Command::STOP, std::max(uint64_t{1}, seen_stop_));
        }
      } else if (claimed_ && s.client_id.empty() && standstill_ && !pending_ &&
                 now - received_ <= timeout) {
        operation(Command::BIND);
      }
    }
    if (!bound_)
      continue;
    if ((s.faulted || s.motion == State::FAULT) && !local_fault_)
      fault(rp::Code::DeviceFault);
    if (pending_ && s.command_sequence == pending_->sequence &&
        s.sample_sequence > pending_sample_) {
      const auto op = pending_->operation;
      const auto request = pending_->request_sequence;
      if (op == Command::MOVE || op == Command::REALTIME_POSITION || op == Command::REALTIME_VELOCITY) {
        if (s.rejected_request == request) {
          conventional_ = -static_cast<double>(request);
          pending_.reset();
          if (op != Command::MOVE)
            fault(rp::Code::InvalidArgument, s.reason.empty()
                ? "simulation controller rejected the motion command"
                : s.reason.c_str());
        } else if (s.applied_request == request) {
          applied_ = request;
          conventional_ = nan();
          pending_.reset();
        }
      } else if (op == Command::STOP && s.stop_ack == request && standstill_) {
        if (controller_stop_) {
          stopped_ = request;
          if (claimed_realtime_) applied_ = request;
        }
        pending_.reset();
        stop_required_ = false;
        stop_handshake_ = task_feedback_ready_ = true;
      } else if (op == Command::RECOVER && s.recovery_request == request &&
                 s.recovery_result != static_cast<unsigned>(rp::Result::None)) {
        if (s.recovery_result == static_cast<unsigned>(rp::Result::Succeeded)) {
          if (fresh(now) && standstill_ && s.ready && !s.faulted &&
              s.motion != State::FAULT) {
            recovery_.finish(rp::Result::Succeeded);
            local_fault_ = false;
            fault_code_ = rp::Code::None;
            pending_.reset();
            // Recovery was admitted only after acknowledged Stop, and its
            // completion above proves fresh standstill. A new Move is allowed;
            // the retired pre-fault target must still never be replayed.
            stop_handshake_ = true;
            retireMotion();
          }
        } else {
          recovery_.finish(static_cast<rp::Result>(s.recovery_result),
                           static_cast<rp::Code>(s.recovery_reason));
          pending_.reset();
          fault(rp::Code::DeviceFault);
        }
      }
    }
  }
  if (bound_ && !fresh(now)) {
    sample_valid_ = false;
    standing_ = standstill_ = false;
    fault(rp::Code::Timeout);
  }
  if (pending_ && now - pending_since_ > operation_timeout &&
      pending_->operation != Command::STOP) {
    if (pending_->operation == Command::BIND && !ever_bound_) {
      // Initial discovery may retry without a latched fault, but commands
      // queued during the expired attempt must not execute after it succeeds.
      retireMotion();
      pending_.reset();
    } else {
      pending_.reset();
      fault(rp::Code::Timeout);
    }
  }
}
void OnRobotIsaacConventionalSystem::transmit(Time now) {
  if (!active_ || !publisher_ || simulation_.empty() ||
      now - sent_ < retry_period)
    return;
  // If ordering is exhausted, stop renewing the lease. An old MOVE must never
  // be retransmitted as the fallback for an operation that cannot be numbered.
  if (wire_sequence_ >= rp::maximum_sequence && stop_required_ && !pending_)
    return;
  if (!pending_ && !bound_)
    return;
  if (heartbeat_ >= rp::maximum_sequence) {
    fault(rp::Code::Protocol);
    return;
  }
  Command c;
  if (pending_)
    c = *pending_;
  else {
    c.protocol_version = rg2ft_ ? 2 : 1;
    c.model = model_;
    c.configuration = configuration_;
    c.simulation_id = simulation_;
    c.client_id = client_;
    c.sequence = wire_sequence_;
    c.operation = Command::HEARTBEAT;
  }
  c.heartbeat = ++heartbeat_;
  c.state_sequence = source_sequence_;
  sent_ = now;
  try {
    publisher_->publish(c);
  } catch (const std::exception &) {
    fault(rp::Code::Transport);
  }
}
void OnRobotIsaacConventionalSystem::recover(Time now) {
  if (std::isnan(recovery_command_))
    return;
  const double input = recovery_command_;
  recovery_command_ = nan();
  if (!rp::validSequence(input, false)) {
    fault(rp::Code::InvalidArgument);
    return;
  }
  const auto request = static_cast<uint64_t>(input);
  if (request <= seen_recovery_)
    return;
  seen_recovery_ = request;
  recovery_ack_ = input;
  if (!local_fault_ || !fresh(now) || !peer_.recovery_ready || !standstill_ ||
      stop_required_ || pending_ || recovery_.values[rp::Active]) {
    recovery_admission_ = 2;
    // A rejected request must not overwrite an already active operation.
    if (!recovery_.values[rp::Active]) {
      recovery_.accept(request);
      recovery_.finish(rp::Result::Failed,
                       !fresh(now) ? rp::Code::NotConnected : rp::Code::Busy);
    }
    return;
  }
  recovery_admission_ = 1;
  recovery_.accept(request);
  retireMotion();
  operation(Command::RECOVER, request);
}
Result OnRobotIsaacConventionalSystem::read(const rclcpp::Time &,
                                            const rclcpp::Duration &) {
  try {
    if (active_)
      consume(Clock::now());
  } catch (const std::exception &) {
    sample_valid_ = false;
    fault(rp::Code::Protocol);
  }
  expose(Clock::now());
  return Result::OK;
}
Result OnRobotIsaacConventionalSystem::write(const rclcpp::Time &,
                                             const rclcpp::Duration &) {
  auto now = Clock::now();
  if (!active_)
    return Result::OK;
  try {
    consume(now);
    now = Clock::now();
    // Keep executor Stop handoff independent of state processing and DDS
    // publication.
    auto guard = stop_gate_.try_lock();
    if (!guard.owns_lock()) {
      if (claimed_ && claimed_realtime_) {
        auto &sequence = commands_.at("realtime_command_sequence");
        if (sequence > static_cast<double>(seen_realtime_)) {
          deferred_realtime_stop_.retain(commands_.at("realtime_mode"), sequence,
                                         seen_realtime_);
        }
      }
      return Result::OK;
    }
    // Only the conventional controller owns this handle. Retire its latched
    // request under the Stop gate before servicing the realtime controller.
    if (claimed_ && claimed_realtime_)
      stop_command_ = nan();
    uint64_t token = 0;
    if (!std::isnan(stop_command_)) {
      if (!decodeCommandSequence(stop_command_, token))
        fault(rp::Code::InvalidArgument);
      else if (token != seen_stop_)
        stop(token);
      else if (!stop_required_ && stopped_ == token) {
        // A newly loaded conventional controller can start at one again.
        seen_stop_ = 0;
        stop_command_ = nan();
      }
    } else {
      recover(now);
      if (!claimed_realtime_ && !std::isnan(conventional_) && conventional_ >= 0) {
        if (!decodeCommandSequence(conventional_, token))
          fault(rp::Code::InvalidArgument);
        else if (token != seen_request_) {
          seen_request_ = token;
          const bool internal =
              commands_.count("conventional_grip_direction") &&
              commands_.at("conventional_grip_direction") != 0;
          if (!claimed_ || !ready(now) || !stop_handshake_ || pending_ ||
              stop_required_ || internal || !std::isfinite(command_) ||
              command_ < minimum_aperture_ - 1e-12 ||
              command_ > maximum_aperture_ + 1e-12 ||
              !std::isfinite(effort_) || (effort_ < 0 || (effort_ != 0 && effort_ < minimum_force_)) ||
              effort_ > maximum_force_ || !std::isfinite(speed_) || speed_ < 1 ||
              speed_ > 100 || std::floor(speed_) != speed_) {
            conventional_ = -static_cast<double>(token);
          } else
            operation(Command::MOVE, token, std::clamp(command_, minimum_aperture_, maximum_aperture_));
        }
      }
      const auto deferred_stop = deferred_realtime_stop_.pending();
      if (claimed_ && claimed_realtime_ && deferred_stop > seen_realtime_) {
        seen_realtime_ = deferred_stop;
        // A later realtime command can stay staged until the correlated
        // peer Stop acknowledgement and standstill.
        stop(deferred_stop, true);
      } else if (claimed_ && claimed_realtime_ && !std::isnan(commands_["realtime_command_sequence"])) {
        const double sequence = commands_["realtime_command_sequence"];
        if (!decodeCommandSequence(sequence, token)) fault(rp::Code::InvalidArgument);
        else if (token > seen_realtime_) {
          const double mode = commands_["realtime_mode"];
          // ros2_control uses -1 for Stop; 255 belongs to the ROS command
          // message and is translated by OnRobotRealtimeController.
          if (mode == -1.) {
            seen_realtime_ = token;
            stop(token);
          } else if (ready(now) && stop_handshake_ && !stop_required_ && !pending_) {
            seen_realtime_ = token;
            const double pos = commands_["realtime_task_position"];
            const double force = commands_["realtime_force"];
            const double velocity = commands_["realtime_mechanism_angular_velocity"];
            if ((mode != 0. && mode != 1.) || !std::isfinite(pos) || !std::isfinite(force) ||
                !std::isfinite(velocity) || (mode == 0. && (pos < minimum_aperture_ ||
                pos > maximum_aperture_ || force < minimum_force_ || force > maximum_force_)) ||
                (mode == 1. && (std::abs(velocity) > 67.4 * std::acos(-1.) / 180. ||
                 (force != 0. && (force < 3. || force > 40.))))) {
              fault(rp::Code::InvalidArgument);
            } else {
              operation(mode == 0. ? Command::REALTIME_POSITION : Command::REALTIME_VELOCITY,
                        token, mode == 0. ? pos : 0.);
            }
          }
        }
      }
    }
  } catch (const std::exception &) {
    sample_valid_ = false;
    fault(rp::Code::Protocol);
  }
  transmit(now);
  expose(now);
  return Result::OK;
}
void OnRobotIsaacConventionalSystem::set(const std::string &resource,
                                         const std::string &name,
                                         double value) {
  auto r = states_.find(resource);
  if (r == states_.end())
    return;
  auto i = r->second.find(name);
  if (i != r->second.end())
    i->second = value;
}
void OnRobotIsaacConventionalSystem::expose(Time now) {
  const bool valid = fresh(now);
  const auto task = [&](const std::string &name, double v) {
    set(task_name_, name, v);
  };
  const bool busy = valid && (peer_.motion == State::MOVING ||
                              peer_.motion == State::STOPPING);
  const bool task_valid = valid && task_feedback_ready_ && !local_fault_;
  task("position", task_valid ? aperture_ : nan());
  task("velocity", task_valid ? velocity_ : nan());
  set(physical_name_, "position", q_);
  set(physical_name_, "velocity", valid ? qdot_ : nan());
  // Raw linear mechanism distance differs from physical single-jaw stroke.
  if (rg2ft_) {
    const double mechanism_angle = rg2ftMechanismAngle(rg2ftNativeWidth(q_));
    set(physical_name_, "measured_angular_position", valid ? mechanism_angle : nan());
    set(physical_name_, "measured_angular_velocity", valid
        ? rg2ftNativeJacobian(q_) * qdot_ / (.110 * std::cos(mechanism_angle)) : nan());
  } else if (rg_geometry_) {
    set(physical_name_, "measured_angular_position", valid ? q_ - rg_geometry_->cadZeroPhase() : nan());
    set(physical_name_, "measured_angular_velocity", valid ? qdot_ : nan());
  } else {
    set(physical_name_, "measured_position", valid ? .001 + 2 * q_ : nan());
    set(physical_name_, "measured_velocity", valid ? 2 * qdot_ : nan());
  }
  set(physical_name_, "position_valid", valid);
  set(physical_name_, "velocity_valid", valid);
  task("task_position_valid", task_valid);
  task("sample_sequence", static_cast<double>(public_sequence_));
  const double age =
      public_sequence_ ? std::chrono::duration<double>(now - received_).count()
                       : nan();
  task("sample_age", age);
  task("contact_span_source", 3); // Declarative standard contact geometry.
  task("minimum_task_aperture", minimum_aperture_);
  task("maximum_task_aperture", maximum_aperture_);
  // RG and RG2-FT expose the simulated contact magnitude. Only 2FG has signed
  // closing force feedback. Real RG command-force echoes are not measurements.
  const double measured_force = (rg_geometry_ || rg2ft_) ? peer_.force_n : -peer_.force_n;
  task("effort", valid ? measured_force : nan());
  task("force_valid", valid);
  task("grip_detected",
       valid && peer_.in_contact && peer_.motion == State::GRASPED);
  task("busy", busy);
  task("active_mode", valid ? peer_.active_mode : 0);
  task("firmware_qualification", rg2ft_ ? 1 : 0);
  task("realtime_force_control_available", 0);
  task("faulted", local_fault_);
  task("fault_code", static_cast<double>(fault_code_));
  task("connection_state",
       local_fault_ ? 6 : (valid ? (busy ? 4 : 3) : (active_ ? 2 : 1)));
  task("requested_command_sequence", claimed_realtime_ ? seen_realtime_ : seen_request_);
  task("successful_cycles", public_sequence_);
  task("applied_command_sequence", applied_);
  task("realtime_stop_ack_sequence", claimed_realtime_ ? stopped_ : 0);
  task("failed_cycles", failures_);
  task("reconnects", reconnects_);
  task("diagnostic_status_valid", (rg_geometry_ || rg2ft_) ? 0. : valid);
  task("diagnostic_sample_sequence", public_sequence_);
  task("diagnostic_age", age);
  // This is a valid simulated force/speed context. Supply power, firmware,
  // identity and electrical diagnostics stay unavailable, never invented.
  task("diagnostic_conventional_power_valid", (rg_geometry_ || rg2ft_) ? 0. : valid);
  task("diagnostic_maximum_force", maximum_force_);
  task("diagnostic_conventional_velocity_calibration",
       (rg_geometry_ || rg2ft_) ? nan() : static_cast<double>(onrobot::ConventionalVelocityCalibration::B));
  task("diagnostic_conventional_velocity_calibration_valid", (rg_geometry_ || rg2ft_) ? 0. : valid);
  task("diagnostic_conventional_default_force_n", default_effort_);
  task("diagnostic_measured_force", valid ? measured_force : nan());
  task("diagnostic_measured_force_valid", valid);
  task("fault_recovery_command_sequence_ack", recovery_ack_);
  task("fault_recovery_command_admission", recovery_admission_);
  recovery_.values[rp::Ready] =
      active_ && local_fault_ && valid && peer_.recovery_ready && standstill_ &&
      !pending_ && !stop_required_ && !recovery_.values[rp::Active];
  for (size_t i = 0; i < rp::Count; ++i)
    task(rp::names[i], recovery_.values[i]);
}
} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotIsaacConventionalSystem,
                       hardware_interface::SystemInterface)
