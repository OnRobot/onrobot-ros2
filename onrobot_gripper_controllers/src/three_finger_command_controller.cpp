#include "onrobot_gripper_controllers/three_finger_command_controller.hpp"
#include "retained_goal_action_server.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <pluginlib/class_list_macros.hpp>

namespace onrobot_gripper_controllers {
namespace tf = onrobot_gripper_msgs::three_finger;
using Return = controller_interface::CallbackReturn;
using Result = controller_interface::return_type;

Return ThreeFingerCommandController::on_init() {
  try {
    auto_declare<std::string>("task_resource", task_);
    auto_declare<std::string>("model", model_);
    auto_declare<double>("default_force_percent", default_force_);
    auto_declare<double>("goal_tolerance", tolerance_);
    auto_declare<double>("settling_time", settling_);
    auto_declare<double>("command_timeout", timeout_);
    auto_declare<double>("state_timeout", stale_);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}
controller_interface::InterfaceConfiguration
ThreeFingerCommandController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration out{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (auto name : {"position", "effort"})
    out.names.push_back(task_ + "/" + name);
  for (auto name : tf::command_names)
    out.names.push_back(task_ + "/" + name);
  return out;
}
controller_interface::InterfaceConfiguration
ThreeFingerCommandController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration out{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (auto name : common_names)
    out.names.push_back(task_ + "/" + name);
  for (auto name : tf::state_names)
    out.names.push_back(task_ + "/" + name);
  return out;
}
Return
ThreeFingerCommandController::on_configure(const rclcpp_lifecycle::State &) {
  auto node = get_node();
  task_ = node->get_parameter("task_resource").as_string();
  model_ = node->get_parameter("model").as_string();
  default_force_ = node->get_parameter("default_force_percent").as_double();
  tolerance_ = node->get_parameter("goal_tolerance").as_double();
  settling_ = node->get_parameter("settling_time").as_double();
  timeout_ = node->get_parameter("command_timeout").as_double();
  stale_ = node->get_parameter("state_timeout").as_double();
  if (task_.empty() || (model_ != "3fg15" && model_ != "3fg25") ||
      !std::isfinite(default_force_) || default_force_ < 1 ||
      default_force_ > 100 || !std::isfinite(tolerance_) || tolerance_ <= 0 ||
      !std::isfinite(settling_) || settling_ <= 0 || !std::isfinite(timeout_) ||
      timeout_ <= settling_ || !std::isfinite(stale_) || stale_ <= 0 ||
      stale_ > 2 || is_async()) {
    RCLCPP_ERROR(node->get_logger(),
                 "Invalid conventional 3FG controller parameters; synchronous "
                 "updates required");
    return Return::ERROR;
  }
  observed_.fill(std::numeric_limits<double>::quiet_NaN());
  publisher_ =
      node->create_publisher<State>("~/state", rclcpp::QoS(1).best_effort());
  server_ = detail::create_retained_goal_action_server<Action>(
      node, "~/command",
      [this](const rclcpp_action::GoalUUID &id,
             std::shared_ptr<const Action::Goal> request) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!acceptable(*request, Clock::now()))
          return rclcpp_action::GoalResponse::REJECT;
        reserved_ = true;
        reserved_id_ = id;
        reservation_stopped_ = false;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (goal != goal_)
          return rclcpp_action::CancelResponse::REJECT;
        queueStop(Action::Result::STOPPED, true);
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<Goal> goal) {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool admitted = reserved_ && reserved_id_ == goal->get_goal_id();
        if (admitted)
          reserved_ = false;
        if (!active_ || !admitted) {
          auto result = std::make_shared<Action::Result>();
          result->outcome = Action::Result::STOPPED;
          result->message =
              "Controller was deactivated before the command started";
          goal->abort(result);
          return;
        }
        goal_ = goal;
        pending_ = *goal->get_goal();
        if (reservation_stopped_)
          queueStop(Action::Result::STOPPED);
        else if (phase_ == Idle)
          phase_ = Pending;
        // A Stop arriving after admission but before this callback wins.
      });
  legacy_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/commands", 1,
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        Action::Goal request;
        request.command = Action::Goal::MOVE;
        request.grip_type = Action::Goal::EXTERNAL;
        request.force_percent = default_force_;
        if (msg->data.size() != 1)
          return;
        request.diameter = msg->data[0];
        if (!acceptable(request, Clock::now())) {
          RCLCPP_WARN(get_node()->get_logger(),
                      "3FG Move rejected: controller must be ready and target "
                      "within live limits");
          return;
        }
        pending_ = request;
        phase_ = Pending;
      });
  stop_service_ = node->create_service<std_srvs::srv::Trigger>(
      "~/stop",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        std::lock_guard<std::mutex> lock(mutex_);
        response->success = active_;
        response->message = active_ ? "Stop queued; see state for confirmation"
                                    : "Controller is inactive";
        if (active_)
          queueStop(Action::Result::STOPPED);
      });
  timer_ = node->create_wall_timer(std::chrono::milliseconds(20),
                                   [this] { notify(); });
  return Return::SUCCESS;
}
Return
ThreeFingerCommandController::on_activate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = interfaces_bound_ = false;
  const auto states = state_interface_configuration().names;
  const auto commands = command_interface_configuration().names;
  for (size_t i = 0; i < states.size(); ++i) {
    auto it =
        std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                     [&](const auto &s) { return s.get_name() == states[i]; });
    if (it == state_interfaces_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Missing required 3FG state interface: %s",
                   states[i].c_str());
      return Return::ERROR;
    }
    state_indices_[i] = std::distance(state_interfaces_.begin(), it);
    observed_[i] =
        it->get_optional().value_or(std::numeric_limits<double>::quiet_NaN());
  }
  for (size_t i = 0; i < commands.size(); ++i) {
    auto it = std::find_if(
        command_interfaces_.begin(), command_interfaces_.end(),
        [&](const auto &s) { return s.get_name() == commands[i]; });
    if (it == command_interfaces_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Missing required 3FG command interface: %s",
                   commands[i].c_str());
      return Return::ERROR;
    }
    command_indices_[i] = std::distance(command_interfaces_.begin(), it);
    if (i >= 2 + tf::Request) {
      const auto value = it->get_optional().value_or(0);
      if (tf::sequence(value))
        high_water_ = std::max(high_water_, static_cast<uint64_t>(value));
    }
  }
  for (auto index : {tf::Applied, tf::StopAck, tf::Rejected}) {
    const double value = observed_[common_count + index];
    if (tf::sequence(value))
      high_water_ = std::max(high_water_, static_cast<uint64_t>(value));
  }
  cancel_ = false;
  interfaces_bound_ = true;
  active_ = true;
  reserved_ = false;
  goal_.reset();
  last_update_ = last_sample_ = Clock::now();
  queueStop(Action::Result::STOPPED);
  return Return::SUCCESS;
}
Return
ThreeFingerCommandController::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = reserved_ = false;
  phase_ = Idle;
  if (interfaces_bound_ &&
      command_interfaces_.size() == command_indices_.size())
    (void)command_interfaces_[command_indices_[2 + tf::Stop]].set_value(
        static_cast<double>(++high_water_));
  interfaces_bound_ = false;
  if (goal_ && goal_->is_active()) {
    auto result = std::make_shared<Action::Result>();
    result->outcome = Action::Result::STOPPED;
    result->message = "Controller deactivated; hardware Stop requested";
    result->state = message(Clock::now());
    goal_->abort(result);
  }
  goal_.reset();
  return Return::SUCCESS;
}
Return
ThreeFingerCommandController::on_error(const rclcpp_lifecycle::State &state) {
  return on_deactivate(state);
}

bool ThreeFingerCommandController::fresh(Clock::time_point now) const {
  for (size_t i = 0; i < observed_.size(); ++i)
    if (i != common_count + tf::ForcePercent && !std::isfinite(observed_[i]))
      return false;
  for (auto field : {tf::BackendReady, tf::MoveObstructed, tf::GripSupported})
    if (observed_[common_count + field] != 0 && observed_[common_count + field] != 1)
      return false;
  if (!tf::sequence(observed_[common_count + tf::RecoveredStop]))
    return false;
  // Simulation may have no force setting. Its absence must not invalidate
  // otherwise complete position feedback or turn into a measured zero.
  const double force = observed_[common_count + tf::ForcePercent];
  if (!std::isnan(force) && (!std::isfinite(force) || force < 0 || force > 100))
    return false;
  const double age = observed_[SampleAge] +
                     std::chrono::duration<double>(now - last_update_).count();
  return observed_[PositionValid] == 1 && observed_[SampleAge] >= 0 &&
         age <= stale_ && tf::sequence(observed_[SampleSequence]) &&
         observed_[SampleSequence] > 0 &&
         std::chrono::duration<double>(now - last_sample_).count() <= stale_ &&
         observed_[MinimumExternal] <= observed_[MaximumExternal] &&
         observed_[common_count + tf::MinimumInternal] <=
             observed_[common_count + tf::MaximumInternal];
}
bool ThreeFingerCommandController::ready(Clock::time_point now) const {
  return active_ && phase_ == Idle && !reserved_ && !goal_ && fresh(now) &&
         observed_[common_count + tf::CalibrationValid] == 1 &&
         observed_[common_count + tf::BackendReady] == 1 &&
         observed_[DeviceBusy] == 0;
}
bool ThreeFingerCommandController::acceptable(const Action::Goal &g,
                                              Clock::time_point now) const {
  if (!ready(now) || !std::isfinite(g.diameter) ||
      !std::isfinite(g.force_percent) || g.force_percent < 1 ||
      g.force_percent > 100 || g.command > Action::Goal::GRIP ||
      g.grip_type > Action::Goal::INTERNAL ||
      (g.command == Action::Goal::GRIP &&
       observed_[common_count + tf::GripSupported] != 1))
    return false;
  const double low = g.grip_type == Action::Goal::INTERNAL
                         ? observed_[common_count + tf::MinimumInternal]
                         : observed_[MinimumExternal];
  const double high = g.grip_type == Action::Goal::INTERNAL
                          ? observed_[common_count + tf::MaximumInternal]
                          : observed_[MaximumExternal];
  return g.diameter >= low && g.diameter <= high;
}
void ThreeFingerCommandController::queueStop(uint8_t outcome, bool cancel) {
  if (reserved_)
    reservation_stopped_ = true;
  if (phase_ != Stopping) {
    stop_issued_ = false;
    stop_confirmed_ = false;
    stable_since_ = {};
    stop_started_ = Clock::now();
  }
  phase_ = Stopping;
  outcome_ = outcome;
  cancel_ = cancel_ || cancel;
}
Result ThreeFingerCommandController::update(const rclcpp::Time &time,
                                            const rclcpp::Duration &) {
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock() || !active_)
    return Result::OK;
  const auto now = Clock::now();
  stamp_ = time;
  const double previous_sample = observed_[SampleSequence];
  for (size_t i = 0; i < observed_.size(); ++i)
    observed_[i] = state_interfaces_[state_indices_[i]].get_optional().value_or(
        std::numeric_limits<double>::quiet_NaN());
  if (observed_[SampleSequence] > previous_sample)
    last_sample_ = now;
  last_update_ = now;
  auto write = [&](size_t index, double value) {
    return command_interfaces_[command_indices_[index]].set_value(value);
  };
  auto extra = [&](tf::State i) { return observed_[common_count + i]; };
  if (phase_ == Pending) {
    // Admission is checked again here because feedback can fail after
    // acceptance.
    if (!fresh(now) || extra(tf::CalibrationValid) != 1 ||
        extra(tf::BackendReady) != 1 ||
        (pending_.command == Action::Goal::GRIP && extra(tf::GripSupported) != 1))
      queueStop(Action::Result::FAULT);
    else {
      request_ = ++high_water_;
      issue_sample_ = static_cast<uint64_t>(observed_[SampleSequence]);
      const bool written =
          write(0, pending_.diameter) && write(1, pending_.force_percent) &&
          write(2 + tf::GripType, pending_.grip_type) &&
          write(2 + tf::Operation, pending_.command) &&
          write(2 + tf::Request, static_cast<double>(request_));
      if (!written)
        queueStop(Action::Result::FAULT);
      else {
        start_ = now;
        stable_since_ = target_since_ = {};
        cancel_ = false;
        phase_ = Moving;
      }
    }
  }
  if (phase_ == Moving) {
    if (!fresh(now) || extra(tf::CalibrationValid) != 1 ||
        extra(tf::BackendReady) != 1 ||
        extra(tf::Rejected) == static_cast<double>(request_))
      queueStop(Action::Result::FAULT);
    else if (std::chrono::duration<double>(now - start_).count() > timeout_)
      queueStop(Action::Result::TIMEOUT);
    else if (extra(tf::Applied) == static_cast<double>(request_) &&
             observed_[SampleSequence] > static_cast<double>(issue_sample_)) {
      if (extra(tf::MoveObstructed) == 1)
        queueStop(Action::Result::OBSTRUCTED);
      else if (extra(tf::GripLost) == 1)
        queueStop(Action::Result::GRIP_LOST);
      else if (observed_[DeviceBusy] == 0 &&
               std::abs(observed_[Velocity]) <= .0015) {
        if (stable_since_ == Clock::time_point{})
          stable_since_ = now;
        const double diameter = pending_.grip_type == Action::Goal::INTERNAL
                                    ? extra(tf::InternalDiameter)
                                    : observed_[ExternalDiameter];
        if (std::abs(diameter - pending_.diameter) <= tolerance_) {
          if (target_since_ == Clock::time_point{})
            target_since_ = now;
        } else
          target_since_ = {};
        if (std::chrono::duration<double>(now - stable_since_).count() >=
            settling_) {
          if (pending_.command == Action::Goal::GRIP &&
              extra(tf::ForceGripDetected) == 1) {
            outcome_ = Action::Result::GRIPPED;
            phase_ = Complete;
          } else if (observed_[GripDetected] == 1)
            queueStop(Action::Result::OBSTRUCTED);
          else if (target_since_ != Clock::time_point{} &&
                   std::chrono::duration<double>(now - target_since_).count() >=
                       settling_) {
            outcome_ = Action::Result::TARGET_REACHED;
            phase_ = Complete;
          }
        }
      } else
        stable_since_ = target_since_ = {};
    } else
      stable_since_ = target_since_ = {};
  }
  if (phase_ == Stopping) {
    if (!stop_issued_) {
      stop_request_ = ++high_water_;
      stop_issued_ = write(2 + tf::Stop, static_cast<double>(stop_request_));
      issue_sample_ = tf::sequence(observed_[SampleSequence])
                          ? static_cast<uint64_t>(observed_[SampleSequence])
                          : 0;
    }
    if (stop_issued_ && fresh(now) &&
        extra(tf::StopAck) == static_cast<double>(stop_request_) &&
        observed_[SampleSequence] > static_cast<double>(issue_sample_) &&
        observed_[DeviceBusy] == 0 && std::abs(observed_[Velocity]) <= .0015) {
      if (stable_since_ == Clock::time_point{})
        stable_since_ = now;
      if (std::chrono::duration<double>(now - stable_since_).count() >=
          settling_) {
        stop_confirmed_ = true;
        phase_ = Complete;
      }
    } else
      stable_since_ = {};
    if (phase_ == Stopping &&
        std::chrono::duration<double>(now - stop_started_).count() > 2) {
      outcome_ = Action::Result::FAULT;
      phase_ = Complete;
      // Keep admission disabled until explicit Stop or backend recovery
      // confirms this Stop request, or the controller restarts.
      stop_confirmed_ = false;
      stable_since_ = {};
    }
  }
  // A recovery acknowledgement identifies the exact Stop it completed. Mere
  // feedback restoration, a healthy backend or an old recovery cannot unlock
  // admission. Finish the failed action before restoring readiness.
  if (phase_ == Complete && outcome_ == Action::Result::FAULT &&
      !stop_confirmed_ && !goal_ && !reserved_) {
    if (stop_issued_ && fresh(now) && extra(tf::BackendReady) == 1 &&
        extra(tf::CalibrationValid) == 1 &&
        extra(tf::RecoveredStop) == static_cast<double>(stop_request_) &&
        extra(tf::StopAck) == static_cast<double>(stop_request_) &&
        observed_[SampleSequence] > static_cast<double>(issue_sample_) &&
        observed_[DeviceBusy] == 0 && std::abs(observed_[Velocity]) <= .0015) {
      if (stable_since_ == Clock::time_point{})
        stable_since_ = now;
      if (std::chrono::duration<double>(now - stable_since_).count() >= settling_)
        stop_confirmed_ = true;
    } else
      stable_since_ = {};
  }
  return Result::OK;
}
ThreeFingerCommandController::State
ThreeFingerCommandController::message(Clock::time_point now) const {
  State s;
  s.header.stamp = stamp_;
  s.model = model_;
  s.task_resource = task_;
  s.sample_sequence = tf::sequence(observed_[SampleSequence])
                          ? static_cast<uint64_t>(observed_[SampleSequence])
                          : 0;
  s.sample_age = observed_[SampleAge] +
                 std::chrono::duration<double>(now - last_update_).count();
  s.valid = fresh(now);
  s.external_diameter = observed_[ExternalDiameter];
  s.velocity = observed_[Velocity];
  s.minimum_external_diameter = observed_[MinimumExternal];
  s.maximum_external_diameter = observed_[MaximumExternal];
  s.internal_diameter = observed_[common_count + tf::InternalDiameter];
  s.minimum_internal_diameter = observed_[common_count + tf::MinimumInternal];
  s.maximum_internal_diameter = observed_[common_count + tf::MaximumInternal];
  s.force_percent = observed_[common_count + tf::ForcePercent];
  s.force_percent_valid =
      s.valid && s.force_percent >= 0 && s.force_percent <= 100;
  s.busy = s.valid && observed_[DeviceBusy] == 1;
  s.grip_detected = s.valid && observed_[GripDetected] == 1;
  s.force_grip_detected =
      s.valid && observed_[common_count + tf::ForceGripDetected] == 1;
  s.calibration_valid =
      s.valid && observed_[common_count + tf::CalibrationValid] == 1;
  s.grip_lost = s.valid && observed_[common_count + tf::GripLost] == 1;
  s.controller_active = active_;
  s.ready = ready(now);
  s.grip_supported = observed_[common_count + tf::GripSupported] == 1;
  s.move_obstructed = s.valid && observed_[common_count + tf::MoveObstructed] == 1;
  s.command_active =
      phase_ == Pending || phase_ == Moving || bool(goal_) || reserved_;
  s.stopping = phase_ == Stopping || (phase_ == Complete && !stop_confirmed_ &&
                                      outcome_ == Action::Result::FAULT);
  const auto applied = observed_[common_count + tf::Applied],
             ack = observed_[common_count + tf::StopAck];
  s.applied_command_sequence =
      tf::sequence(applied) ? static_cast<uint64_t>(applied) : 0;
  s.stop_ack_sequence = tf::sequence(ack) ? static_cast<uint64_t>(ack) : 0;
  if (!active_)
    s.status = "Controller inactive";
  else if (!s.valid)
    s.status = "Feedback unavailable or too old";
  else if (s.stopping)
    s.status = "Waiting for Stop confirmation";
  else if (!s.calibration_valid)
    s.status = "Device calibration is not valid";
  else if (observed_[common_count + tf::BackendReady] != 1)
    s.status = "Backend not ready; check connection and recovery state";
  else if (phase_ == Moving || phase_ == Pending)
    s.status = "Moving";
  else if (s.busy)
    s.status = "Device busy";
  else {
    switch (outcome_) {
    case Action::Result::TARGET_REACHED:
      s.status = "Target reached";
      break;
    case Action::Result::GRIPPED:
      s.status = "Force grip detected";
      break;
    case Action::Result::OBSTRUCTED:
      s.status = "Obstruction detected; stopped";
      break;
    case Action::Result::GRIP_LOST:
      s.status = "Grip lost; stopped";
      break;
    case Action::Result::TIMEOUT:
      s.status = "Target not reached before timeout; stopped";
      break;
    case Action::Result::FAULT:
      s.status = "Command failed; Stop confirmed";
      break;
    default:
      s.status = "Stopped; ready";
      break;
    }
  }
  return s;
}
void ThreeFingerCommandController::notify() {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  if (phase_ == Complete) {
    if (goal_ && goal_->is_active()) {
      auto result = std::make_shared<Action::Result>();
      result->outcome = outcome_;
      result->state = message(now);
      result->message = result->state.status;
      if (cancel_ && !goal_->is_canceling())
        return; // Wait until the action server accepts cancellation.
      if (cancel_ && stop_confirmed_)
        goal_->canceled(result);
      else if (outcome_ == Action::Result::TARGET_REACHED ||
               outcome_ == Action::Result::GRIPPED)
        goal_->succeed(result);
      else
        goal_->abort(result);
    }
    goal_.reset();
    cancel_ = false;
    if (outcome_ != Action::Result::FAULT || stop_confirmed_)
      phase_ = Idle;
  }
  auto state = message(now);
  publisher_->publish(state);
  if (goal_ && goal_->is_active()) {
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->state = state;
    goal_->publish_feedback(feedback);
  }
}
} // namespace onrobot_gripper_controllers
PLUGINLIB_EXPORT_CLASS(
    onrobot_gripper_controllers::ThreeFingerCommandController,
    controller_interface::ControllerInterface)
