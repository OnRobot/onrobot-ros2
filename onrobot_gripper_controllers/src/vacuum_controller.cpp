#include "onrobot_gripper_controllers/vacuum_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <onrobot_tool_api/result.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace onrobot_gripper_controllers {
namespace v = onrobot_gripper_msgs::vacuum;
using Callback = controller_interface::CallbackReturn;
namespace {
std::string reason(double code) {
  switch (static_cast<onrobot::ErrorCode>(static_cast<int>(code))) {
  case onrobot::ErrorCode::None:
    return "";
  case onrobot::ErrorCode::Cancelled:
    return "Vacuum request expired before it was sent; send a new request";
  case onrobot::ErrorCode::NotConnected:
    return "Device disconnected; restore communication and recover";
  case onrobot::ErrorCode::Timeout:
    return "Device response timed out; restore communication and recover";
  case onrobot::ErrorCode::Protocol:
    return "Unexpected device identity or feedback; check the selected model "
           "and recover";
  case onrobot::ErrorCode::InvalidArgument:
    return "Command rejected; check channel, mode, target and current feedback";
  default:
    return "Device communication failed; check the hardware log, restore "
           "communication and recover";
  }
}
} // namespace

Callback VacuumController::on_init() {
  get_node()->declare_parameter<std::string>("resource", resource_);
  get_node()->declare_parameter<std::string>("model", model_);
  get_node()->declare_parameter<double>("state_publish_rate_hz", 20.);
  return Callback::SUCCESS;
}
controller_interface::InterfaceConfiguration
VacuumController::command_interface_configuration() const {
  std::vector<std::string> names;
  for (auto name : v::commands)
    names.push_back(resource_ + "/" + name);
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          std::move(names)};
}
controller_interface::InterfaceConfiguration
VacuumController::state_interface_configuration() const {
  std::vector<std::string> names;
  for (auto name : v::states)
    names.push_back(resource_ + "/" + name);
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          std::move(names)};
}
uint64_t VacuumController::sequence() {
  const auto ticks = std::chrono::duration_cast<std::chrono::microseconds>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
  counter_ = std::max(counter_ + 1,
                      static_cast<uint64_t>(std::max<int64_t>(0, ticks)));
  return counter_ <= v::maximum_sequence ? counter_ : 0;
}
Callback VacuumController::on_configure(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  resource_ = get_node()->get_parameter("resource").as_string();
  model_ = get_node()->get_parameter("model").as_string();
  const double rate =
      get_node()->get_parameter("state_publish_rate_hz").as_double();
  if (resource_.empty() || (model_ != "vg10" && model_ != "vgc10") ||
      !std::isfinite(rate) || rate < 1 || rate > 100 || is_async())
    return Callback::ERROR;
  publish_period_ = 1. / rate;
  active_ = seen_ = false;
  pending_.fill(0);
  outstanding_ = 0;
  publisher_ = std::make_unique<realtime_tools::RealtimePublisher<Message>>(
      get_node()->create_publisher<Message>("~/state",
                                            rclcpp::QoS(1).reliable()));
  command_service_ = get_node()->create_service<Service>(
      "~/command", [this](const std::shared_ptr<Service::Request> request,
                          std::shared_ptr<Service::Response> response) {
        // Capture once: a delayed callback must not renew the request lifetime.
        const double deadline_origin = v::steady_seconds();
        std::lock_guard<std::mutex> guard(mutex_);
        const auto reject = [&](const char *text) {
          response->accepted = false;
          response->message = text;
        };
        if (!active_)
          return reject("Vacuum controller is inactive");
        if (!v::request(request->channel, request->mode,
                        request->vacuum_percent))
          return reject("Use channel A, B or both; Grip requires a whole "
                        "target of 0-80%, Idle and Release require zero");
        double lifetime = v::intent_timeout_s;
        if (request->expires_at.sec != 0 || request->expires_at.nanosec != 0) {
          if (request->expires_at.sec < 0 ||
              request->expires_at.nanosec >= 1000000000u)
            return reject("Invalid command expiry time");
          const auto expires = rclcpp::Time(
              request->expires_at, get_node()->get_clock()->get_clock_type());
          const double remaining = (expires - get_node()->now()).seconds();
          if (remaining <= 0 || remaining > 5.)
            return reject("Command expired or expiry exceeds 5 seconds; check "
                          "clocks and send a new request");
          lifetime = std::min(lifetime, remaining);
        }
        if (!seen_ ||
            std::chrono::steady_clock::now() - observed_at_ >
                std::chrono::milliseconds(500) ||
            observed_[v::Valid] != 1 || observed_[v::Connected] != 1 ||
            observed_[v::Owner] != 1)
          return reject("Fresh vacuum feedback is unavailable; check the "
                        "connection and recovery state");
        if (observed_[v::Faulted] != 0)
          return reject(
              "Device fault; restore communication and request recovery");
        if (outstanding_ || pending_[v::Recover] != 0 ||
            (recovery_ && observed_[v::Recovery] != recovery_))
          return reject("A command or recovery is still pending");
        const double deadline = deadline_origin + lifetime;
        if (!v::live_deadline(deadline))
          return reject("Command expired before queuing; send a new request");
        const auto next = sequence();
        if (!next)
          return reject(
              "Command sequence limit reached; restart the controller");
        pending_[v::Channel] = request->channel;
        pending_[v::Mode] = request->mode;
        pending_[v::Target] = request->vacuum_percent;
        pending_[v::Sequence] = next;
        pending_[v::Deadline] = deadline;
        requested_ = outstanding_ = next;
        queued_at_ = std::chrono::steady_clock::now();
        response->accepted = true;
        response->sequence = next;
        response->message =
            "Vacuum command queued; check applied_command_sequence for device "
            "acknowledgement";
      });
  recovery_service_ = get_node()->create_service<std_srvs::srv::Trigger>(
      "~/recover",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (!active_ || !seen_ ||
            std::chrono::steady_clock::now() - observed_at_ >
                std::chrono::milliseconds(500) ||
            observed_[v::Faulted] != 1) {
          response->message = "Recovery requires an active controller and a "
                              "reported device fault";
          return;
        }
        if (pending_[v::Recover] ||
            (recovery_ && observed_[v::Recovery] != recovery_)) {
          response->message = "Recovery is already pending";
          return;
        }
        const auto next = sequence();
        if (!next) {
          response->message =
              "Recovery sequence limit reached; restart the controller";
          return;
        }
        pending_[v::Sequence] = 0;
        outstanding_ = 0;
        pending_[v::Recover] = recovery_ = next;
        queued_at_ = std::chrono::steady_clock::now();
        response->success = true;
        response->message = "Recovery queued; vacuum will not be changed and "
                            "earlier commands will not be repeated";
      });
  return Callback::SUCCESS;
}
Callback VacuumController::on_activate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (command_interfaces_.size() != v::commands.size() ||
      state_interfaces_.size() != v::states.size())
    return Callback::ERROR;
  for (size_t i = 0; i < v::commands.size(); ++i)
    if (command_interfaces_[i].get_name() != resource_ + "/" + v::commands[i])
      return Callback::ERROR;
  for (size_t i = 0; i < v::states.size(); ++i)
    if (state_interfaces_[i].get_name() != resource_ + "/" + v::states[i])
      return Callback::ERROR;
  pending_.fill(0);
  locally_rejected_ = requested_ = recovery_ = outstanding_ = 0;
  rejection_ = Rejection::None;
  seen_ = false;
  active_ = true;
  for (auto &interface : command_interfaces_)
    (void)interface.set_value(0.);
  return Callback::SUCCESS;
}
Callback VacuumController::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = seen_ = false;
  pending_.fill(0);
  outstanding_ = 0;
  return Callback::SUCCESS;
}
Callback VacuumController::on_cleanup(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = seen_ = false;
  command_service_.reset();
  recovery_service_.reset();
  publisher_.reset();
  return Callback::SUCCESS;
}
controller_interface::return_type
VacuumController::update(const rclcpp::Time &time, const rclcpp::Duration &) {
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (!lock.owns_lock())
    return controller_interface::return_type::OK;
  seen_ = state_interfaces_.size() == v::states.size();
  if (seen_)
    for (size_t i = 0; i < observed_.size(); ++i)
      observed_[i] = state_interfaces_[i].get_optional<double>(1).value_or(
          std::numeric_limits<double>::quiet_NaN());
  if (seen_) {
    for (const auto i :
         {v::Valid, v::Connected, v::Faulted, v::RecoverySuccess, v::Owner})
      seen_ &= observed_[i] == 0 || observed_[i] == 1;
    for (const auto i :
         {v::Sample, v::Applied, v::Rejected, v::Recovery, v::Error})
      seen_ &= v::sequence(observed_[i]);
    seen_ &= observed_[v::Error] <=
             static_cast<double>(onrobot::ErrorCode::Cancelled);
    if (observed_[v::Valid] == 1)
      for (size_t i = 0; i <= v::Age; ++i)
        seen_ &= std::isfinite(observed_[i]);
  }
  if (!seen_ && pending_[v::Sequence]) {
    locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
    rejection_ = Rejection::StateChanged;
    pending_[v::Sequence] = 0;
    outstanding_ = 0;
  }
  if (seen_) {
    observed_at_ = std::chrono::steady_clock::now();
    if ((pending_[v::Recover] &&
         observed_at_ - queued_at_ > std::chrono::milliseconds(500)) ||
        (pending_[v::Sequence] && !v::live_deadline(pending_[v::Deadline]))) {
      if (pending_[v::Sequence]) {
        locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
        rejection_ = Rejection::Expired;
      }
      pending_.fill(0);
      outstanding_ = recovery_ = 0;
    }
    for (const auto i : {v::Applied, v::Rejected, v::Recovery})
      counter_ = std::max(counter_, static_cast<uint64_t>(observed_[i]));
    if (outstanding_ &&
        (observed_[v::Applied] == outstanding_ ||
         observed_[v::Rejected] == outstanding_ || observed_[v::Faulted] == 1))
      outstanding_ = 0;
    if (active_ && pending_[v::Recover] != 0) {
      if (command_interfaces_[v::Recover].set_value(pending_[v::Recover]))
        pending_[v::Recover] = 0;
    } else if (active_ && pending_[v::Sequence] != 0) {
      if (observed_[v::Valid] != 1 || observed_[v::Connected] != 1 ||
          observed_[v::Faulted] != 0 || observed_[v::Owner] != 1) {
        locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
        rejection_ = Rejection::StateChanged;
        pending_[v::Sequence] = 0;
        outstanding_ = 0;
      } else {
        bool ok = true;
        for (const auto i : {v::Channel, v::Mode, v::Target, v::Deadline})
          ok &= command_interfaces_[i].set_value(pending_[i]);
        if (ok &&
            command_interfaces_[v::Sequence].set_value(pending_[v::Sequence]))
          pending_[v::Sequence] = 0;
      }
    }
  }
  const auto now = std::chrono::steady_clock::now();
  if (publisher_ &&
      std::chrono::duration<double>(now - published_).count() >=
          publish_period_ &&
      publisher_->trylock()) {
    auto &m = publisher_->msg_;
    m.header.stamp = time;
    m.model = model_;
    m.connected = seen_ && observed_[v::Connected] == 1;
    m.faulted = !seen_ || observed_[v::Faulted] == 1;
    m.feedback_valid = seen_ && observed_[v::Valid] == 1;
    const double age = seen_ && std::isfinite(observed_[v::Age])
                           ? observed_[v::Age]
                           : 2147483647.;
    m.response_age =
        rclcpp::Duration::from_seconds(std::clamp(age, 0., 2147483647.));
    m.sample_sequence = seen_ ? static_cast<uint64_t>(observed_[v::Sample]) : 0;
    const auto measured = [&](size_t i) {
      return m.feedback_valid ? observed_[i]
                              : std::numeric_limits<double>::quiet_NaN();
    };
    m.vacuum_percent = {measured(v::VacuumA), measured(v::VacuumB)};
    m.current_24v_a = measured(v::Current);
    m.voltage_24v_v = measured(v::Voltage24);
    m.voltage_5v_v = measured(v::Voltage5);
    m.temperature_c = measured(v::Temperature);
    m.pump_speed_rpm = measured(v::PumpSpeed);
    m.requested_command_sequence = requested_;
    m.applied_command_sequence =
        seen_ ? static_cast<uint64_t>(observed_[v::Applied]) : 0;
    m.rejected_command_sequence = std::max(
        locally_rejected_,
        seen_ ? static_cast<uint64_t>(observed_[v::Rejected]) : uint64_t{0});
    m.requested_recovery_sequence = recovery_;
    m.completed_recovery_sequence =
        seen_ ? static_cast<uint64_t>(observed_[v::Recovery]) : 0;
    m.recovery_succeeded = seen_ && observed_[v::RecoverySuccess] == 1;
    m.fault_message = !seen_ ? "Vacuum hardware state unavailable"
                             : reason(observed_[v::Error]);
    if (requested_ && locally_rejected_ == requested_ &&
        m.fault_message.empty())
      m.fault_message =
          rejection_ == Rejection::Expired
              ? "Vacuum request expired before it was sent; send a new request"
              : "Vacuum request cancelled because feedback or ownership "
                "changed; "
                "restore valid feedback and send a new request";
    publisher_->unlockAndPublish();
    published_ = now;
  }
  return controller_interface::return_type::OK;
}
} // namespace onrobot_gripper_controllers
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_controllers::VacuumController,
                       controller_interface::ControllerInterface)
