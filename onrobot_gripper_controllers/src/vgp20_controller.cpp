#include "onrobot_gripper_controllers/vgp20_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <onrobot_tool_api/result.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace onrobot_gripper_controllers {
namespace v = onrobot_gripper_msgs::vgp20;
using Callback = controller_interface::CallbackReturn;
namespace {
std::string reason(double code) {
  switch (static_cast<onrobot::ErrorCode>(static_cast<int>(code))) {
  case onrobot::ErrorCode::None:
    return "";
  case onrobot::ErrorCode::Cancelled:
    return "VGP20 request cancelled before sending; check feedback and send a "
           "new request";
  case onrobot::ErrorCode::DeviceFault:
    return "VGP20 reports a supply or Quick Changer fault; check the device "
           "and recover";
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

Callback Vgp20Controller::on_init() {
  get_node()->declare_parameter<std::string>("resource", resource_);
  get_node()->declare_parameter<double>("state_publish_rate_hz", 20.);
  get_node()->declare_parameter<std::string>("diagnostics_topic",
                                             "diagnostics");
  return Callback::SUCCESS;
}
controller_interface::InterfaceConfiguration
Vgp20Controller::command_interface_configuration() const {
  std::vector<std::string> names;
  for (auto name : v::commands)
    names.push_back(resource_ + "/" + name);
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          std::move(names)};
}
controller_interface::InterfaceConfiguration
Vgp20Controller::state_interface_configuration() const {
  std::vector<std::string> names;
  for (auto name : v::states)
    names.push_back(resource_ + "/" + name);
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          std::move(names)};
}
uint64_t Vgp20Controller::sequence() {
  const auto ticks = std::chrono::duration_cast<std::chrono::microseconds>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
  counter_ = std::max(counter_ + 1,
                      static_cast<uint64_t>(std::max<int64_t>(0, ticks)));
  return counter_ <= v::maximum_sequence ? counter_ : 0;
}
void Vgp20Controller::admitCommand(
    const std::shared_ptr<Service::Request> &request,
    const std::shared_ptr<Service::Response> &response, uint64_t generation,
    double deadline_origin, const rclcpp::Time &ros_origin) {
  std::lock_guard<std::mutex> guard(mutex_);
  const auto reject = [&](const char *text) {
    response->accepted = false;
    response->message = text;
  };
  if (!active_)
    return reject("Vacuum controller is inactive");
  if (generation != command_generation_ || deadline_origin < admission_since_)
    return reject("Controller restarted or recovered while this request waited; "
                  "send a new request");
  if (!v::request(request->channel, request->mode, request->vacuum_percent,
                  request->require_grip))
    return reject("Select A, B, C, D or all. Grip requires a whole target "
                  "of 5-60%. Release requires zero and require_grip=false");
  double lifetime = v::intent_timeout_s;
  if (request->expires_at.sec != 0 || request->expires_at.nanosec != 0) {
    if (request->expires_at.sec < 0 ||
        request->expires_at.nanosec >= 1000000000u)
      return reject("Invalid command expiry time");
    const auto expires = rclcpp::Time(
        request->expires_at, get_node()->get_clock()->get_clock_type());
    const double remaining = (expires - ros_origin).seconds();
    if (remaining <= 0 || remaining > 5.)
      return reject("Command expired or expiry exceeds 5 seconds; check "
                    "clocks and send a new request");
    lifetime = std::min(lifetime, remaining);
  }
  if (!seen_ || observed_[v::Valid] != 1 || observed_[v::Connected] != 1 ||
      v::response_age(observed_[v::ReceivedAt]) >= v::feedback_timeout_s ||
      observed_[v::Owner] != 1)
    return reject("Fresh vacuum feedback is unavailable; check the "
                  "connection and recovery state");
  if (observed_[v::Faulted] != 0)
    return reject("Device fault; restore communication and request recovery");
  if (request->mode == Service::Request::GRIP && observed_[v::Busy] != 0)
    return reject("VGP20 is busy; wait for completion or explicitly Release");
  if (outstanding_ || recovery_pending_)
    return reject("A command or recovery is still pending");
  const double deadline = deadline_origin + lifetime;
  if (!v::live_deadline(deadline))
    return reject("Command expired before queuing; send a new request");
  const auto next = sequence();
  if (!next)
    return reject("Command sequence limit reached; restart the controller");
  pending_[v::Channel] = request->channel;
  pending_[v::Mode] = request->mode;
  pending_[v::Target] = request->vacuum_percent;
  pending_[v::Require] = request->require_grip;
  pending_[v::Sequence] = next;
  pending_[v::Deadline] = deadline;
  requested_ = outstanding_ = next;
  queued_at_ = std::chrono::steady_clock::now();
  response->accepted = true;
  response->sequence = next;
  response->message =
      "Vacuum command queued; check applied_command_sequence for device "
      "acknowledgement";
}
Callback Vgp20Controller::on_configure(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  resource_ = get_node()->get_parameter("resource").as_string();
  const double rate =
      get_node()->get_parameter("state_publish_rate_hz").as_double();
  if (resource_.empty() || !std::isfinite(rate) || rate < 1 || rate > 100 ||
      is_async())
    return Callback::ERROR;
  publish_period_ = 1. / rate;
  active_ = seen_ = false;
  pending_.fill(0);
  outstanding_ = 0;
  publisher_ = std::make_unique<realtime_tools::RealtimePublisher<Message>>(
      get_node()->create_publisher<Message>("~/state",
                                            rclcpp::QoS(1).reliable()));
  diagnostics_ =
      get_node()->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          get_node()->get_parameter("diagnostics_topic").as_string(), 1);
  diagnostics_timer_ =
      get_node()->create_wall_timer(std::chrono::seconds(1), [this] {
        diagnostic_msgs::msg::DiagnosticArray message;
        message.header.stamp = get_node()->now();
        diagnostic_msgs::msg::DiagnosticStatus status;
        status.name =
            std::string(get_node()->get_fully_qualified_name()) + "/connection";
        decltype(diagnostics_) publisher;
        {
          // The executor reads a complete copy, never the loaned interfaces.
          std::lock_guard<std::mutex> guard(mutex_);
          publisher = diagnostics_;
          status.hardware_id = "VGP20/" + resource_;
          if (!active_ || !seen_ || observed_[v::Valid] != 1 ||
              v::response_age(observed_[v::ReceivedAt]) >= v::feedback_timeout_s) {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::STALE;
            status.message = !active_ ? "Controller inactive"
                                      : "Fresh device feedback unavailable";
          } else {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
            status.message =
                observed_[v::Busy] == 1 ? "VGP20 busy" : "VGP20 connected";
          }
          if (active_ && seen_ && observed_[v::Faulted] == 1) {
            status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
            status.message = reason(observed_[v::Error]);
          }
        }
        message.status.push_back(std::move(status));
        if (publisher)
          publisher->publish(message);
      });
  return Callback::SUCCESS;
}
void Vgp20Controller::openCommandService() {
  const auto generation = ++command_generation_;
  command_service_ = get_node()->create_service<Service>(
      "~/command", [this, generation](
                       const std::shared_ptr<Service::Request> request,
                       std::shared_ptr<Service::Response> response) {
        // Paired clocks bound the time spent waiting for the admission lock.
        const double deadline_origin = v::steady_seconds();
        const auto ros_origin = get_node()->now();
        admitCommand(request, response, generation, deadline_origin, ros_origin);
      });
}
Callback Vgp20Controller::on_activate(const rclcpp_lifecycle::State &) {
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
  recovery_ = outstanding_ = 0;
  admission_since_ = v::steady_seconds();
  seen_ = recovery_pending_ = false;
  for (auto &interface : command_interfaces_)
    (void)interface.set_value(0.);
  active_ = true;
  ++activation_;
  openCommandService();
  recovery_service_ = get_node()->create_service<Trigger>(
      "~/recover", [this, activation = activation_](Trigger::Request::SharedPtr,
                                                    Trigger::Response::SharedPtr response) {
        requestRecovery(activation, *response);
      });
  return Callback::SUCCESS;
}
void Vgp20Controller::requestRecovery(uint64_t activation, Trigger::Response &response) {
  std::lock_guard<std::mutex> guard(mutex_);
  if (!active_ || activation != activation_ || !seen_ ||
      std::chrono::steady_clock::now() - observed_at_ > std::chrono::milliseconds(500) ||
      observed_[v::Faulted] != 1 || observed_[v::Owner] != 1) {
    response.message = "Recovery requires an active controller and a reported "
                       "device fault with command ownership";
    return;
  }
  if (recovery_pending_) {
    response.message = "Recovery is already pending";
    return;
  }
  const auto next = sequence();
  if (!next) {
    response.message = "Recovery sequence limit reached. Restart the controller.";
    return;
  }
  if (pending_[v::Sequence]) {
    locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
    rejection_ = Rejection::StateChanged;
  }
  pending_[v::Sequence] = 0;
  outstanding_ = 0;
  pending_[v::Recover] = recovery_ = next;
  recovery_pending_ = true;
  queued_at_ = std::chrono::steady_clock::now();
  ++command_generation_;
  command_service_.reset();
  // DDS entity creation stays on the executor. The manager only marks the
  // boundary complete once it has a coherent acknowledgement.
  reopen_timer_ = get_node()->create_wall_timer(std::chrono::milliseconds(10),
      [this, activation] {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_ && activation_ == activation && !recovery_pending_ && !command_service_) {
          openCommandService();
          reopen_timer_->cancel();
        }
      });
  response.success = true;
  response.message = "Recovery queued; vacuum will not be changed and "
                     "earlier commands will not be repeated";
}
Callback Vgp20Controller::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = seen_ = false;
  command_service_.reset();
  recovery_service_.reset();
  reopen_timer_.reset();
  if (pending_[v::Sequence]) {
    locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
    rejection_ = Rejection::StateChanged;
  }
  pending_.fill(0);
  outstanding_ = 0;
  return Callback::SUCCESS;
}
Callback Vgp20Controller::on_cleanup(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_ = seen_ = false;
  command_service_.reset();
  recovery_service_.reset();
  reopen_timer_.reset();
  diagnostics_timer_.reset();
  diagnostics_.reset();
  publisher_.reset();
  return Callback::SUCCESS;
}
controller_interface::return_type
Vgp20Controller::update(const rclcpp::Time &, const rclcpp::Duration &) {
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
    if (observed_[v::Valid] == 1) {
      for (size_t i = 0; i <= v::ReceivedAt; ++i)
        seen_ &= std::isfinite(observed_[i]);
      for (size_t i = v::VacuumA; i <= v::VacuumD; ++i)
        seen_ &= observed_[i] >= 0 && observed_[i] <= 100;
      for (size_t i = v::GripA; i <= v::ReleaseD; ++i)
        seen_ &= v::sequence(observed_[i]) && observed_[i] <= 3;
      for (const auto i : {v::Busy, v::SupplyFault, v::QuickChangerFault})
        seen_ &= observed_[i] == 0 || observed_[i] == 1;
      seen_ &= observed_[v::ReceivedAt] > 0;
    }
  }
  if (!seen_ && pending_[v::Sequence]) {
    locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
    rejection_ = Rejection::StateChanged;
    pending_[v::Sequence] = 0;
    outstanding_ = 0;
  }
  if (pending_[v::Recover] &&
      (!seen_ || observed_[v::Owner] != 1 || observed_[v::Faulted] != 1)) {
    pending_[v::Recover] = 0;
    recovery_ = 0;
  }
  if (seen_) {
    observed_at_ = std::chrono::steady_clock::now();
    if (pending_[v::Recover] &&
        observed_at_ - queued_at_ > std::chrono::milliseconds(500)) {
      pending_[v::Recover] = 0;
      recovery_ = 0;
    }
    if (pending_[v::Sequence] && !v::live_deadline(pending_[v::Deadline])) {
      locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
      rejection_ = Rejection::Expired;
      pending_[v::Sequence] = 0;
      outstanding_ = 0;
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
          v::response_age(observed_[v::ReceivedAt]) >= v::feedback_timeout_s ||
          observed_[v::Faulted] != 0 || observed_[v::Owner] != 1 ||
          (pending_[v::Mode] == Service::Request::GRIP &&
           observed_[v::Busy] != 0)) {
        locally_rejected_ = static_cast<uint64_t>(pending_[v::Sequence]);
        rejection_ = Rejection::StateChanged;
        pending_[v::Sequence] = 0;
        outstanding_ = 0;
      } else {
        bool ok = true;
        for (const auto i :
             {v::Channel, v::Mode, v::Target, v::Require, v::Deadline})
          ok &= command_interfaces_[i].set_value(pending_[i]);
        if (ok &&
            command_interfaces_[v::Sequence].set_value(pending_[v::Sequence]))
          pending_[v::Sequence] = 0;
      }
    }
  }
  if (recovery_pending_ &&
      (!recovery_ || (seen_ && observed_[v::Recovery] == recovery_))) {
    recovery_pending_ = false;
    admission_since_ = v::steady_seconds();
  }
  const auto now = std::chrono::steady_clock::now();
  if (publisher_ &&
      std::chrono::duration<double>(now - published_).count() >=
          publish_period_ &&
      publisher_->trylock()) {
    auto &m = publisher_->msg_;
    // Stamp the age measurement before handing the message to the publisher.
    // Real TCP peers use system time for transit and steady time for residence.
    m.header.stamp = rclcpp::Time(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count(), RCL_SYSTEM_TIME);
    m.connected = seen_ && observed_[v::Connected] == 1;
    m.faulted = !seen_ || observed_[v::Faulted] == 1;
    const double age = seen_ ? v::response_age(observed_[v::ReceivedAt])
                           : 2147483647.;
    m.feedback_valid = seen_ && observed_[v::Valid] == 1 && age < v::feedback_timeout_s;
    m.response_age =
        rclcpp::Duration::from_seconds(std::clamp(age, 0., 2147483647.));
    m.sample_sequence = seen_ ? static_cast<uint64_t>(observed_[v::Sample]) : 0;
    const auto measured = [&](size_t i) {
      return m.feedback_valid ? observed_[i]
                              : std::numeric_limits<double>::quiet_NaN();
    };
    for (size_t i = 0; i < 4; ++i) {
      m.vacuum_percent[i] = measured(v::VacuumA + i);
      m.grip_status[i] = m.feedback_valid
                             ? static_cast<uint8_t>(observed_[v::GripA + i])
                             : Message::STATUS_UNAVAILABLE;
      m.release_status[i] =
          m.feedback_valid ? static_cast<uint8_t>(observed_[v::ReleaseA + i])
                           : Message::STATUS_UNAVAILABLE;
    }
    m.pump_current_a = measured(v::PumpCurrent);
    m.electronics_current_a = measured(v::ElectronicsCurrent);
    m.voltage_24v_v = measured(v::Voltage24);
    m.voltage_5v_v = measured(v::Voltage5);
    m.temperature_c = measured(v::Temperature);
    m.busy = m.feedback_valid && observed_[v::Busy] == 1;
    m.supply_fault = m.feedback_valid && observed_[v::SupplyFault] == 1;
    m.quick_changer_fault =
        m.feedback_valid && observed_[v::QuickChangerFault] == 1;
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
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_controllers::Vgp20Controller,
                       controller_interface::ControllerInterface)
