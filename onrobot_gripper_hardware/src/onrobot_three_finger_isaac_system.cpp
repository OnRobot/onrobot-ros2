#include "onrobot_gripper_hardware/onrobot_three_finger_isaac_system.hpp"
#include "onrobot_gripper_hardware/task_resources.hpp"

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <atomic>
#include <cmath>
#include <iomanip>
#include <limits>
#include <pluginlib/class_list_macros.hpp>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace onrobot_gripper_hardware {
namespace tf = onrobot_gripper_msgs::three_finger;
namespace rp = onrobot_gripper_msgs::recovery;
using Return = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
namespace {
constexpr double tolerance = 1e-5;
constexpr auto timeout = std::chrono::milliseconds(250);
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
int64_t stamp(const onrobot_gripper_msgs::msg::ThreeFingerSimState &s) {
  return int64_t(s.header.stamp.sec) * 1000000000LL + s.header.stamp.nanosec;
}
} // namespace

Return OnRobotThreeFingerIsaacSystem::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (SystemInterface::on_init(params) != Return::SUCCESS)
    return Return::ERROR;
  try {
    const auto &info = params.hardware_info;
    if (info.is_async)
      throw std::invalid_argument("3FG Isaac requires synchronous read/write");
    const auto value = [&](const std::string &key,
                           const std::string &fallback) {
      const auto it = info.hardware_parameters.find(key);
      return it == info.hardware_parameters.end() ? fallback : it->second;
    };
    const auto number = [&](const std::string &text) {
      size_t used = 0;
      const double v = std::stod(text, &used);
      if (used != text.size() || !std::isfinite(v))
        throw std::invalid_argument("Invalid numeric 3FG setting");
      return v;
    };
    model_ = value("model", "3fg25");
    if (model_ != "3fg15" && model_ != "3fg25")
      throw std::invalid_argument("3FG Isaac supports 3FG15 and 3FG25");
    const auto mount =
        value("fingertip_position", model_ == "3fg15" ? "2" : "3");
    if (mount != "1" && mount != "2" && mount != "3")
      throw std::invalid_argument("Invalid fingertip_position");
    const auto tip = value("fingertip_material",
                           model_ == "3fg15" ? "13_silicone" : "silicone");
    configuration_ = mount + ":" + tip;
    geometry_ = onrobot_gripper_description::ThreeFingerGeometry::stock(
        ament_index_cpp::get_package_share_directory(
            "onrobot_gripper_description") +
            "/config/three_finger_configurations.yaml",
        model_, std::stoi(mount), tip);
    const auto diameter = value("fingertip_diameter_m", "");
    if (!diameter.empty() &&
        std::abs(number(diameter) - geometry_.tipDiameter()) > 1e-9)
      throw std::invalid_argument(
          "Tip diameter does not match the stock selection");
    const auto lower = value("urdf_finger_angle_minimum", "");
    if (lower.empty() && model_ == "3fg15")
      throw std::invalid_argument(
          "3FG15 requires its description closing limit");
    if (!lower.empty())
      geometry_.limitClosure(geometry_.visualOffset() - number(lower));
    default_effort_ = number(value("default_force_percent", "20"));
    if (default_effort_ < 1 || default_effort_ > 100)
      throw std::invalid_argument("default_force_percent must be 1-100");
    command_topic_ = value("isaac_three_finger_commands_topic", command_topic_);
    state_topic_ = value("isaac_three_finger_states_topic", state_topic_);
    if (command_topic_.empty() || state_topic_.empty() ||
        command_topic_ == state_topic_)
      throw std::invalid_argument(
          "3FG Isaac command and state topics must differ");
    const auto resources = taskResources(info, "grip_diameter", "finger_angle");
    task_name_ = resources.task.name;
    physical_name_ = resources.physical->name;
    std::set<std::string> expected{"position", "effort",
                                   "fault_recovery_command_sequence"};
    for (const auto *name : tf::command_names)
      expected.insert(name);
    std::set<std::string> actual;
    for (const auto &c : resources.task.command_interfaces)
      if (!actual.insert(c.name).second)
        throw std::invalid_argument("Duplicate command interface");
    if (actual != expected)
      throw std::invalid_argument("3FG Isaac requires position, effort, all "
                                  "four commands and recovery");
    for (const auto *resource : {&resources.task, resources.physical}) {
      for (const auto &s : resource->state_interfaces)
        if (!states_[resource->name].emplace(s.name, nan()).second)
          throw std::invalid_argument("Duplicate state interface");
      for (const auto *name : {"position", "velocity"})
        if (!states_[resource->name].count(name))
          throw std::invalid_argument(
              "3FG requires position and velocity state");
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
    for (const auto *name : tf::state_names)
      if (!states_[task_name_].count(name))
        throw std::invalid_argument("Missing 3FG state");
    for (const auto *name :
         {"task_position_valid", "sample_age", "sample_sequence", "force_valid",
          "busy", "grip_detected"})
      if (!states_[task_name_].count(name))
        throw std::invalid_argument("Missing feedback validity state");
    // A finite initial display pose is not a measurement.
    q_ = geometry_.physicalMaximum();
    diameter_ = geometry_.maximum();
    command_ = nan();
    effort_ = default_effort_;
    recovery_command_ = nan();
    expose(Clock::now());
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_isaac_system"), "%s",
                 e.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
OnRobotThreeFingerIsaacSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> out;
  for (auto &[resource, interfaces] : states_)
    for (auto &[name, value] : interfaces)
      out.emplace_back(resource, name, &value);
  return out;
}
std::vector<hardware_interface::CommandInterface>
OnRobotThreeFingerIsaacSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(task_name_, "position", &command_);
  out.emplace_back(task_name_, "effort", &effort_);
  for (size_t i = 0; i < tf::CommandCount; ++i)
    out.emplace_back(task_name_, tf::command_names[i], &extra_[i]);
  out.emplace_back(task_name_, "fault_recovery_command_sequence",
                   &recovery_command_);
  return out;
}
Return
OnRobotThreeFingerIsaacSystem::on_configure(const rclcpp_lifecycle::State &) {
  try {
    const auto node = get_node();
    if (!node)
      return Return::ERROR;
    const auto qos = rclcpp::QoS(10).reliable().durability_volatile();
    publisher_ = node->create_publisher<Command>(command_topic_, qos);
    subscription_ = node->create_subscription<State>(
        state_topic_, qos, [this](const State &s) { receive(s); });
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_isaac_system"), "%s",
                 e.what());
    return Return::ERROR;
  }
  return Return::SUCCESS;
}
Return
OnRobotThreeFingerIsaacSystem::on_activate(const rclcpp_lifecycle::State &) {
  try {
    client_ = activationId();
  } catch (...) {
    return Return::ERROR;
  }
  {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    inbox_.clear();
  }
  retireMotion();
  if (recovery_.values[rp::Active])
    recovery_.finish(rp::Result::Aborted, rp::Code::Cancelled);
  recovery_command_ = nan();
  claimed_ = bound_ = sample_valid_ = standstill_ = standing_ = false;
  stop_handshake_ = stop_required_ = controller_stop_ = false;
  pending_.reset();
  simulation_.clear();
  peer_ = State{};
  source_sequence_ = 0;
  source_stamp_ = -1;
  applied_ = stopped_ = rejected_ = recovered_stop_ = 0;
  active_ = true;
  expose(Clock::now());
  return Return::SUCCESS;
}
Return
OnRobotThreeFingerIsaacSystem::on_deactivate(const rclcpp_lifecycle::State &) {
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
OnRobotThreeFingerIsaacSystem::~OnRobotThreeFingerIsaacSystem() {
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

bool OnRobotThreeFingerIsaacSystem::touchesMotion(
    const std::vector<std::string> &names) const {
  for (const auto &name : names) {
    if (name == task_name_ + "/position" || name == task_name_ + "/effort")
      return true;
    for (const auto *c : tf::command_names)
      if (name == task_name_ + "/" + c)
        return true;
  }
  return false;
}
bool OnRobotThreeFingerIsaacSystem::fullClaim(
    const std::vector<std::string> &names) const {
  const auto has = [&](const std::string &n) {
    return std::count(names.begin(), names.end(), task_name_ + "/" + n) == 1;
  };
  if (!has("position") || !has("effort"))
    return false;
  return std::all_of(tf::command_names.begin(), tf::command_names.end(), has);
}
Result OnRobotThreeFingerIsaacSystem::prepare_command_mode_switch(
    const std::vector<std::string> &start, const std::vector<std::string> &) {
  return touchesMotion(start) && !fullClaim(start) ? Result::ERROR : Result::OK;
}
Result OnRobotThreeFingerIsaacSystem::perform_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &end) {
  if (touchesMotion(end)) {
    claimed_ = false;
    stop();
  }
  if (touchesMotion(start)) {
    if (!fullClaim(start)) {
      claimed_ = false;
      stop();
      expose(Clock::now());
      return Result::ERROR;
    }
    retireMotion();
    claimed_ = true;
    stop_handshake_ = false;
  }
  expose(Clock::now());
  return Result::OK;
}

bool OnRobotThreeFingerIsaacSystem::validate(const State &s) const {
  if (s.protocol_version != 1 || s.model != model_ ||
      s.configuration != configuration_ || s.simulation_id.empty() ||
      s.simulation_id.size() > 128 || s.client_id.size() > 128 ||
      s.header.stamp.sec < 0 || s.header.stamp.nanosec >= 1000000000 ||
      !s.sample_sequence || s.sample_sequence > rp::maximum_sequence ||
      s.command_sequence > rp::maximum_sequence ||
      s.applied_request > rp::maximum_sequence ||
      s.rejected_request > rp::maximum_sequence ||
      s.stop_ack > rp::maximum_sequence ||
      s.recovery_request > rp::maximum_sequence || s.motion > State::FAULT ||
      s.recovery_result > static_cast<unsigned>(rp::Result::Aborted) ||
      (s.recovery_reason > static_cast<unsigned>(rp::Code::Cancelled) &&
       s.recovery_reason != 255))
    return false;
  return s.valid && std::isfinite(s.position) && std::isfinite(s.velocity) &&
         std::isfinite(s.minimum_position) &&
         std::isfinite(s.maximum_position) &&
         std::abs(s.minimum_position - geometry_.physicalMinimum()) <=
             tolerance &&
         std::abs(s.maximum_position - geometry_.physicalMaximum()) <=
             tolerance &&
         s.minimum_position < s.maximum_position &&
         s.position >= geometry_.physicalMinimum() - tolerance &&
         s.position <= geometry_.physicalMaximum() + tolerance;
}
void OnRobotThreeFingerIsaacSystem::receive(const State &s) {
  Incoming incoming{s, Clock::now(), validate(s)};
  std::lock_guard<std::mutex> lock(inbox_mutex_);
  if (inbox_.size() == 10)
    inbox_.pop_front();
  inbox_.push_back(std::move(incoming));
}
bool OnRobotThreeFingerIsaacSystem::fresh(Time now) const {
  return active_ && bound_ && sample_valid_ && now >= received_ &&
         now - received_ <= timeout;
}
bool OnRobotThreeFingerIsaacSystem::ready(Time now) const {
  return fresh(now) && peer_.ready && !peer_.faulted && !local_fault_ &&
         peer_.motion != State::FAULT && !recovery_.values[rp::Active];
}
void OnRobotThreeFingerIsaacSystem::retireMotion() {
  if (tf::sequence(extra_[tf::Request]))
    seen_request_ =
        std::max(seen_request_, static_cast<uint64_t>(extra_[tf::Request]));
  command_ = nan();
  effort_ = default_effort_;
}
void OnRobotThreeFingerIsaacSystem::operation(uint8_t op, uint64_t request,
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
  c.protocol_version = 1;
  c.model = model_;
  c.configuration = configuration_;
  c.simulation_id = simulation_;
  c.client_id = client_;
  c.sequence = ++wire_sequence_;
  c.operation = op;
  c.request_sequence = request;
  c.position = position;
  c.state_sequence = source_sequence_;
  if (op == Command::STOP)
    standing_ = standstill_ = false;
  pending_ = c;
  pending_sample_ = source_sequence_;
  pending_since_ = Clock::now();
}
void OnRobotThreeFingerIsaacSystem::stop(uint64_t request) {
  recovered_stop_ = 0;
  retireMotion();
  stop_handshake_ = false;
  stop_required_ = true;
  if (recovery_.values[rp::Active])
    recovery_.finish(rp::Result::Aborted, rp::Code::Cancelled);
  if (!bound_)
    return;
  // Keep the same operation for retries, including internal Stop during a
  // fault.
  if (pending_ && pending_->operation == Command::STOP &&
      (request == 0 || request == pending_->request_sequence)) {
    if (request)
      controller_stop_ = true;
    return;
  }
  controller_stop_ = request != 0;
  // Internal Stop has no controller caller. It still needs a positive peer ID;
  // command_sequence distinguishes it from any earlier Stop using that ID.
  operation(Command::STOP,
            request ? request : std::max(uint64_t{1}, seen_stop_));
}
void OnRobotThreeFingerIsaacSystem::fault(rp::Code code) {
  recovered_stop_ = 0;
  if (!local_fault_) {
    ++failures_;
    fault_code_ = code;
    const char *reason = "invalid simulation state";
    switch (code) {
    case rp::Code::Timeout: reason = "simulation feedback or command acknowledgement timed out"; break;
    case rp::Code::NotConnected: reason = "simulation session changed"; break;
    case rp::Code::Protocol: reason = "simulation feedback did not match the expected protocol or configuration"; break;
    case rp::Code::DeviceFault: reason = "simulation controller reported a fault"; break;
    case rp::Code::InvalidArgument: reason = "invalid command sequence"; break;
    case rp::Code::Transport: reason = "simulation command could not be published"; break;
    default: break;
    }
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_three_finger_isaac_system"),
                 "%s: %s. Restore feedback and request recovery.", model_.c_str(), reason);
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

// Recover the geometry coefficients from the same catalog-backed conversion.
// r(a)^2 = A + B*cos(a); d(diameter)/d(q) = B*sin(offset-q)/r(a).
double OnRobotThreeFingerIsaacSystem::diameterDerivative(double q) const {
  const double r0 = (geometry_.diameter(0) + geometry_.tipDiameter()) / 2;
  const double rpi =
      (geometry_.diameter(std::acos(-1.0)) + geometry_.tipDiameter()) / 2;
  const double b = (r0 * r0 - rpi * rpi) / 2;
  const double a = geometry_.visualOffset() - q;
  const double radius = (geometry_.diameter(a) + geometry_.tipDiameter()) / 2;
  return b * std::sin(a) / radius;
}

void OnRobotThreeFingerIsaacSystem::consume(Time now) {
  std::deque<Incoming> samples;
  {
    std::lock_guard<std::mutex> lock(inbox_mutex_);
    samples.swap(inbox_);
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
      if (!simulation_.empty())
        retired_epochs_.insert(simulation_);
      if (restart)
        fault(rp::Code::NotConnected);
      ++reconnects_;
      simulation_ = s.simulation_id;
      bound_ = sample_valid_ = standing_ = standstill_ = stop_handshake_ =
          false;
      pending_.reset();
      source_sequence_ = 0;
      source_stamp_ = -1;
      applied_ = stopped_ = rejected_ = recovered_stop_ = 0;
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
    q_ = s.position;
    qdot_ = s.velocity;
    diameter_ = geometry_.diameter(geometry_.visualOffset() - q_);
    velocity_ = diameterDerivative(q_) * qdot_;
    if (!std::isfinite(diameter_) || !std::isfinite(velocity_)) {
      sample_valid_ = false;
      fault(rp::Code::Protocol);
      continue;
    }
    if (std::abs(qdot_) <= .02 && s.motion != State::MOVING &&
        s.motion != State::STOPPING) {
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
        bound_ = ever_bound_ = true;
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
      if (op == Command::MOVE) {
        if (s.rejected_request == request) {
          rejected_ = request;
          pending_.reset();
        } else if (s.applied_request == request) {
          applied_ = request;
          pending_.reset();
        }
      } else if (op == Command::STOP && s.stop_ack == request && standstill_) {
        if (controller_stop_)
          stopped_ = request;
        pending_.reset();
        stop_required_ = false;
        stop_handshake_ = true;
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
            recovered_stop_ = stopped_;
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
    if (pending_->operation == Command::BIND && !ever_bound_)
      pending_.reset();
    else {
      pending_.reset();
      fault(rp::Code::Timeout);
    }
  }
}
void OnRobotThreeFingerIsaacSystem::transmit(Time now) {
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
    c.protocol_version = 1;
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
void OnRobotThreeFingerIsaacSystem::recover(Time now) {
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
Result OnRobotThreeFingerIsaacSystem::read(const rclcpp::Time &,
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
Result OnRobotThreeFingerIsaacSystem::write(const rclcpp::Time &,
                                            const rclcpp::Duration &) {
  auto now = Clock::now();
  if (!active_)
    return Result::OK;
  try {
    consume(now);
    now = Clock::now();
    if (!tf::sequence(extra_[tf::Request]) || !tf::sequence(extra_[tf::Stop]) ||
        extra_[tf::Request] < seen_request_ || extra_[tf::Stop] < seen_stop_) {
      fault(rp::Code::InvalidArgument);
    } else if (extra_[tf::Stop] > seen_stop_) {
      seen_stop_ = static_cast<uint64_t>(extra_[tf::Stop]);
      stop(seen_stop_);
    } else {
      recover(now);
      const auto request = static_cast<uint64_t>(extra_[tf::Request]);
      if (request > seen_request_) {
        seen_request_ = request;
        const bool internal = extra_[tf::GripType] == 1;
        const double external =
            command_ - (internal ? 2 * geometry_.tipDiameter() : 0);
        if (!claimed_ || !ready(now) || !stop_handshake_ || pending_ ||
            stop_required_ || extra_[tf::Operation] != 0 ||
            (extra_[tf::GripType] != 0 && !internal) ||
            !std::isfinite(external) ||
            external < geometry_.minimum() - 1e-12 ||
            external > geometry_.maximum() + 1e-12 || !std::isfinite(effort_) ||
            effort_ < 1 || effort_ > 100) {
          rejected_ = request;
          stop();
        } else {
          const double target =
              geometry_.diameterToPhysical(command_, internal);
          // Normalize only inverse-conversion roundoff at an admitted endpoint.
          // Native feedback is always retained exactly as received.
          operation(Command::MOVE, request,
                    std::clamp(target, geometry_.physicalMinimum(),
                               geometry_.physicalMaximum()));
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
void OnRobotThreeFingerIsaacSystem::set(const std::string &resource,
                                        const std::string &name, double value) {
  auto r = states_.find(resource);
  if (r == states_.end())
    return;
  auto i = r->second.find(name);
  if (i != r->second.end())
    i->second = value;
}
void OnRobotThreeFingerIsaacSystem::expose(Time now) {
  const bool valid = fresh(now);
  const auto task = [&](const std::string &name, double v) {
    set(task_name_, name, v);
  };
  const bool busy = valid && (peer_.motion == State::MOVING ||
                              peer_.motion == State::STOPPING);
  task("position", diameter_);
  task("velocity", valid ? velocity_ : nan());
  set(physical_name_, "position", q_);
  set(physical_name_, "velocity", valid ? qdot_ : 0);
  set(physical_name_, "measured_angular_position", valid ? q_ : nan());
  set(physical_name_, "measured_angular_velocity", valid ? qdot_ : nan());
  set(physical_name_, "position_valid", valid);
  set(physical_name_, "velocity_valid", valid);
  task("task_position_valid", valid);
  task("sample_sequence", static_cast<double>(public_sequence_));
  task("sample_age",
       public_sequence_ ? std::chrono::duration<double>(now - received_).count()
                        : nan());
  task("minimum_external_diameter", geometry_.minimum());
  task("maximum_external_diameter", geometry_.maximum());
  task(tf::state_names[tf::InternalDiameter],
       diameter_ + 2 * geometry_.tipDiameter());
  task(tf::state_names[tf::MinimumInternal],
       geometry_.minimum() + 2 * geometry_.tipDiameter());
  task(tf::state_names[tf::MaximumInternal],
       geometry_.maximum() + 2 * geometry_.tipDiameter());
  task(tf::state_names[tf::ForcePercent], nan());
  task(tf::state_names[tf::CalibrationValid], valid);
  task(tf::state_names[tf::Applied], applied_);
  task(tf::state_names[tf::Rejected], rejected_);
  task(tf::state_names[tf::StopAck], stopped_);
  task(tf::state_names[tf::RecoveredStop], recovered_stop_);
  task(tf::state_names[tf::BackendReady], ready(now));
  task(tf::state_names[tf::MoveObstructed],
       valid && peer_.motion == State::OBSTRUCTED);
  for (const auto *name :
       {"effort", "measured_force", "diagnostic_force_percent"})
    task(name, nan());
  for (const auto *name :
       {"force_valid", "grip_detected", "force_grip_detected", "grip_lost",
        "three_finger_grip_supported", "active_mode", "firmware_qualification"})
    task(name, 0);
  task("busy", busy);
  task("faulted", local_fault_);
  task("fault_code", static_cast<double>(fault_code_));
  task("connection_state",
       local_fault_ ? 5 : (valid ? (busy ? 4 : 3) : (active_ ? 2 : 1)));
  task("requested_command_sequence", seen_request_);
  task("failed_cycles", failures_);
  task("reconnects", reconnects_);
  task("diagnostic_status_valid", valid);
  task("diagnostic_sample_sequence", public_sequence_);
  task("diagnostic_age",
       valid ? std::chrono::duration<double>(now - received_).count() : nan());
  task("fault_recovery_command_sequence_ack", recovery_ack_);
  task("fault_recovery_command_admission", recovery_admission_);
  recovery_.values[rp::Ready] =
      active_ && local_fault_ && valid && peer_.recovery_ready && standstill_ &&
      !pending_ && !stop_required_ && !recovery_.values[rp::Active];
  for (size_t i = 0; i < rp::Count; ++i)
    task(rp::names[i], recovery_.values[i]);
}
} // namespace onrobot_gripper_hardware

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotThreeFingerIsaacSystem,
                       hardware_interface::SystemInterface)
