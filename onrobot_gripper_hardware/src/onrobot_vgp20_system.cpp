#include "onrobot_gripper_hardware/onrobot_vgp20_system.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <onrobot_tool_api/vgp20_gripper.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <thread>

namespace onrobot_gripper_hardware {
namespace v = onrobot_gripper_msgs::vgp20;
using Callback = hardware_interface::CallbackReturn;
using Return = hardware_interface::return_type;
namespace {
constexpr double nan = std::numeric_limits<double>::quiet_NaN();
std::string parameter(const hardware_interface::HardwareInfo &info,
                      const char *name, const std::string &fallback) {
  const auto it = info.hardware_parameters.find(name);
  return it == info.hardware_parameters.end() ? fallback : it->second;
}
int integer(const hardware_interface::HardwareInfo &info, const char *name,
            int fallback, int minimum, int maximum) {
  const auto text = parameter(info, name, std::to_string(fallback));
  size_t used = 0;
  const auto value = std::stoi(text, &used);
  if (used != text.size() || value < minimum || value > maximum)
    throw std::invalid_argument(std::string("invalid ") + name);
  return value;
}
template <size_t N>
bool matches(const std::vector<hardware_interface::InterfaceInfo> &actual,
             const std::array<const char *, N> &expected) {
  std::set<std::string> names;
  for (const auto &entry : actual)
    names.insert(entry.name);
  return actual.size() == N &&
         names == std::set<std::string>(expected.begin(), expected.end());
}
} // namespace

struct OnRobotVgp20System::Worker {
  std::mutex mutex;
  // Lifecycle shutdown waits for an admitted SDK operation before revoking
  // ownership. This separate lock never blocks the manager's state copies.
  std::mutex dispatch_mutex;
  std::condition_variable wake;
  std::thread thread;
  bool running{false}, owner{false}, command_inflight{false}, pending{false};
  bool recovery_inflight{false};
  onrobot::ModbusConfig connection;
  std::chrono::milliseconds period{50}, stale{500};
  std::array<double, v::states.size()> image{};
  std::array<double, v::commands.size()> request{};
  uint64_t seen_command{0}, seen_recovery{0}, recovery{0};

  Worker() {
    for (size_t i = 0; i <= v::QuickChangerFault; ++i)
      image[i] = nan;
  }
  ~Worker() { stop(); }
  // Called under mutex. Only a sequence beyond the worker's admission cursor
  // is known never to have entered an SDK write.
  void rejectUnconsumed(double exported) {
    if (v::sequence(exported) && exported > seen_command) {
      seen_command = static_cast<uint64_t>(exported);
      image[v::Rejected] = exported;
      if (image[v::Faulted] == 0)
        image[v::Error] = static_cast<double>(onrobot::ErrorCode::Cancelled);
    }
  }
  void stop(double exported = 0) {
    {
      std::lock_guard<std::mutex> dispatch(dispatch_mutex);
      std::lock_guard<std::mutex> lock(mutex);
      if (pending)
        image[v::Rejected] = request[v::Sequence];
      if (owner)
        rejectUnconsumed(exported);
      running = owner = pending = false;
      recovery = 0;
    }
    wake.notify_all();
    if (thread.joinable())
      thread.join();
  }
  void failed(const onrobot::DeviceError &error, double rejected = 0,
              uint64_t recover = 0) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      image[v::Connected] = image[v::Valid] = 0;
      image[v::Faulted] = 1;
      image[v::Error] = static_cast<double>(error.code());
      if (pending)
        image[v::Rejected] = request[v::Sequence];
      if (rejected)
        image[v::Rejected] = rejected;
      if (recover) {
        image[v::Recovery] = recover;
        image[v::RecoverySuccess] = 0;
      }
      pending = false;
    }
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_vgp20_system"),
                 "%s; vacuum is not automatically released. Restore "
                 "communication and request recovery",
                 error.what());
  }
  void observe(const onrobot::Vgp20State &state, double before_write = 0,
               uint64_t recover = 0) {
    std::lock_guard<std::mutex> lock(mutex);
    for (size_t i = 0; i < 4; ++i) {
      image[v::VacuumA + i] = state.channels[i].vacuum_percent;
      image[v::GripA + i] = static_cast<double>(state.channels[i].grip);
      image[v::ReleaseA + i] = static_cast<double>(state.channels[i].release);
    }
    image[v::PumpCurrent] = state.pump_current_a;
    image[v::ElectronicsCurrent] = state.electronics_current_a;
    image[v::Voltage24] = state.voltage_24v_v;
    image[v::Voltage5] = state.voltage_5v_v;
    image[v::Temperature] = state.temperature_c;
    image[v::Busy] = state.busy;
    image[v::SupplyFault] = state.supply_fault;
    image[v::QuickChangerFault] = state.quick_changer_fault;
    image[v::Valid] = image[v::Connected] = 1;
    ++image[v::Sample];
    image[v::ReceivedAt] =
        std::chrono::duration<double>(state.received_at.time_since_epoch()).count();
    const bool fresh = v::response_age(image[v::ReceivedAt]) <=
                       std::chrono::duration<double>(stale).count();
    const bool healthy = fresh && !state.supply_fault && !state.quick_changer_fault;
    if (!healthy) {
      if (!fresh)
        image[v::Valid] = 0;
      image[v::Faulted] = 1;
      image[v::Error] = static_cast<double>(fresh ? onrobot::ErrorCode::DeviceFault
                                                : onrobot::ErrorCode::Timeout);
      if (pending)
        image[v::Rejected] = request[v::Sequence];
      if (before_write)
        image[v::Rejected] = before_write;
      pending = false;
    }
    if (recover) {
      if (healthy)
        image[v::Faulted] = image[v::Error] = 0;
      image[v::Recovery] = recover;
      image[v::RecoverySuccess] = healthy;
      recovery_inflight = false;
    }
  }
  void run() {
    std::unique_ptr<onrobot::Vgp20Gripper> tool;
    bool initial;
    {
      std::lock_guard<std::mutex> lock(mutex);
      initial = image[v::Faulted] != 1;
    }
    while (true) {
      std::array<double, v::commands.size()> command{};
      bool send = false;
      bool write_started = false;
      uint64_t recover = 0;
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!running)
          break;
        recover = recovery;
        recovery = 0;
        recovery_inflight = recover != 0;
        if (pending && !v::live_deadline(request[v::Deadline])) {
          image[v::Rejected] = request[v::Sequence];
          pending = false;
          image[v::Error] = static_cast<double>(onrobot::ErrorCode::Cancelled);
        }
        send = owner && pending && !recover && image[v::Faulted] == 0;
        if (send)
          command = request;
        pending = false;
        command_inflight = send;
      }
      try {
        if (initial || recover) {
          std::lock_guard<std::mutex> dispatch(dispatch_mutex);
          {
            std::lock_guard<std::mutex> lock(mutex);
            if (!running || (recover && !owner))
              break;
          }
          tool.reset();
          tool = std::make_unique<onrobot::Vgp20Gripper>(connection);
          observe(tool->state(), 0, recover);
          RCLCPP_INFO(rclcpp::get_logger("onrobot_vgp20_system"),
                      "Connected vacuum gripper, firmware %s; existing vacuum "
                      "unchanged",
                      tool->firmware().c_str());
        } else if (tool) {
          if (send) {
            // Re-read before a write. A queued request must not outlive its
            // owner, deadline, or the device state under which it was accepted.
            observe(tool->state(), command[v::Sequence]);
            // The gate orders the final admission check and SDK call before
            // shutdown. A successful owner transfer cannot cross this work.
          }
          if (send) {
            std::lock_guard<std::mutex> dispatch(dispatch_mutex);
            {
              std::lock_guard<std::mutex> lock(mutex);
              const auto age = v::response_age(image[v::ReceivedAt]);
              if (!running || !owner || recovery || image[v::Faulted] != 0 ||
                  image[v::Valid] != 1 || age >= v::feedback_timeout_s ||
                  age > std::chrono::duration<double>(stale).count() ||
                  (command[v::Mode] == 2 && image[v::Busy] != 0) ||
                  !v::live_deadline(command[v::Deadline])) {
                image[v::Rejected] = command[v::Sequence];
                if (image[v::Faulted] == 0)
                  image[v::Error] =
                      static_cast<double>(onrobot::ErrorCode::Cancelled);
                send = false;
              }
            }
            if (send) {
              const onrobot::Vgp20Command next{
                  static_cast<onrobot::Vgp20Mode>(
                      static_cast<int>(command[v::Mode])),
                  command[v::Target], command[v::Require] == 1};
              write_started = true;
              if (command[v::Channel] == 4)
                tool->commandAll({next, next, next, next});
              else
                tool->command(static_cast<onrobot::Vgp20Channel>(
                                  static_cast<int>(command[v::Channel])),
                              next);
              std::lock_guard<std::mutex> lock(mutex);
              image[v::Applied] = command[v::Sequence];
              // Once the acknowledgement is visible, accept the next intent
              // even if the following telemetry read has not finished yet.
              command_inflight = false;
            }
          }
          observe(tool->state());
        }
      } catch (const onrobot::DeviceError &error) {
        tool.reset();
        failed(error, send && !write_started ? command[v::Sequence] : 0, recover);
      } catch (const std::exception &error) {
        tool.reset();
        failed(
            onrobot::DeviceError(onrobot::ErrorCode::Transport, error.what()),
            send && !write_started ? command[v::Sequence] : 0, recover);
      }
      initial = false;
      std::unique_lock<std::mutex> lock(mutex);
      command_inflight = false;
      recovery_inflight = false;
      wake.notify_all();
      wake.wait_for(lock, period,
                    [&] { return !running || pending || recovery; });
    }
    std::lock_guard<std::mutex> lock(mutex);
    command_inflight = false;
    recovery_inflight = false;
    image[v::Connected] = image[v::Valid] = 0;
    wake.notify_all();
  }
};

OnRobotVgp20System::OnRobotVgp20System()
    : worker_(std::make_unique<Worker>()) {}
OnRobotVgp20System::~OnRobotVgp20System() = default;
Callback OnRobotVgp20System::on_init(
    const hardware_interface::HardwareComponentInterfaceParams &params) {
  if (SystemInterface::on_init(params) != Callback::SUCCESS)
    return Callback::ERROR;
  try {
    const auto &info = params.hardware_info;
    if (info.gpios.size() != 1 || !info.joints.empty() ||
        !info.sensors.empty() ||
        !matches(info.gpios[0].command_interfaces, v::commands) ||
        !matches(info.gpios[0].state_interfaces, v::states))
      throw std::invalid_argument("vacuum hardware requires one complete GPIO "
                                  "resource and no actuated joints");
    resource_ = info.gpios[0].name;
    if (resource_.empty())
      throw std::invalid_argument("empty vacuum resource");
    if (parameter(info, "model", "vgp20") != "vgp20")
      throw std::invalid_argument("model must be vgp20");
    const auto slave = static_cast<onrobot::ModbusSlaveId>(
        integer(info, "slave_id", 65, 65, 67));
    const int timeout = integer(info, "timeout_ms", 250, 10, 2000);
    const onrobot::Timeout timeouts{timeout, timeout, timeout};
    const auto transport = parameter(info, "transport", "tcp");
    if (transport == "tcp") {
      const auto host = parameter(info, "host", "192.168.1.1");
      if (host.empty())
        throw std::invalid_argument("empty TCP host");
      worker_->connection = onrobot::tcp(
          host, integer(info, "port", 502, 1, 65535), slave, timeouts);
    } else
      throw std::invalid_argument("VGP20 supports Compute Box TCP only");
    worker_->period = std::chrono::milliseconds(
        integer(info, "poll_period_ms", 50, 10, 1000));
    worker_->stale = std::chrono::milliseconds(
        integer(info, "state_timeout_ms", 500, 20, 5000));
    if (worker_->stale <= worker_->period)
      throw std::invalid_argument("state timeout must exceed poll period");
    states_ = worker_->image;
    return Callback::SUCCESS;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_vgp20_system"),
                 "Invalid vacuum configuration: %s", error.what());
    return Callback::ERROR;
  }
}
std::vector<hardware_interface::StateInterface>
OnRobotVgp20System::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  for (size_t i = 0; i < states_.size(); ++i)
    result.emplace_back(resource_, v::states[i], &states_[i]);
  return result;
}
std::vector<hardware_interface::CommandInterface>
OnRobotVgp20System::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  for (size_t i = 0; i < commands_.size(); ++i)
    result.emplace_back(resource_, v::commands[i], &commands_[i]);
  return result;
}
Callback OnRobotVgp20System::on_activate(const rclcpp_lifecycle::State &) {
  worker_->stop(commands_[v::Sequence]);
  commands_.fill(0);
  {
    std::lock_guard<std::mutex> lock(worker_->mutex);
    worker_->image[v::Connected] = worker_->image[v::Valid] = 0;
    worker_->image[v::ReceivedAt] = 0;
    states_ = worker_->image;
    worker_->running = true;
  }
  worker_->thread = std::thread([this] { worker_->run(); });
  return Callback::SUCCESS;
}
Callback OnRobotVgp20System::on_deactivate(const rclcpp_lifecycle::State &) {
  worker_->stop(commands_[v::Sequence]);
  return Callback::SUCCESS;
}
Callback OnRobotVgp20System::on_error(const rclcpp_lifecycle::State &s) {
  return on_deactivate(s);
}
Callback OnRobotVgp20System::on_shutdown(const rclcpp_lifecycle::State &s) {
  return on_deactivate(s);
}

Return OnRobotVgp20System::prepare_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &stop) {
  for (const auto *list : {&start, &stop}) {
    size_t count = 0;
    for (const auto name : v::commands) {
      const auto occurrences =
          std::count(list->begin(), list->end(), resource_ + "/" + name);
      if (occurrences > 1)
        return Return::ERROR;
      count += occurrences;
    }
    if (count != 0 && count != v::commands.size())
      return Return::ERROR;
  }
  return Return::OK;
}
Return OnRobotVgp20System::perform_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &stop) {
  if (prepare_command_mode_switch(start, stop) != Return::OK)
    return Return::ERROR;
  const auto key = resource_ + "/command_sequence";
  // Only bounded state copies hold this lock. Device I/O, logging and joins
  // run outside it; a healthy controller switch must not fail on a read race.
  std::lock_guard<std::mutex> lock(worker_->mutex);
  if (std::find(stop.begin(), stop.end(), key) != stop.end()) {
    // A write already sent to the device must finish before its owner changes.
    // Refuse a busy switch immediately; the caller can retry after
    // acknowledgement.
    if (worker_->command_inflight || worker_->recovery_inflight)
      return Return::ERROR;
    worker_->owner = false;
    if (worker_->pending)
      worker_->image[v::Rejected] = worker_->request[v::Sequence];
    worker_->rejectUnconsumed(commands_[v::Sequence]);
    worker_->pending = false;
    worker_->recovery = 0;
  }
  if (std::find(start.begin(), start.end(), key) != start.end()) {
    if (worker_->owner)
      return Return::ERROR;
    worker_->owner = true;
    worker_->pending = false;
    if (v::sequence(commands_[v::Sequence]))
      worker_->seen_command = std::max(
          worker_->seen_command, static_cast<uint64_t>(commands_[v::Sequence]));
    commands_.fill(0);
  }
  return Return::OK;
}
Return OnRobotVgp20System::read(const rclcpp::Time &,
                                const rclcpp::Duration &) {
  std::unique_lock<std::mutex> lock(worker_->mutex, std::try_to_lock);
  if (lock.owns_lock()) {
    if (worker_->owner && worker_->image[v::Faulted] == 1)
      worker_->rejectUnconsumed(commands_[v::Sequence]);
    states_ = worker_->image;
    states_[v::Owner] = worker_->owner;
  }
  if (v::response_age(states_[v::ReceivedAt]) >
      std::chrono::duration<double>(worker_->stale).count())
    states_[v::Valid] = 0;
  if (states_[v::Valid] != 1)
    for (size_t i = 0; i <= v::QuickChangerFault; ++i)
      states_[i] = nan;
  return Return::OK;
}
Return OnRobotVgp20System::write(const rclcpp::Time &,
                                 const rclcpp::Duration &) {
  std::unique_lock<std::mutex> lock(worker_->mutex, std::try_to_lock);
  if (!lock.owns_lock() || !worker_->owner)
    return Return::OK;
  const auto recovery = commands_[v::Recover];
  if (v::sequence(recovery) && recovery > worker_->seen_recovery) {
    worker_->seen_recovery = static_cast<uint64_t>(recovery);
    if (worker_->image[v::Faulted] == 1) {
      worker_->recovery = worker_->seen_recovery;
      if (worker_->pending)
        worker_->image[v::Rejected] = worker_->request[v::Sequence];
      worker_->pending = false;
      worker_->rejectUnconsumed(commands_[v::Sequence]);
      worker_->wake.notify_all();
    } else {
      worker_->image[v::Recovery] = recovery;
      worker_->image[v::RecoverySuccess] = 0;
    }
  }
  const auto sequence = commands_[v::Sequence];
  if (!v::sequence(sequence) || sequence <= worker_->seen_command)
    return Return::OK;
  worker_->seen_command = static_cast<uint64_t>(sequence);
  if (!v::live_deadline(commands_[v::Deadline])) {
    worker_->image[v::Rejected] = sequence;
    if (worker_->image[v::Faulted] == 0)
      worker_->image[v::Error] =
          static_cast<double>(onrobot::ErrorCode::Cancelled);
    return Return::OK;
  }
  const auto age = v::response_age(worker_->image[v::ReceivedAt]);
  if (!v::request(commands_[v::Channel], commands_[v::Mode],
                  commands_[v::Target], commands_[v::Require]) ||
      worker_->image[v::Faulted] != 0 || worker_->image[v::Connected] != 1 ||
      age >= v::feedback_timeout_s ||
      age > std::chrono::duration<double>(worker_->stale).count() || worker_->recovery ||
      worker_->pending || worker_->command_inflight ||
      worker_->recovery_inflight ||
      (commands_[v::Mode] == 2 && worker_->image[v::Busy] != 0)) {
    worker_->image[v::Rejected] = sequence;
    if (worker_->image[v::Faulted] == 0)
      worker_->image[v::Error] =
          static_cast<double>(onrobot::ErrorCode::InvalidArgument);
  } else {
    worker_->request = commands_;
    worker_->pending = true;
    worker_->image[v::Error] = 0;
    worker_->wake.notify_all();
  }
  return Return::OK;
}
} // namespace onrobot_gripper_hardware
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotVgp20System,
                       hardware_interface::SystemInterface)
