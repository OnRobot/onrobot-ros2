#include "onrobot_gripper_hardware/onrobot_vacuum_system.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <limits>
#include <mutex>
#include <onrobot_tool_api/vacuum_gripper.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <thread>

namespace onrobot_gripper_hardware {
namespace v = onrobot_gripper_msgs::vacuum;
using Clock = std::chrono::steady_clock;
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

struct OnRobotVacuumSystem::Worker {
  std::mutex mutex;
  std::condition_variable wake;
  std::thread thread;
  bool running{false}, owner{false}, command_inflight{false}, pending{false};
  onrobot::Model model{onrobot::Model::VG10};
  onrobot::ModbusConfig connection;
  std::chrono::milliseconds period{50}, stale{500};
  std::array<double, v::states.size()> image{};
  std::array<double, v::commands.size()> request{};
  uint64_t seen_command{0}, seen_recovery{0}, recovery{0};
  Clock::time_point received{};

  Worker() {
    for (size_t i = 0; i <= v::PumpSpeed; ++i)
      image[i] = nan;
  }
  ~Worker() { stop(); }
  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      running = owner = pending = false;
      recovery = 0;
    }
    wake.notify_all();
    if (thread.joinable())
      thread.join();
  }
  void failed(const onrobot::DeviceError &error) {
    std::lock_guard<std::mutex> lock(mutex);
    image[v::Connected] = image[v::Valid] = 0;
    image[v::Faulted] = 1;
    image[v::Error] = static_cast<double>(error.code());
    pending = false;
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_vacuum_system"),
                 "%s; vacuum is not automatically released. Restore "
                 "communication and request recovery",
                 error.what());
  }
  void observe(const onrobot::VacuumState &state) {
    std::lock_guard<std::mutex> lock(mutex);
    image[v::VacuumA] = state.vacuum_percent[0];
    image[v::VacuumB] = state.vacuum_percent[1];
    image[v::Current] = state.current_24v_a;
    image[v::Voltage24] = state.voltage_24v_v;
    image[v::Voltage5] = state.voltage_5v_v;
    image[v::Temperature] = state.temperature_c;
    image[v::PumpSpeed] = state.pump_speed_rpm;
    image[v::Valid] = image[v::Connected] = 1;
    ++image[v::Sample];
    received = Clock::now();
  }
  void run() {
    std::unique_ptr<onrobot::VacuumGripper> tool;
    bool initial;
    {
      std::lock_guard<std::mutex> lock(mutex);
      initial = image[v::Faulted] != 1;
    }
    while (true) {
      std::array<double, v::commands.size()> command{};
      bool send = false;
      uint64_t recover = 0;
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!running)
          break;
        recover = recovery;
        recovery = 0;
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
          tool.reset();
          tool = std::make_unique<onrobot::VacuumGripper>(model, connection);
          observe(tool->state());
          {
            std::lock_guard<std::mutex> lock(mutex);
            image[v::Faulted] = image[v::Error] = 0;
            if (recover) {
              image[v::Recovery] = recover;
              image[v::RecoverySuccess] = 1;
            }
          }
          RCLCPP_INFO(rclcpp::get_logger("onrobot_vacuum_system"),
                      "Connected vacuum gripper, firmware %s; existing vacuum "
                      "unchanged",
                      tool->firmware().c_str());
        } else if (tool) {
          if (send && !v::live_deadline(command[v::Deadline])) {
            std::lock_guard<std::mutex> lock(mutex);
            image[v::Rejected] = command[v::Sequence];
            image[v::Error] =
                static_cast<double>(onrobot::ErrorCode::Cancelled);
            send = false;
          }
          if (send) {
            const onrobot::VacuumCommand next{
                static_cast<onrobot::VacuumMode>(
                    static_cast<int>(command[v::Mode])),
                command[v::Target]};
            if (command[v::Channel] == 2)
              tool->commandBoth({next, next});
            else
              tool->command(static_cast<onrobot::VacuumChannel>(
                                static_cast<int>(command[v::Channel])),
                            next);
            std::lock_guard<std::mutex> lock(mutex);
            image[v::Applied] = command[v::Sequence];
          }
          observe(tool->state());
        }
      } catch (const onrobot::DeviceError &error) {
        tool.reset();
        failed(error);
        if (recover) {
          std::lock_guard<std::mutex> lock(mutex);
          image[v::Recovery] = recover;
          image[v::RecoverySuccess] = 0;
        }
      } catch (const std::exception &error) {
        tool.reset();
        failed(
            onrobot::DeviceError(onrobot::ErrorCode::Transport, error.what()));
        if (recover) {
          std::lock_guard<std::mutex> lock(mutex);
          image[v::Recovery] = recover;
          image[v::RecoverySuccess] = 0;
        }
      }
      initial = false;
      std::unique_lock<std::mutex> lock(mutex);
      command_inflight = false;
      wake.notify_all();
      wake.wait_for(lock, period,
                    [&] { return !running || pending || recovery; });
    }
    std::lock_guard<std::mutex> lock(mutex);
    command_inflight = false;
    image[v::Connected] = image[v::Valid] = 0;
    wake.notify_all();
  }
};

OnRobotVacuumSystem::OnRobotVacuumSystem()
    : worker_(std::make_unique<Worker>()) {}
OnRobotVacuumSystem::~OnRobotVacuumSystem() = default;
Callback OnRobotVacuumSystem::on_init(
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
    const auto model = parameter(info, "model", "vg10");
    if (model != "vg10" && model != "vgc10")
      throw std::invalid_argument("model must be vg10 or vgc10");
    worker_->model =
        model == "vg10" ? onrobot::Model::VG10 : onrobot::Model::VGC10;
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
    } else if (transport == "rtu") {
      const auto device = parameter(info, "serial_device", "/dev/ttyUSB0");
      const int baud = integer(info, "baud_rate", 115200, 115200, 1000000);
      if (device.empty() || (baud != 115200 && baud != 1000000))
        throw std::invalid_argument("invalid RTU device or baud rate");
      worker_->connection = onrobot::rtu(
          device, static_cast<onrobot::ModbusBaudRate>(baud), slave, timeouts);
    } else
      throw std::invalid_argument("transport must be tcp or rtu");
    worker_->period = std::chrono::milliseconds(
        integer(info, "poll_period_ms", 50, 10, 1000));
    worker_->stale = std::chrono::milliseconds(
        integer(info, "state_timeout_ms", 500, 20, 5000));
    if (worker_->stale <= worker_->period)
      throw std::invalid_argument("state timeout must exceed poll period");
    states_ = worker_->image;
    return Callback::SUCCESS;
  } catch (const std::exception &error) {
    RCLCPP_ERROR(rclcpp::get_logger("onrobot_vacuum_system"),
                 "Invalid vacuum configuration: %s", error.what());
    return Callback::ERROR;
  }
}
std::vector<hardware_interface::StateInterface>
OnRobotVacuumSystem::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  for (size_t i = 0; i < states_.size(); ++i)
    result.emplace_back(resource_, v::states[i], &states_[i]);
  return result;
}
std::vector<hardware_interface::CommandInterface>
OnRobotVacuumSystem::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  for (size_t i = 0; i < commands_.size(); ++i)
    result.emplace_back(resource_, v::commands[i], &commands_[i]);
  return result;
}
Callback OnRobotVacuumSystem::on_activate(const rclcpp_lifecycle::State &) {
  worker_->stop();
  commands_.fill(0);
  {
    std::lock_guard<std::mutex> lock(worker_->mutex);
    worker_->image[v::Connected] = worker_->image[v::Valid] = 0;
    worker_->received = {};
    received_ = {};
    states_ = worker_->image;
    worker_->running = true;
  }
  worker_->thread = std::thread([this] { worker_->run(); });
  return Callback::SUCCESS;
}
Callback OnRobotVacuumSystem::on_deactivate(const rclcpp_lifecycle::State &) {
  worker_->stop();
  return Callback::SUCCESS;
}
Callback OnRobotVacuumSystem::on_error(const rclcpp_lifecycle::State &s) {
  return on_deactivate(s);
}
Callback OnRobotVacuumSystem::on_shutdown(const rclcpp_lifecycle::State &s) {
  return on_deactivate(s);
}

Return OnRobotVacuumSystem::prepare_command_mode_switch(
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
Return OnRobotVacuumSystem::perform_command_mode_switch(
    const std::vector<std::string> &start,
    const std::vector<std::string> &stop) {
  if (prepare_command_mode_switch(start, stop) != Return::OK)
    return Return::ERROR;
  const auto key = resource_ + "/command_sequence";
  std::unique_lock<std::mutex> lock(worker_->mutex, std::try_to_lock);
  if (!lock.owns_lock())
    return Return::ERROR;
  if (std::find(stop.begin(), stop.end(), key) != stop.end()) {
    // A write already sent to the device must finish before its owner changes.
    // Refuse a busy switch immediately; the caller can retry after
    // acknowledgement.
    if (worker_->command_inflight)
      return Return::ERROR;
    worker_->owner = false;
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
Return OnRobotVacuumSystem::read(const rclcpp::Time &,
                                 const rclcpp::Duration &) {
  std::unique_lock<std::mutex> lock(worker_->mutex, std::try_to_lock);
  if (lock.owns_lock()) {
    states_ = worker_->image;
    states_[v::Owner] = worker_->owner;
    received_ = worker_->received;
  }
  states_[v::Age] =
      received_ == Clock::time_point{}
          ? std::numeric_limits<double>::infinity()
          : std::chrono::duration<double>(Clock::now() - received_).count();
  if (states_[v::Age] > std::chrono::duration<double>(worker_->stale).count() ||
      states_[v::Faulted] != 0)
    states_[v::Valid] = 0;
  if (states_[v::Valid] != 1)
    for (size_t i = 0; i <= v::PumpSpeed; ++i)
      states_[i] = nan;
  return Return::OK;
}
Return OnRobotVacuumSystem::write(const rclcpp::Time &,
                                  const rclcpp::Duration &) {
  std::unique_lock<std::mutex> lock(worker_->mutex, std::try_to_lock);
  if (!lock.owns_lock() || !worker_->owner)
    return Return::OK;
  const auto recovery = commands_[v::Recover];
  if (v::sequence(recovery) && recovery > worker_->seen_recovery) {
    worker_->seen_recovery = static_cast<uint64_t>(recovery);
    if (worker_->image[v::Faulted] == 1) {
      worker_->recovery = worker_->seen_recovery;
      worker_->pending = false;
      if (v::sequence(commands_[v::Sequence]))
        worker_->seen_command =
            std::max(worker_->seen_command,
                     static_cast<uint64_t>(commands_[v::Sequence]));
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
  if (!v::request(commands_[v::Channel], commands_[v::Mode],
                  commands_[v::Target]) ||
      worker_->image[v::Faulted] != 0 || worker_->image[v::Connected] != 1 ||
      Clock::now() - worker_->received > worker_->stale || worker_->recovery ||
      worker_->pending) {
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
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_hardware::OnRobotVacuumSystem,
                       hardware_interface::SystemInterface)
