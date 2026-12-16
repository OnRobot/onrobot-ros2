// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <array>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include <builtin_interfaces/msg/time.hpp>
#include <onrobot_tool_api/rg2ft_gripper.hpp>

namespace onrobot_rg2ft_sensor
{
struct Config
{
  std::string host;
  int port, poll_period_ms, publish_period_ms, freshness_timeout_ms;
  int response_stale_timeout_ms, connect_timeout_ms, read_timeout_ms;
  bool enable_sensor_settings{false};
};

struct WrenchUpdate
{
  std::array<double, 3> force_n, torque_nm;
  builtin_interfaces::msg::Time received_time;
  std::chrono::steady_clock::time_point accepted_at;
  uint64_t count;
};

struct Snapshot
{
  onrobot::Rg2FtState state;
  builtin_interfaces::msg::Time received_time;
  bool received_time_available{false};
  bool available{false};
  bool connected{false};
  bool fault{false};
  std::string fault_reason;
  uint64_t response_sequence{0};
  std::array<uint64_t, 4> updates{};
  // Retain values and receipt time together even if ROS skips complete responses.
  std::array<std::optional<WrenchUpdate>, 2> wrenches;
  bool settings_in_progress{false};
  bool settings_fault{false};
  std::string settings_outcome{"none"};
  std::array<bool, 2> force_torque_fenced{};
  void fence_force_torque();
  void observe(onrobot::Rg2FtState next, builtin_interfaces::msg::Time received);
};

struct SettingsResult
{
  bool success;
  std::string message;
};

// Only the worker owns the SDK object. Snapshot synchronization never covers I/O.
class Collector
{
public:
  using RosClock = std::function<builtin_interfaces::msg::Time()>;
  Collector(Config config, RosClock clock);
  ~Collector();
  void start();
  void request_stop();  // Nonblocking; safe for shutdown callbacks.
  void join();          // Call outside executor callbacks.
  void try_snapshot(Snapshot & retained);
  // Empty means admitted. A rejection performs no device I/O.
  std::string request_settings(bool zero);
  std::optional<SettingsResult> take_settings_result();

private:
  void run();
  std::string readiness(bool pending = false) const;  // mutex_ held; no I/O.
  void reject_pending(const std::string & reason);  // mutex_ held.
  const Config config_;
  const RosClock clock_;
  bool stopping_{false};
  std::mutex mutex_;
  std::condition_variable wake_;
  Snapshot snapshot_;
  std::optional<bool> pending_settings_;
  std::optional<SettingsResult> settings_result_;
  std::thread worker_;
};
}  // namespace onrobot_rg2ft_sensor
