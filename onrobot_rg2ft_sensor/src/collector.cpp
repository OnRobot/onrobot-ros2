// SPDX-License-Identifier: BSD-3-Clause
#include "collector.hpp"
#include <algorithm>
#include <cmath>
#include <utility>

namespace onrobot_rg2ft_sensor
{
namespace
{
std::string describe(onrobot::ErrorCode code)
{
  // SDK exception text can contain transport implementation details.
  switch (code) {
    case onrobot::ErrorCode::Timeout: return "Device response timed out; restart collector";
    case onrobot::ErrorCode::Protocol: return "Identity or response validation failed; restart collector";
    case onrobot::ErrorCode::Transport: return "Device transport failed; restart collector";
    case onrobot::ErrorCode::NotConnected: return "Device disconnected; restart collector";
    default: return "Device operation failed; check configuration and restart collector";
  }
}
bool accepted(const onrobot::Rg2FtSensorFreshness & freshness, bool valid)
{
  using O = onrobot::Rg2FtTokenObservation;
  return valid && freshness.recent_update &&
    (freshness.observation == O::Advanced || freshness.observation == O::Wrapped);
}
bool finite(const onrobot::Rg2FtForceTorqueReading & reading)
{
  const auto valid = [](double value) {return std::isfinite(value);};
  return std::all_of(reading.force_n.begin(), reading.force_n.end(), valid) &&
    std::all_of(reading.torque_nm.begin(), reading.torque_nm.end(), valid);
}
}  // namespace

void Snapshot::fence_force_torque()
{
  force_torque_fenced.fill(true);
  for (auto & wrench : wrenches) {wrench.reset();}
}

void Snapshot::observe(onrobot::Rg2FtState next, builtin_interfaces::msg::Time received)
{
  state = std::move(next);
  received_time = received;
  received_time_available = received.sec != 0 || received.nanosec != 0;
  available = true;
  ++response_sequence;
  const std::array<const onrobot::Rg2FtForceTorqueReading *, 2> readings = {
    &state.left.force_torque, &state.right.force_torque};
  for (size_t i = 0; i < readings.size(); ++i) {
    const auto & reading = *readings[i];
    const bool updated = accepted(reading.freshness, reading.valid);
    updates[i] += updated;
    if (updated && finite(reading) && !settings_in_progress) {force_torque_fenced[i] = false;}
    const bool usable = reading.usable() && finite(reading) &&
      !settings_in_progress && !force_torque_fenced[i];
    // Invalid observations discard pending data. An unchanged recovery cannot
    // revive it, and an unavailable clock must never relabel an earlier update.
    if (!usable || updated) {wrenches[i].reset();}
    if (updated && usable && received_time_available && reading.freshness.last_update_at) {
      wrenches[i] = WrenchUpdate{reading.force_n, reading.torque_nm, received,
        *reading.freshness.last_update_at, updates[i]};
    }
  }
  updates[2] += accepted(state.left.proximity.freshness, state.left.proximity.valid);
  updates[3] += accepted(state.right.proximity.freshness, state.right.proximity.valid);
}

Collector::Collector(Config config, RosClock clock)
: config_(std::move(config)), clock_(std::move(clock)) {}
Collector::~Collector() {request_stop(); join();}
void Collector::start() {worker_ = std::thread(&Collector::run, this);}
void Collector::request_stop()
{
  // The same mutex as wait_for prevents a notification being lost at sleep entry.
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
    reject_pending("Collector is shutting down; no settings write sent");
  }
  wake_.notify_all();
}
void Collector::join() {if (worker_.joinable()) {worker_.join();}}
void Collector::try_snapshot(Snapshot & retained)
{
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock()) {retained = snapshot_;}
}
std::string Collector::readiness(bool pending) const
{
  if (stopping_) {return "Collector is shutting down";}
  if (snapshot_.fault || snapshot_.settings_fault) {return "Collector fault is latched; restart collector";}
  if (!snapshot_.available || !snapshot_.connected) {return "Collector is not ready";}
  const auto now = std::chrono::steady_clock::now();
  if (now - snapshot_.state.received_at >=
    std::chrono::milliseconds(config_.response_stale_timeout_ms) ||
    !std::isfinite(snapshot_.state.native_width_mm))
  {
    return "Mechanical state is stale or invalid";
  }
  if (snapshot_.state.busy) {return "Device is busy";}
  if (snapshot_.state.grip_detected) {return "Device reports a grip; unload before changing sensor settings";}
  if (!pending && (snapshot_.force_torque_fenced[0] || snapshot_.force_torque_fenced[1])) {
    return "Both force/torque channels need new updates after sensor settings";
  }
  for (const auto * reading : {&snapshot_.state.left.force_torque, &snapshot_.state.right.force_torque}) {
    if (!reading->usable() || !finite(*reading) || !reading->freshness.last_update_at ||
      now - *reading->freshness.last_update_at >=
      std::chrono::milliseconds(config_.freshness_timeout_ms))
    {
      return "Both force/torque channels need healthy fresh updates";
    }
  }
  return {};
}
std::string Collector::request_settings(bool zero)
{
  if (!config_.enable_sensor_settings) {return "Sensor settings are disabled; no settings write sent";}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (snapshot_.settings_in_progress || settings_result_) {
      return "Another sensor settings request is pending or running; no settings write sent";
    }
    const auto reason = readiness();
    if (!reason.empty()) {return reason + "; no settings write sent";}
    // Fence immediately, including a normal read already in flight. The worker
    // rechecks readiness before starting the SDK operation under this same lock.
    snapshot_.fence_force_torque();
    snapshot_.settings_in_progress = true;
    snapshot_.settings_outcome = "pending";
    pending_settings_ = zero;
  }
  wake_.notify_all();
  return {};
}
std::optional<SettingsResult> Collector::take_settings_result()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(settings_result_, std::nullopt);
}
void Collector::reject_pending(const std::string & reason)
{
  if (!pending_settings_) {return;}
  pending_settings_.reset();
  snapshot_.settings_in_progress = false;
  snapshot_.settings_outcome = reason;
  settings_result_ = SettingsResult{false, reason};
}
void Collector::run()
{
  try {
    {std::lock_guard<std::mutex> lock(mutex_); if (stopping_) {return;}}
    onrobot::Rg2FtGripper device(onrobot::tcp(
      config_.host, static_cast<uint16_t>(config_.port), onrobot::ModbusSlaveId::Single,
      {config_.connect_timeout_ms, config_.read_timeout_ms, config_.read_timeout_ms}));
    device.setFreshnessTimeout(std::chrono::milliseconds(config_.freshness_timeout_ms));
    {std::lock_guard<std::mutex> lock(mutex_); snapshot_.connected = true;}
    for (;;) {
      std::optional<bool> operation;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_) {break;}
        if (pending_settings_) {
          const auto reason = readiness(true);
          if (!reason.empty()) {reject_pending(reason + "; no settings write sent");}
          else {
            // Linearizes SDK start with shutdown. No queued work survives this
            // transition; a running operation is allowed to finish its bound.
            operation = std::exchange(pending_settings_, std::nullopt);
            snapshot_.settings_outcome = "running";
          }
        }
      }
      if (operation) {
        SettingsResult result{false, "Sensor settings outcome unconfirmed; no automatic retry; restart collector"};
        std::optional<onrobot::Rg2FtState> confirmed;
        builtin_interfaces::msg::Time received;
        try {
          // Keep the SDK's documented 2000 ms / 500 transaction defaults.
          confirmed = *operation ? device.zeroForceTorque() : device.unzeroForceTorque();
          received = clock_();
          result = {true, *operation ?
            "Zero confirmed: left setting and subsequent healthy updates on both channels" :
            "Unzero confirmed: left setting and subsequent healthy updates on both channels"};
        } catch (const onrobot::DeviceError & error) {
          // Busy/DeviceFault can occur AFTER the write as well as before it.
          // ErrorCode alone cannot prove a pre-write rejection or transport loss.
          const char * reason = "SDK operation failed";
          switch (error.code()) {
            case onrobot::ErrorCode::Busy: reason = "Device became busy"; break;
            case onrobot::ErrorCode::DeviceFault: reason = "Sensor health check failed"; break;
            case onrobot::ErrorCode::Timeout: reason = "SDK deadline, budget or response timeout"; break;
            case onrobot::ErrorCode::Protocol: reason = "SDK response validation failed"; break;
            case onrobot::ErrorCode::Transport: reason = "SDK transport failed"; break;
            default: break;
          }
          result.message = std::string(reason) + "; " + result.message;
        } catch (...) {
          // Keep the executor alive and never expose raw implementation details.
        }
        // Host-only reset, even after an unconfirmed outcome. No setting write.
        device.setFreshnessTimeout(std::chrono::milliseconds(config_.freshness_timeout_ms));
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (confirmed) {snapshot_.observe(std::move(*confirmed), received);}
          snapshot_.fence_force_torque();
          snapshot_.settings_in_progress = false;
          snapshot_.settings_fault = !result.success;
          snapshot_.settings_outcome = result.message;
          settings_result_ = result;
        }
        // Close deliberately on any unconfirmed outcome. Do not invent a
        // communication fault for busy/health/deadline failures, or retry a write.
        if (!result.success) {break;}
        continue;
      }
      const auto started = std::chrono::steady_clock::now();
      auto state = device.state();
      // Capture ROS time immediately after the complete successful SDK response.
      auto received = clock_();
      std::unique_lock<std::mutex> lock(mutex_);
      snapshot_.observe(std::move(state), received);
      wake_.wait_until(lock, started + std::chrono::milliseconds(config_.poll_period_ms),
        [this] {return stopping_ || pending_settings_.has_value();});
    }
    // Destruction closes the connection on this worker without a device command.
  } catch (const onrobot::DeviceError & error) {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_.fault = true;
    snapshot_.fault_reason = describe(error.code());
    reject_pending("Collector fault before settings operation; no settings write sent");
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_.fault = true;
    snapshot_.fault_reason = "Collector operation failed; restart collector";
    reject_pending("Collector fault before settings operation; no settings write sent");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.connected = false;
}
}  // namespace onrobot_rg2ft_sensor
