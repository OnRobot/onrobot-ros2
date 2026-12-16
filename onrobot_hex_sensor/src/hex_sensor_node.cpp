// SPDX-FileCopyrightText: Copyright (c) 2026, OnRobot A/S
// SPDX-License-Identifier: BSD-3-Clause
#include <arpa/inet.h>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <builtin_interfaces/msg/time.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <onrobot_tool_api/hex_sensor.hpp>

namespace onrobot_hex_sensor
{
using Steady = std::chrono::steady_clock;
using Trigger = std_srvs::srv::Trigger;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using namespace std::chrono_literals;

// All device I/O runs on one worker. Executor callbacks only exchange copies
// and queue explicit requests; they never wait for a device response.
class HexSensorNode : public rclcpp::Node
{
public:
  explicit HexSensorNode(const rclcpp::NodeOptions & options)
  : Node("hex_sensor", options)
  {
    connection_.host = parameter<std::string>("host", "");
    in_addr address{};
    if (inet_pton(AF_INET, connection_.host.c_str(), &address) != 1 ||
      address.s_addr == INADDR_ANY || address.s_addr == INADDR_BROADCAST)
    {
      throw std::invalid_argument("HEX host must be an explicit IPv4 device address");
    }
    connection_.port = static_cast<uint16_t>(integer("port", 502, 1, 65535));
    connection_.slave_id = onrobot::ModbusSlaveId::Hex;
    connection_.timeout.connect_ms = integer("connect_timeout_ms", 1000, 1, 5000);
    connection_.timeout.read_ms = integer("read_timeout_ms", 100, 1, 1000);
    connection_.timeout.write_ms = connection_.timeout.read_ms;
    poll_ = std::chrono::milliseconds(integer("poll_period_ms", 10, 1, 1000));
    const auto publish = std::chrono::milliseconds(integer("publish_period_ms", 10, 1, 1000));
    settings_.freshness_timeout = std::chrono::milliseconds(integer("freshness_timeout_ms", 100, 2, 1000));
    if (poll_ >= settings_.freshness_timeout || publish >= settings_.freshness_timeout) {
      throw std::invalid_argument("HEX polling and publication periods must be below freshness_timeout_ms");
    }
    variant_ = parameter<std::string>("variant", "unspecified");
    if (variant_ == "E") {settings_.variant = onrobot::HexVariant::E;}
    else if (variant_ == "H") {settings_.variant = onrobot::HexVariant::H;}
    else if (variant_ != "unspecified") {
      throw std::invalid_argument("HEX variant must be E, H or unspecified; it is not detected");
    }
    frame_ = parameter<std::string>("frame_id", "hex_sensor");
    if (frame_.empty() || frame_.front() == '/' || frame_.find_first_of(" \t\r\n") != std::string::npos) {
      throw std::invalid_argument("HEX frame_id must be a nonempty relative frame name without whitespace");
    }
    settings_.require_bias_confirmation = parameter<bool>("require_bias_confirmation", false);
    enable_settings_ = parameter<bool>("enable_sensor_settings", false);
    snapshot_.bias_uncertain = settings_.require_bias_confirmation;
    // Device freshness always uses the monotonic clock, not ROS /clock.
    parameter_guard_ = add_on_set_parameters_callback([](const auto &) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = "Restart the HEX collector to change parameters";
        return result;
      });
    wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>("~/wrench", rclcpp::SensorDataQoS());
    diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    reconnect_service_ = service("~/reconnect", Command::Reconnect);
    zero_service_ = service("~/zero_force_torque", Command::Zero);
    unzero_service_ = service("~/unzero_force_torque", Command::Unzero);
    state_timer_ = create_wall_timer(publish, [this] {publish_state();});
    diagnostic_timer_ = create_wall_timer(250ms, [this] {diagnostics();});
    worker_ = std::thread([this] {run();});
  }

  ~HexSensorNode() override
  {
    {std::lock_guard<std::mutex> lock(mutex_); stopping_ = true;}
    wake_.notify_all();
    if (worker_.joinable()) {worker_.join();}
  }

private:
  enum class Command {Reconnect, Zero, Unzero};
  struct Reading
  {
    onrobot::HexState state;
    builtin_interfaces::msg::Time stamp;
    uint64_t sequence{0};
  };
  struct Snapshot
  {
    onrobot::HexState latest;
    std::optional<Reading> wrench;
    bool connected{false}, observed{false}, busy{true}, bias_uncertain{false};
    uint16_t firmware{0};
    std::string error;
  };
  struct Result {bool success; std::string message;};
  struct Pending
  {
    rclcpp::Service<Trigger>::SharedPtr service;
    std::shared_ptr<rmw_request_id_t> header;
  };
  template<class T> T parameter(const std::string & name, const T & value)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return declare_parameter<T>(name, value, descriptor);
  }
  int integer(const std::string & name, int value, int minimum, int maximum)
  {
    const auto result = parameter<int64_t>(name, value);
    if (result < minimum || result > maximum) {
      throw std::invalid_argument("HEX " + name + " is outside its permitted range");
    }
    return static_cast<int>(result);
  }
  void respond(const Pending & pending, const Result & result)
  {
    Trigger::Response response;
    response.success = result.success;
    response.message = result.message;
    try {pending.service->send_response(*pending.header, response);}
    catch (const std::exception &) {
      RCLCPP_WARN(get_logger(), "HEX service response could not be delivered; request is not retried");
    }
  }
  rclcpp::Service<Trigger>::SharedPtr service(const std::string & name, Command command)
  {
    // These services and timers use the default mutually exclusive callback group.
    return create_service<Trigger>(name,
      [this, command](const std::shared_ptr<rclcpp::Service<Trigger>> srv,
      const std::shared_ptr<rmw_request_id_t> header, const std::shared_ptr<Trigger::Request>) {
        const Pending response{srv, header};
        std::string rejection;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (command != Command::Reconnect && !enable_settings_) {
            rejection = "Sensor settings are disabled; launch with enable_sensor_settings:=true";
          } else if (stopping_ || snapshot_.busy || pending_response_) {
            rejection = "Another HEX operation is in progress";
          } else if (command != Command::Reconnect && !snapshot_.connected) {
            rejection = "HEX is disconnected; request reconnect first";
          } else {
            snapshot_.busy = true;
            snapshot_.wrench.reset(); // Never publish a cached pre-request wrench.
            command_ = command;
            pending_response_ = response;
          }
        }
        if (!rejection.empty()) {respond(response, {false, rejection});}
        else {wake_.notify_one();}
      });
  }
  void observe(onrobot::HexState state, builtin_interfaces::msg::Time stamp)
  {
    // mutex_ held. A request may have been admitted while the read was blocked.
    snapshot_.latest = state;
    snapshot_.observed = true;
    if (snapshot_.busy || !state.usable()) {snapshot_.wrench.reset(); return;}
    if (state.progress == onrobot::HexSampleProgress::Advanced) {
      snapshot_.wrench = Reading{state, stamp, ++sequence_};
    }
  }
  void run()
  {
    std::unique_ptr<onrobot::HexSensor> sensor;
    bool connected = false;
    const auto clock = get_clock();
    const auto context = get_node_base_interface()->get_context();
    while (true) {
      std::optional<Command> operation;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!command_) {
          // A context can shut down while a component remains loaded. Check it
          // even when disconnected, without a callback that outlives this node.
          wake_.wait_for(lock, connected ? poll_ : 100ms,
            [this] {return stopping_ || command_.has_value();});
        }
        if (stopping_ || !rclcpp::ok(context)) {break;}
        operation = command_;
        command_.reset();
      }
      if (!connected && !operation) {continue;}
      try {
        if (operation == Command::Reconnect) {
          if (sensor) {sensor->reconnect();}
          else {sensor = std::make_unique<onrobot::HexSensor>(connection_, settings_);}
          connected = true;
          std::lock_guard<std::mutex> lock(mutex_);
          snapshot_.connected = true;
          snapshot_.observed = false;
          snapshot_.busy = false;
          snapshot_.error.clear();
          snapshot_.bias_uncertain = sensor->requiresBiasConfirmation();
          snapshot_.firmware = sensor->firmwareRevision();
          if (pending_response_) {result_ = Result{true, "Connected; waiting for healthy advancing readings"};}
        } else if (operation) {
          auto state = *operation == Command::Zero ? sensor->zeroForceTorque() : sensor->unzeroForceTorque();
          const auto stamp = clock->now();
          std::lock_guard<std::mutex> lock(mutex_);
          snapshot_.busy = false;
          snapshot_.bias_uncertain = sensor->requiresBiasConfirmation();
          snapshot_.error.clear();
          observe(state, stamp);
          result_ = Result{true, "Bias readback and sample checks passed; offset accuracy is not verified"};
        } else {
          auto state = sensor->state();
          const auto stamp = clock->now();
          std::lock_guard<std::mutex> lock(mutex_);
          observe(state, stamp);
        }
      } catch (const std::exception &) {
        connected = false;
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot_.connected = false;
        snapshot_.observed = false;
        snapshot_.wrench.reset();
        snapshot_.busy = false;
        snapshot_.bias_uncertain = sensor ? sensor->requiresBiasConfirmation() : settings_.require_bias_confirmation;
        snapshot_.error = snapshot_.bias_uncertain ?
          "Bias result is uncertain; reconnect, then explicitly zero or unzero" :
          "HEX read or operation failed; request reconnect";
        // A read can fail while a request is queued. Cancel that request too;
        // never run it against a connection that failed in the meantime.
        command_.reset();
        if (pending_response_ && !result_) {result_ = Result{false, snapshot_.error};}
      }
    }
  }
  void publish_state()
  {
    std::optional<Pending> pending;
    std::optional<Result> result;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (result_) {
        pending = pending_response_; result = result_;
        pending_response_.reset(); result_.reset();
      }
    }
    if (pending && result) {respond(*pending, *result);}
    // Serialize the final validity check and publication with worker updates.
    // No device I/O occurs under this lock.
    std::lock_guard<std::mutex> lock(mutex_);
    const auto & snapshot = snapshot_;
    if (!snapshot.connected || snapshot.busy || !snapshot.observed ||
      !snapshot.latest.usable() || !snapshot.wrench) {return;}
    const auto & reading = *snapshot.wrench;
    if (!reading.state.usable() || reading.sequence == published_sequence_) {return;}
    published_sequence_ = reading.sequence;
    geometry_msgs::msg::WrenchStamped out;
    out.header.frame_id = frame_;
    out.header.stamp = reading.stamp;
    out.wrench.force.x = reading.state.force_n[0];
    out.wrench.force.y = reading.state.force_n[1];
    out.wrench.force.z = reading.state.force_n[2];
    out.wrench.torque.x = reading.state.torque_nm[0];
    out.wrench.torque.y = reading.state.torque_nm[1];
    out.wrench.torque.z = reading.state.torque_nm[2];
    wrench_pub_->publish(out);
  }
  void diagnostics()
  {
    Snapshot snapshot;
    {std::lock_guard<std::mutex> lock(mutex_); snapshot = snapshot_;}
    Status status;
    status.name = std::string(get_fully_qualified_name()) + "/sensor";
    status.hardware_id = "HEX"; // The configured E/H selection is not a detected identity.
    if (snapshot.busy) {status.level = Status::WARN; status.message = "HEX operation in progress";}
    else if (!snapshot.connected) {status.level = Status::ERROR; status.message = snapshot.error;}
    else if (snapshot.bias_uncertain) {status.level = Status::ERROR; status.message = "Bias is unconfirmed; explicitly zero or unzero";}
    else if (!snapshot.observed) {status.level = Status::STALE; status.message = "Waiting for a sensor response";}
    else if (!snapshot.latest.healthy) {status.level = Status::ERROR; status.message = "HEX reports a sensor fault or warning";}
    else if (!snapshot.latest.usable()) {status.level = Status::STALE; status.message = "No fresh advancing HEX sample";}
    else {status.level = Status::OK; status.message = "Healthy advancing readings";}
    const auto field = [&](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key; item.value = value; status.values.push_back(item);
      };
    field("configured_variant", variant_);
    field("firmware_revision", snapshot.connected ? std::to_string(snapshot.firmware) : "Unknown");
    field("bias_confirmation_required", snapshot.bias_uncertain ? "true" : "false");
    field("sample_observed", snapshot.observed ? "true" : "false");
    if (snapshot.observed) {
      field("source_token", std::to_string(snapshot.latest.source_token));
      field("response_age_s", std::to_string(std::chrono::duration<double>(Steady::now() - snapshot.latest.received_at).count()));
      field("device_error", snapshot.latest.device_error ? "true" : "false");
      field("overload_warning", snapshot.latest.overload_warning ? "true" : "false");
      field("calibration_warning", snapshot.latest.calibration_warning ? "true" : "false");
      field("unknown_status", snapshot.latest.unknown_status ? "true" : "false");
    }
    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = now();
    message.status.push_back(status);
    diagnostic_pub_->publish(message);
  }

  onrobot::TcpConfig connection_;
  onrobot::HexOptions settings_;
  std::chrono::milliseconds poll_{10};
  std::string variant_, frame_;
  bool enable_settings_{false};
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_{false};
  Snapshot snapshot_;
  uint64_t sequence_{0}, published_sequence_{0};
  std::optional<Command> command_{Command::Reconnect};
  std::optional<Pending> pending_response_;
  std::optional<Result> result_;
  std::thread worker_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::Service<Trigger>::SharedPtr reconnect_service_, zero_service_, unzero_service_;
  rclcpp::TimerBase::SharedPtr state_timer_, diagnostic_timer_;
};
}  // namespace onrobot_hex_sensor

RCLCPP_COMPONENTS_REGISTER_NODE(onrobot_hex_sensor::HexSensorNode)
