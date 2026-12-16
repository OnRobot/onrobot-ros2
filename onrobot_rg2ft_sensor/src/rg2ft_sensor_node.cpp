// SPDX-License-Identifier: BSD-3-Clause
#include "collector.hpp"

#include <arpa/inet.h>
#include <iomanip>
#include <limits>
#include <random>
#include <regex>
#include <sstream>
#include <stdexcept>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <onrobot_gripper_msgs/msg/rg2_ft_state.hpp>
#include <onrobot_tool_api/build_info.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace onrobot_rg2ft_sensor
{
using State = onrobot_gripper_msgs::msg::Rg2FtState;
using Health = onrobot_gripper_msgs::msg::Rg2FtSensorHealth;
using Steady = std::chrono::steady_clock;
constexpr double missing = std::numeric_limits<double>::quiet_NaN();

// Only locally generated configuration descriptions may be printed verbatim.
class ConfigurationError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

template<typename T>
T startup_parameter(rclcpp::Node & node, const char * name, const T & value,
  const rcl_interfaces::msg::ParameterDescriptor & descriptor, const char * expected_type)
{
  try {
    return node.declare_parameter<T>(name, value, descriptor);
  } catch (const rclcpp::exceptions::InvalidParameterTypeException &) {
    throw ConfigurationError(std::string(name) + " must be " + expected_type);
  } catch (const rclcpp::ParameterTypeException &) {
    throw ConfigurationError(std::string(name) + " must be " + expected_type);
  }
}

uint8_t observation(onrobot::Rg2FtTokenObservation value)
{
  using O = onrobot::Rg2FtTokenObservation;
  switch (value) {
    case O::Initial: return Health::INITIAL;
    case O::Unchanged: return Health::UNCHANGED;
    case O::Advanced: return Health::ADVANCED;
    case O::Wrapped: return Health::WRAPPED;
    case O::Discontinuity: return Health::DISCONTINUITY;
    case O::ObservationGap: return Health::OBSERVATION_GAP;
  }
  return Health::DISCONTINUITY;
}
double age(Steady::time_point now, Steady::time_point at)
{
  return std::max(0.0, std::chrono::duration<double>(now - at).count());
}

class SensorNode : public rclcpp::Node
{
public:
  SensorNode() : Node("rg2ft_sensor")
  {
    rcl_interfaces::msg::ParameterDescriptor startup;
    startup.read_only = true;
    startup.description = "Startup only; restart the collector to change this parameter";
    const auto prefix = startup_parameter<std::string>(*this, "prefix", "", startup, "a string");
    if (!prefix.empty() && !std::regex_match(prefix, std::regex("[A-Za-z_][A-Za-z0-9_]*"))) {
      throw ConfigurationError("prefix must be empty or match [A-Za-z_][A-Za-z0-9_]*");
    }
    wrench_frames_ = {prefix + "left_ft_sensor_link", prefix + "right_ft_sensor_link"};
    config_.host = startup_parameter<std::string>(*this, "host", "", startup, "an IPv4 string");
    in_addr address{};
    if (inet_pton(AF_INET, config_.host.c_str(), &address) != 1 ||
      config_.host == "0.0.0.0" || (ntohl(address.s_addr) >> 24) >= 224)
    {
      throw ConfigurationError("host must be an explicit numeric unicast IPv4 address");
    }
    auto number = [&](const char * name, int value, int maximum) {
        const auto result = startup_parameter<int64_t>(*this, name, value, startup, "an integer");
        if (result < 1 || result > maximum) {
          throw ConfigurationError(std::string(name) + " must be in the range 1-" +
            std::to_string(maximum));
        }
        return static_cast<int>(result);
      };
    config_.port = number("port", 502, 65535);
    config_.poll_period_ms = number("poll_period_ms", 10, 1000);
    config_.publish_period_ms = number("publish_period_ms", 10, 1000);
    config_.freshness_timeout_ms = number("freshness_timeout_ms", 100, 1000);
    config_.response_stale_timeout_ms = number("response_stale_timeout_ms", 100, 60000);
    config_.connect_timeout_ms = number("connect_timeout_ms", 1000, 60000);
    config_.read_timeout_ms = number("read_timeout_ms", 100, 60000);
    config_.enable_sensor_settings = startup_parameter<bool>(
      *this, "enable_sensor_settings", false, startup, "a boolean");
    if (config_.poll_period_ms >= config_.freshness_timeout_ms) {
      throw ConfigurationError("poll_period_ms must be less than freshness_timeout_ms");
    }
    immutable_ = add_on_set_parameters_callback([](const auto &) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = "All collector parameters are startup-only; restart to change them";
        return result;
      });
    std::random_device random;
    std::ostringstream capture;
    capture << std::hex << std::setfill('0');
    for (int i = 0; i < 4; ++i) {capture << std::setw(8) << random();}
    capture_id_ = capture.str();
    sdk_identity_ = onrobot::buildIdentity();
    state_pub_ = create_publisher<State>("~/state", rclcpp::SensorDataQoS());
    wrench_pubs_[0] = create_publisher<geometry_msgs::msg::WrenchStamped>(
      "~/left_force_torque", rclcpp::SensorDataQoS());
    wrench_pubs_[1] = create_publisher<geometry_msgs::msg::WrenchStamped>(
      "~/right_force_torque", rclcpp::SensorDataQoS());
    diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "diagnostics", rclcpp::QoS(10));
    auto clock = get_clock();
    collector_ = std::make_shared<Collector>(config_, [clock] {return static_cast<builtin_interfaces::msg::Time>(clock->now());});
    std::weak_ptr<Collector> weak = collector_;
    rclcpp::on_shutdown([weak] {if (auto collector = weak.lock()) {collector->request_stop();}},
      get_node_base_interface()->get_context());
    const std::array<const char *, 2> services = {"~/zero_force_torque", "~/unzero_force_torque"};
    for (size_t i = 0; i < services.size(); ++i) {
      settings_services_[i] = create_service<Trigger>(services[i],
        [this, zero = i == 0](std::shared_ptr<rclcpp::Service<Trigger>> service,
          std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Trigger::Request>) {
          const auto reason = pending_response_ ?
            "Another sensor settings request is pending or running; no settings write sent" :
            collector_->request_settings(zero);
          PendingResponse response{std::move(service), std::move(header)};
          if (!reason.empty()) {respond(response, {false, reason}); return;}
          pending_response_ = std::move(response);
          // try_snapshot may retain the old copy during a brief worker lock.
          // Fence this executor's retained copy at admission as well.
          snapshot_.fence_force_torque();
          snapshot_.settings_in_progress = true;
        });
    }
    state_timer_ = create_wall_timer(std::chrono::milliseconds(config_.publish_period_ms), [this] {
        if (pending_response_) {
          if (auto result = collector_->take_settings_result()) {
            respond(*pending_response_, *result);
            pending_response_.reset();
          }
        }
        auto state = message();
        state.publication_sequence = ++publication_sequence_;
        state_pub_->publish(state);
        publish_wrench(0, state.left_force_torque.health.usable);
        publish_wrench(1, state.right_force_torque.health.usable);
      });
    diagnostic_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {diagnostics();});
    collector_->start();
  }
  ~SensorNode() override {collector_->request_stop(); collector_->join();}

private:
  using Trigger = std_srvs::srv::Trigger;
  struct PendingResponse
  {
    rclcpp::Service<Trigger>::SharedPtr service;
    std::shared_ptr<rmw_request_id_t> header;
  };
  void respond(PendingResponse & pending, const SettingsResult & result)
  {
    if (!rclcpp::ok(get_node_base_interface()->get_context())) {return;}
    Trigger::Response response;
    response.success = result.success;
    response.message = result.message;
    try {
      pending.service->send_response(*pending.header, response);
    } catch (const std::exception &) {
      RCLCPP_WARN(get_logger(), "Sensor settings response could not be delivered; operation is not retried");
    }
  }

  void publish_wrench(size_t channel, bool usable)
  {
    const auto count = snapshot_.updates[channel];
    if (count == consumed_wrench_updates_[channel]) {return;}
    consumed_wrench_updates_[channel] = count;
    const auto & sample = snapshot_.wrenches[channel];
    const auto now = Steady::now();
    if (!usable || !sample || sample->count != count ||
      age(now, sample->accepted_at) >= config_.freshness_timeout_ms / 1000.0 ||
      age(now, snapshot_.state.received_at) >= config_.response_stale_timeout_ms / 1000.0)
    {
      return;
    }
    geometry_msgs::msg::WrenchStamped out;
    out.header.frame_id = wrench_frames_[channel];
    out.header.stamp = sample->received_time;
    out.wrench.force.x = sample->force_n[0];
    out.wrench.force.y = sample->force_n[1];
    out.wrench.force.z = sample->force_n[2];
    out.wrench.torque.x = sample->torque_nm[0];
    out.wrench.torque.y = sample->torque_nm[1];
    out.wrench.torque.z = sample->torque_nm[2];
    wrench_pubs_[channel]->publish(out);
  }

  template<typename Reading>
  Health health(const Reading & reading, size_t channel, Steady::time_point now, bool response_ok)
  {
    Health out;
    out.last_change_age_s = missing;
    out.accepted_update_age_s = missing;
    if (!snapshot_.available) {return out;}
    out.observed = true;
    out.status = reading.status;
    out.valid = reading.valid;
    out.timed_out = reading.timed_out;
    out.source_token = reading.source_token;
    out.token_observation = observation(reading.freshness.observation);
    out.fresh_at_receipt = reading.freshness.recent_update;
    out.last_change_age_available = reading.freshness.last_change_at.has_value();
    out.accepted_update_age_available = reading.freshness.last_update_at.has_value();
    if (out.last_change_age_available) {
      out.last_change_age_s = age(now, *reading.freshness.last_change_at);
    }
    if (out.accepted_update_age_available) {
      out.accepted_update_age_s = age(now, *reading.freshness.last_update_at);
    }
    out.usable = response_ok && (channel >= 2 || !snapshot_.force_torque_fenced[channel]) &&
      out.valid && out.fresh_at_receipt &&
      out.accepted_update_age_available &&
      out.accepted_update_age_s < config_.freshness_timeout_ms / 1000.0;
    out.observed_accepted_update_count = snapshot_.updates[channel];
    return out;
  }
  State message()
  {
    collector_->try_snapshot(snapshot_);
    const auto now = Steady::now();
    State out;
    out.header.stamp = get_clock()->now();
    out.publication_time_available = out.header.stamp.sec != 0 || out.header.stamp.nanosec != 0;
    out.received_time = snapshot_.received_time;
    out.received_time_available = snapshot_.received_time_available;
    out.capture_id = capture_id_;
    out.response_sequence = snapshot_.response_sequence;
    out.response_available = snapshot_.available;
    out.response_age_s = snapshot_.available ? age(now, snapshot_.state.received_at) : missing;
    out.response_recent = snapshot_.available &&
      out.response_age_s < config_.response_stale_timeout_ms / 1000.0;
    out.connected = snapshot_.connected;
    out.transport_fault = snapshot_.fault;
    out.fault_reason = snapshot_.fault_reason;
    const bool response_ok = out.response_recent && out.connected && !out.transport_fault &&
      !snapshot_.settings_fault && !snapshot_.settings_in_progress;
    const auto & left = snapshot_.state.left;
    const auto & right = snapshot_.state.right;
    out.left_force_torque.health = health(left.force_torque, 0, now, response_ok);
    out.right_force_torque.health = health(right.force_torque, 1, now, response_ok);
    out.left_proximity.health = health(left.proximity, 2, now, response_ok);
    out.right_proximity.health = health(right.proximity, 3, now, response_ok);
    out.left_force_torque.health.warning = snapshot_.available && left.force_torque.warning;
    out.right_force_torque.health.warning = snapshot_.available && right.force_torque.warning;
    for (size_t i = 0; i < 3; ++i) {
      out.left_force_torque.force_n[i] = snapshot_.available ? left.force_torque.force_n[i] : missing;
      out.left_force_torque.torque_nm[i] = snapshot_.available ? left.force_torque.torque_nm[i] : missing;
      out.right_force_torque.force_n[i] = snapshot_.available ? right.force_torque.force_n[i] : missing;
      out.right_force_torque.torque_nm[i] = snapshot_.available ? right.force_torque.torque_nm[i] : missing;
    }
    out.left_proximity.distance_m = snapshot_.available ? left.proximity.distance_mm / 1000.0 : missing;
    out.right_proximity.distance_m = snapshot_.available ? right.proximity.distance_mm / 1000.0 : missing;
    out.native_width_m = snapshot_.available ? snapshot_.state.native_width_mm / 1000.0 : missing;
    out.busy = snapshot_.available && snapshot_.state.busy;
    out.grip_detected = snapshot_.available && snapshot_.state.grip_detected;
    out.mechanics_usable = response_ok;
    out.sdk_build_identity = sdk_identity_;
    out.collector_version = COLLECTOR_VERSION;
    out.messages_version = MESSAGES_VERSION;
    out.poll_period_ms = config_.poll_period_ms;
    out.publish_period_ms = config_.publish_period_ms;
    out.freshness_timeout_ms = config_.freshness_timeout_ms;
    out.response_stale_timeout_ms = config_.response_stale_timeout_ms;
    out.connect_timeout_ms = config_.connect_timeout_ms;
    out.read_timeout_ms = config_.read_timeout_ms;
    return out;
  }
  void diagnostics()
  {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    const auto state = message();
    diagnostic_msgs::msg::DiagnosticArray out;
    out.header = state.header;
    auto status = [&](const std::string & channel, uint8_t level, const std::string & reason) {
        Status item;
        item.name = std::string(get_fully_qualified_name()) + "/" + channel;
        item.hardware_id = "unknown";
        item.level = level;
        item.message = reason;
        return item;
      };
    auto add = [](Status & item, const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue pair;
        pair.key = key; pair.value = value; item.values.push_back(pair);
      };
    auto connection = status("connection", state.transport_fault || snapshot_.settings_fault ? Status::ERROR :
      (!state.response_available || !state.response_recent ? Status::STALE : Status::OK),
      snapshot_.settings_fault ? snapshot_.settings_outcome :
      (snapshot_.settings_in_progress ? "Sensor settings operation in progress" :
      (state.transport_fault ? state.fault_reason : (!state.response_available ? "No sample" :
      (!state.response_recent ? "Stale response" : "Receiving")))));
    add(connection, "settings_enabled", config_.enable_sensor_settings ? "true" : "false");
    add(connection, "settings_in_progress", snapshot_.settings_in_progress ? "true" : "false");
    add(connection, "settings_fault", snapshot_.settings_fault ? "true" : "false");
    add(connection, "settings_outcome", snapshot_.settings_outcome);
    add(connection, "capture_id", capture_id_);
    add(connection, "sdk_build_identity", sdk_identity_);
    add(connection, "collector_version", COLLECTOR_VERSION);
    add(connection, "messages_version", MESSAGES_VERSION);
    add(connection, "firmware", "unknown");
    add(connection, "sensor_frames", wrench_frames_[0] + ", " + wrench_frames_[1]);
    add(connection, "left_force_torque_frame_id", wrench_frames_[0]);
    add(connection, "right_force_torque_frame_id", wrench_frames_[1]);
    add(connection, "response_sequence", std::to_string(state.response_sequence));
    add(connection, "response_age_s", std::to_string(state.response_age_s));
    add(connection, "poll_period_ms", std::to_string(config_.poll_period_ms));
    add(connection, "publish_period_ms", std::to_string(config_.publish_period_ms));
    add(connection, "freshness_timeout_ms", std::to_string(config_.freshness_timeout_ms));
    add(connection, "response_stale_timeout_ms", std::to_string(config_.response_stale_timeout_ms));
    add(connection, "connect_timeout_ms", std::to_string(config_.connect_timeout_ms));
    add(connection, "read_timeout_ms", std::to_string(config_.read_timeout_ms));
    out.status.push_back(connection);
    auto sensor = [&](const char * name, const Health & health) {
        uint8_t level = Status::OK;
        std::string reason = "Usable";
        if (snapshot_.settings_fault) {level = Status::ERROR; reason = "Sensor settings outcome unconfirmed";}
        else if (state.transport_fault) {level = Status::ERROR; reason = "Connection fault";}
        else if (snapshot_.settings_in_progress) {level = Status::STALE; reason = "Sensor settings operation in progress";}
        else if (!health.observed) {level = Status::STALE; reason = "No sample";}
        else if (!health.valid) {level = Status::ERROR; reason = "Sensor fault";}
        else if (!health.usable) {level = Status::STALE; reason = "Stale or unestablished update";}
        else if (health.warning) {level = Status::WARN; reason = "Sensor warning";}
        auto item = status(name, level, reason);
        add(item, "status", std::to_string(health.status));
        add(item, "usable", health.usable ? "true" : "false");
        add(item, "accepted_update_age_s", std::to_string(health.accepted_update_age_s));
        add(item, "observed_accepted_update_count", std::to_string(health.observed_accepted_update_count));
        out.status.push_back(item);
      };
    sensor("left_force_torque", state.left_force_torque.health);
    sensor("right_force_torque", state.right_force_torque.health);
    sensor("left_proximity", state.left_proximity.health);
    sensor("right_proximity", state.right_proximity.health);
    diagnostic_pub_->publish(out);
  }
  Config config_;
  std::string capture_id_, sdk_identity_;
  uint64_t publication_sequence_{0};
  Snapshot snapshot_;
  std::shared_ptr<Collector> collector_;
  std::array<rclcpp::Service<Trigger>::SharedPtr, 2> settings_services_;
  std::optional<PendingResponse> pending_response_;
  OnSetParametersCallbackHandle::SharedPtr immutable_;
  rclcpp::Publisher<State>::SharedPtr state_pub_;
  std::array<std::string, 2> wrench_frames_;
  std::array<uint64_t, 2> consumed_wrench_updates_{};
  std::array<rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr, 2> wrench_pubs_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_, diagnostic_timer_;
};
}  // namespace onrobot_rg2ft_sensor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<onrobot_rg2ft_sensor::SensorNode>();
    rclcpp::spin(node);
    // Node destruction joins its worker after executor callbacks have stopped.
  } catch (const onrobot_rg2ft_sensor::ConfigurationError & error) {
    RCLCPP_ERROR(rclcpp::get_logger("rg2ft_sensor"), "Collector configuration: %s", error.what());
    result = 1;
  } catch (const std::exception &) {
    // No raw SDK or parameter value is copied into logs.
    RCLCPP_ERROR(rclcpp::get_logger("rg2ft_sensor"),
      "Collector startup or execution failed; check startup parameter types and documented ranges");
    result = 1;
  }
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return result;
}
