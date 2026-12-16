#include "onrobot_gripper_controllers/onrobot_realtime_controller.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

namespace onrobot_gripper_controllers {
namespace {

constexpr std::size_t kPosition = 0;
constexpr std::size_t kEffort = 1;
constexpr std::size_t kMode = 2;
constexpr std::size_t kTaskPosition = 3;
constexpr std::size_t kTaskVelocity = 4;
constexpr std::size_t kForce = 5;
constexpr std::size_t kSequence = 6;
constexpr auto kStopFeedbackAge = std::chrono::milliseconds(500);
constexpr std::size_t kAngle = 0, kVelocity = 1, kAngleValid = 2, kVelocityValid = 3, kAperture = 4,
                      kApertureValid = 6, kActiveMode = 9, kFault = 10,
                      kReconnects = 18, kSample = 19, kSampleAge = 20, kStopAck = 21;

bool recentStopSample(double seconds) {
  return seconds >= 0.0 && seconds <= std::chrono::duration<double>(kStopFeedbackAge).count();
}

double validStateValue(double i_value, bool &o_valid) {
  o_valid = o_valid && std::isfinite(i_value);
  return o_valid ? i_value : 0.0;
}

uint64_t counterStateValue(double i_value) {
  return std::isfinite(i_value) && i_value >= 0.0 &&
                 i_value < std::ldexp(1.0, 64)
             ? static_cast<uint64_t>(i_value)
             : 0U;
}

int64_t steadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// A DDS request ID distinguishes clients, retries and controller restarts
// without changing Trigger or the RealtimeState wire layout. Clients compare
// the complete receipt rather than interpreting the text.
std::string stopReceipt(const rmw_request_id_t &id) {
  constexpr char digits[] = "0123456789abcdef";
  std::string receipt = "Stop ";
  for (const auto raw : id.writer_guid) {
    const auto byte = static_cast<uint8_t>(raw);
    receipt += digits[byte >> 4];
    receipt += digits[byte & 15];
  }
  return receipt + "/" + std::to_string(id.sequence_number);
}

diagnostic_msgs::msg::KeyValue diagnosticValue(const std::string &i_key,
                                               const std::string &i_value) {
  diagnostic_msgs::msg::KeyValue result;
  result.key = i_key;
  result.value = i_value;
  return result;
}

} // namespace

controller_interface::InterfaceConfiguration
OnRobotRealtimeController::command_interface_configuration() const {
  const std::string prefix = m_jointName + "/";
  const std::string velocity = m_rgCoordinateProfile
                                   ? "realtime_mechanism_angular_velocity"
                                   : "realtime_task_velocity";
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {prefix + "position", prefix + "effort", prefix + "realtime_mode",
           prefix + "realtime_task_position", prefix + velocity,
           prefix + "realtime_force", prefix + "realtime_command_sequence"}};
}

controller_interface::InterfaceConfiguration
OnRobotRealtimeController::state_interface_configuration() const {
  const std::string task = m_jointName + "/";
  const std::string mechanism = m_mechanismJointName + "/";
  const std::string measuredPosition =
      m_rgCoordinateProfile ? "measured_angular_position" : "measured_position";
  const std::string measuredVelocity =
      m_rgCoordinateProfile ? "measured_angular_velocity" : "measured_velocity";
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {mechanism + measuredPosition,
           mechanism + measuredVelocity,
           mechanism + "position_valid",
           mechanism + "velocity_valid",
           task + "position",
           task + "velocity",
           task + "task_position_valid",
           task + "effort",
           task + "force_valid",
           task + "active_mode",
           task + "faulted",
           task + "successful_cycles",
           task + "failed_cycles",
           task + "missed_deadlines",
           task + "watchdog_stops",
           task + "last_cycle_duration",
           task + "requested_command_sequence",
           task + "applied_command_sequence",
           task + "reconnects",
           task + "sample_sequence",
           task + "sample_age",
           task + "realtime_stop_ack_sequence"}};
}

controller_interface::CallbackReturn OnRobotRealtimeController::on_init() {
  try {
    auto node = get_node();
    node->declare_parameter<std::string>("joint", m_jointName);
    node->declare_parameter<std::string>("mechanism_joint",
                                         m_mechanismJointName);
    node->declare_parameter<std::string>("coordinate_profile", "2fg");
    node->declare_parameter<bool>("rg2ft_hardware_stop_feedback", false);
    node->declare_parameter<std::string>("rg_hardware_model", "");
    node->declare_parameter<int>("command_timeout_ms", 100);
    node->declare_parameter<double>("state_publish_rate_hz", 100.0);
    node->declare_parameter<double>("diagnostic_rate", 1.0);
    node->declare_parameter<std::string>("diagnostics_topic", "diagnostics");
  } catch (const std::exception &i_error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Realtime init failed: %s",
                 i_error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
OnRobotRealtimeController::on_configure(const rclcpp_lifecycle::State &) {
  auto node = get_node();
  m_diagnosticTimer.reset();
  std::lock_guard<std::mutex> diagnostics_lock(m_diagnosticMutex);
  m_diagnosticPublisher.reset();
  m_subscription.reset();
  m_stopService.reset();
  m_stopStatusService.reset();
  m_statePublisher.reset();
  m_diagnosticBox.set(DiagnosticSnapshot{});
  m_jointName = node->get_parameter("joint").as_string();
  m_mechanismJointName = node->get_parameter("mechanism_joint").as_string();
  const auto coordinateProfile =
      node->get_parameter("coordinate_profile").as_string();
  if (coordinateProfile != "2fg" && coordinateProfile != "rg") {
    RCLCPP_ERROR(node->get_logger(),
                 "coordinate_profile must be '2fg' or 'rg'");
    return controller_interface::CallbackReturn::ERROR;
  }
  m_rgCoordinateProfile = coordinateProfile == "rg";
  const auto hardwareModel = node->get_parameter("rg_hardware_model").as_string();
  const bool rg2ft = node->get_parameter("rg2ft_hardware_stop_feedback").as_bool();
  m_rgStandstill.reset();
  if (!hardwareModel.empty()) {
    if (!m_rgCoordinateProfile || rg2ft || (hardwareModel != "rg2" && hardwareModel != "rg6")) {
      RCLCPP_ERROR(node->get_logger(), "Expected an RG2 or RG6 hardware Stop profile");
      return controller_interface::CallbackReturn::ERROR;
    }
    m_rgStandstill.emplace(hardwareModel == "rg2" ? onrobot_gripper_msgs::rg::rg2
                                                  : onrobot_gripper_msgs::rg::rg6);
  } else if (m_rgCoordinateProfile && rg2ft) {
    m_rgStandstill.emplace(onrobot_gripper_msgs::rg::rg2ft);
  }
  const int timeoutMs = node->get_parameter("command_timeout_ms").as_int();
  m_statePublishRateHz =
      node->get_parameter("state_publish_rate_hz").as_double();
  m_diagnosticRateHz = node->get_parameter("diagnostic_rate").as_double();
  m_diagnosticsTopic = node->get_parameter("diagnostics_topic").as_string();
  if (m_jointName.empty() || m_mechanismJointName.empty() || timeoutMs <= 0 ||
      !std::isfinite(m_statePublishRateHz) || m_statePublishRateHz <= 0.0 ||
      !std::isfinite(m_diagnosticRateHz) || m_diagnosticRateHz <= 0.0 ||
      m_diagnosticsTopic.empty()) {
    RCLCPP_ERROR(node->get_logger(), "Realtime controller parameters invalid");
    return controller_interface::CallbackReturn::ERROR;
  }
  m_timeout = std::chrono::milliseconds(timeoutMs);
  m_epoch.store(0, std::memory_order_relaxed);
  m_acceptMotion.store(false, std::memory_order_relaxed);
  m_sourceBoundaryNs.store(0, std::memory_order_relaxed);
  m_stopFenceSequence.store(0, std::memory_order_relaxed);
  m_stopFenceEpoch.store(0, std::memory_order_relaxed);
  m_cachedValid = false;
  m_seenSequence = 0;
  m_lastRosNowNs = 0;
  m_lastStatePublish = rclcpp::Time(0);
  m_appliedSequence = 0;
  m_stopSequence = 0;
  m_stopPending = true;
  m_activationBoundaryPending = false;
  m_controllerWatchdogStops = 0;
  m_backendWatchdogStops = 0;
  m_lastWatchdogReason = WatchdogReason::None;
  m_lastUpdateSteadyNs = 0;
  m_backendWatchdogStopsValid = false;
  m_controllerActive = false;
  m_hasUpdate = false;
  bindMotionReader(m_readerEpoch.load());
  m_readerTimer = node->create_wall_timer(std::chrono::milliseconds(50), [this] {
    if (m_boundReaderEpoch.load() == m_readerEpoch.load()) return;
    std::lock_guard<std::mutex> lock(m_inputMutex);
    refreshMotionReader();
  });
  m_stopService = node->create_service<std_srvs::srv::Trigger>(
      "~/stop",
      [this](const std::shared_ptr<rmw_request_id_t> id,
             const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        std::scoped_lock lock(m_inputMutex, m_serviceDispatchMutex);
        if (!m_acceptMotion.load(std::memory_order_acquire)) {
          response->message = "Realtime controller is not accepting commands";
          return;
        }
        m_requestedServiceStop = nextSequence();
        m_stopReceipt = stopReceipt(*id);
        m_serviceStop.store(m_requestedServiceStop, std::memory_order_release);
        response->success = true;
        response->message = m_stopReceipt;
      });
  m_stopStatusService = node->create_service<std_srvs::srv::Trigger>(
      "~/stop_status",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        std::lock_guard<std::mutex> lock(m_inputMutex);
        refreshMotionReader();
        const auto updateAge = std::chrono::nanoseconds(
            steadyNowNs() - m_lastUpdateSteadyNs.load(std::memory_order_relaxed));
        response->success = updateAge.count() >= 0 && updateAge <= kStopFeedbackAge &&
            m_acceptMotion.load() && m_requestedServiceStop &&
            !m_serviceStop.load() && m_confirmedServiceStop.load() == m_requestedServiceStop &&
            m_boundReaderEpoch.load() == m_requestedServiceStop;
        if (response->success) response->message = m_stopReceipt;
      });
  m_statePublisher = std::make_unique<realtime_tools::RealtimePublisher<
      onrobot_gripper_msgs::msg::RealtimeState>>(
      node->create_publisher<onrobot_gripper_msgs::msg::RealtimeState>(
          "~/state", rclcpp::SensorDataQoS()));
  m_diagnosticPublisher =
      node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          m_diagnosticsTopic, 10);
  captureDiagnosticSnapshot(false);
  m_diagnosticTimer = node->create_wall_timer(
      std::chrono::duration<double>(1.0 / m_diagnosticRateHz),
      [this]() { publishDiagnostics(); });
  return controller_interface::CallbackReturn::SUCCESS;
}

void OnRobotRealtimeController::bindMotionReader(uint64_t reader) {
  m_subscription =
      get_node()->create_subscription<onrobot_gripper_msgs::msg::RealtimeCommand>(
          "~/command", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile(),
          [this, reader](const onrobot_gripper_msgs::msg::RealtimeCommand::SharedPtr
                     message) {
            if (reader != m_readerEpoch.load(std::memory_order_acquire)) return;
            // Stop is handled by the independent fence, so a motion box
            // update can never overwrite a Stop which is waiting for update.
            if (message->mode ==
                onrobot_gripper_msgs::msg::RealtimeCommand::STOP) {
              queueStop();
              return;
            }
            if (!m_acceptMotion.load(std::memory_order_acquire) ||
                m_serviceStop.load(std::memory_order_acquire)) {
              return;
            }

            // rclcpp::Time rejects negative seconds but may normalize an
            // out-of-range nanosecond field. Validate the wire-level ROS stamp
            // before constructing it so malformed DDS input follows the
            // ordered Stop path rather than escaping the callback and leaving
            // the prior motion live.
            if (message->header.stamp.sec < 0 ||
                message->header.stamp.nanosec >= 1000000000U) {
              queueStop();
              return;
            }

            PendingCommand next;
            next.mode = message->mode;
            next.task_position = message->task_position;
            next.task_velocity = message->task_velocity;
            next.mechanism_angular_velocity =
                message->mechanism_angular_velocity;
            next.force = message->force;
            next.source_stamp_ns =
                rclcpp::Time(message->header.stamp).nanoseconds();
            next.received_at_steady_ns =
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch())
                    .count();
            next.valid = true;

            // Sequence allocation and publication are one serialized
            // producer operation. update never takes this lock. A blocking
            // set is safe here because the payload is
            // fixed-size and update only holds the box lock for its copy.
            std::lock_guard<std::mutex> lock(m_inputMutex);
            if (reader != m_readerEpoch.load(std::memory_order_acquire) ||
                !m_acceptMotion.load(std::memory_order_acquire) ||
                m_serviceStop.load(std::memory_order_acquire)) {
              return;
            }
            if (next.source_stamp_ns > 0 &&
                next.source_stamp_ns <= m_serviceBoundaryNs.load(std::memory_order_acquire)) {
              return;  // A delayed sample from before the completed Stop.
            }
            next.epoch = m_epoch.load(std::memory_order_acquire);
            next.sequence = m_nextSequence.fetch_add(1);
            const auto boundary =
                m_sourceBoundaryNs.load(std::memory_order_acquire);
            // The controller node and the controller-manager trigger clock
            // receive /clock independently.  Do not compare the publisher
            // stamp with this callback's node clock: either subscription can
            // be one simulation tick ahead.  update() applies the strict
            // source-time check against its authoritative i_time immediately
            // before writing command interfaces.  The activation boundary is
            // still safe to check here because it is fixed for this epoch.
            if (!validMotion(next) || next.source_stamp_ns <= boundary) {
              publishStopFence(next.sequence, next.epoch);
              return;
            }
            m_commandBox.set(next);
          });
  m_boundReaderEpoch.store(reader, std::memory_order_release);
}

// Non-realtime only, with m_inputMutex held. A new volatile DDS reader
// cannot receive the previous reader's history. A callback already taken
// from that reader still carries its old identity.
void OnRobotRealtimeController::refreshMotionReader() {
  const auto reader = m_readerEpoch.load(std::memory_order_acquire);
  if (reader == m_boundReaderEpoch.load() || !m_acceptMotion.load() || m_serviceStop.load()) return;
  try {
    bindMotionReader(reader);
  } catch (const std::exception &error) {
    RCLCPP_ERROR_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 5000,
                          "Cannot renew realtime motion subscription: %s", error.what());
  }
}

controller_interface::CallbackReturn
OnRobotRealtimeController::on_activate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(m_inputMutex);
  m_serviceStop.store(0, std::memory_order_release);
  m_confirmedServiceStop.store(0);
  m_requestedServiceStop = 0;
  m_serviceBoundaryNs.store(0, std::memory_order_release);
  m_dispatchedServiceStop = 0;
  m_acceptMotion.store(false, std::memory_order_release);
  m_epoch.fetch_add(1, std::memory_order_acq_rel);
  // Do not accept motion until the first update() cycle records the activation
  // timestamp and successfully writes Stop. Use the controller-manager clock
  // supplied to update(), not a separate clock read during activation.
  m_activationBoundaryPending = true;
  m_controllerActive = true;
  m_hasUpdate = false;
  m_lastUpdateSteadyNs = 0;
  // Old box contents are deliberately not read or cleared here: the epoch
  // check in update makes them inert without taking the producer mutex.
  m_cachedValid = false;
  m_seenSequence = 0;
  m_lastRosNowNs = 0;
  m_lastStatePublish = rclcpp::Time(0);
  m_appliedSequence = 0;
  m_stopPending = true;
  m_stopSequence = nextSequence();
  captureDiagnosticSnapshot(false);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
OnRobotRealtimeController::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(m_inputMutex);
  m_serviceStop.store(0, std::memory_order_release);
  // Close admission and advance the epoch before touching the interfaces.
  // A callback which straddles this transition is rejected by update.
  m_acceptMotion.store(false, std::memory_order_release);
  m_epoch.fetch_add(1, std::memory_order_acq_rel);
  m_activationBoundaryPending = false;
  m_cachedValid = false;
  m_controllerActive = false;
  m_stopPending = true;
  m_stopSequence = nextSequence();
  if (writeStop(m_stopSequence)) {
    m_appliedSequence = m_stopSequence;
    m_stopPending = false;
    captureDiagnosticSnapshot(false);
    return controller_interface::CallbackReturn::SUCCESS;
  }
  // An interface failure must be reported rather than
  // claiming that deactivation confirmed a physical Stop.
  captureDiagnosticSnapshot(false);
  return controller_interface::CallbackReturn::ERROR;
}

controller_interface::CallbackReturn
OnRobotRealtimeController::on_cleanup(const rclcpp_lifecycle::State &) {
  m_acceptMotion.store(false, std::memory_order_release);
  m_controllerActive = false;
  m_diagnosticTimer.reset();
  {
    std::lock_guard<std::mutex> diagnostics_lock(m_diagnosticMutex);
    m_diagnosticPublisher.reset();
  }
  m_diagnosticBox.set(DiagnosticSnapshot{});
  m_readerTimer.reset();
  {
    std::lock_guard<std::mutex> lock(m_inputMutex);
    m_subscription.reset();
  }
  m_stopService.reset();
  m_stopStatusService.reset();
  m_statePublisher.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
OnRobotRealtimeController::on_shutdown(const rclcpp_lifecycle::State &i_state) {
  return on_cleanup(i_state);
}

controller_interface::return_type
OnRobotRealtimeController::update(const rclcpp::Time &i_time,
                                  const rclcpp::Duration &) {
  m_hasUpdate = true;
  const auto steady = steadyNowNs();
  const auto previousUpdate = m_lastUpdateSteadyNs.exchange(steady, std::memory_order_relaxed);
  const int64_t ros_now_ns = i_time.nanoseconds();
  // A receipt describes one continuous, healthy feedback session. Do not
  // advertise an old success through a disconnect, clock reset, or stale data.
  if (m_confirmedServiceStop.load(std::memory_order_relaxed)) {
    if (stateValue(kFault) != 0.0 || stateValue(kActiveMode) != 0.0 ||
        stateValue(kReconnects) != m_stopReconnects || !recentStopSample(stateValue(kSampleAge)) ||
        counterStateValue(stateValue(kSample)) < m_stopSample ||
        (m_rgStandstill && (!rgStopFeedbackValid() ||
          !m_rgStandstill->retain(stateValue(kAperture), stateValue(kAngle)))) ||
        std::chrono::nanoseconds(steady - previousUpdate) > kStopFeedbackAge ||
        ros_now_ns < m_lastRosNowNs) {
      m_confirmedServiceStop.store(0, std::memory_order_release);
    }
  }
  // Source clock rollback is a command boundary.  It invalidates both the
  // coalesced box entry and the RT-local cache without waiting for a callback.
  if (m_lastRosNowNs != 0 && ros_now_ns < m_lastRosNowNs) {
    m_epoch.fetch_add(1, std::memory_order_acq_rel);
    m_sourceBoundaryNs.store(ros_now_ns, std::memory_order_release);
    m_serviceBoundaryNs.store(ros_now_ns, std::memory_order_release);
    m_cachedValid = false;
    m_stopInterrupted = true;
    m_lastStatePublish = rclcpp::Time(0);
    requestStop();
  }
  m_lastRosNowNs = ros_now_ns;

  // The service and topic are independent DDS endpoints. A motion callback
  // that arrives later need not be a command the operator sent later.
  auto serviceStop = m_serviceStop.load(std::memory_order_acquire);
  if (serviceStop) {
    m_cachedValid = false;
    m_serviceBoundaryNs.store(std::max(ros_now_ns, m_serviceBoundaryNs.load()),
                              std::memory_order_release);
    if (m_dispatchedServiceStop != serviceStop) {
      // A reloaded controller may start numbering again while the hardware
      // still reports an old receipt. Never issue that same token as proof.
      m_serviceHardwareToken = nextSequence();
      if (stateValue(kStopAck) == static_cast<double>(m_serviceHardwareToken))
        m_serviceHardwareToken = nextSequence();
      if (!writeStop(m_serviceHardwareToken)) {
        captureDiagnosticSnapshot(true);
        return controller_interface::return_type::ERROR;
      }
      m_dispatchedServiceStop = serviceStop;
      m_appliedSequence = m_serviceHardwareToken;
      m_seenSequence = std::max(m_seenSequence, m_serviceHardwareToken);
      m_stopSample = counterStateValue(stateValue(kSample));
      m_stopReconnects = stateValue(kReconnects);
      m_hasStopPosition = false;
      if (m_rgStandstill) m_rgStandstill->reset();
      m_rgStopRequestedNs = steady;
      m_stopInterrupted = false;
      m_stopPending = false;
    } else if (stoppedOnNewSample(m_serviceHardwareToken)) {
      // Retire both unread DDS samples and callbacks already taken from the
      // old subscription, even if a publisher's /clock was ahead of ours.
      m_readerEpoch.store(m_dispatchedServiceStop, std::memory_order_release);
      // Do not open the gate if another service request just replaced ours.
      if (m_serviceStop.compare_exchange_strong(serviceStop, 0, std::memory_order_acq_rel)) {
        // A publisher may have stamped a jog after this update began, but
        // before admission reopened. Recheck this cutoff at dispatch too:
        // a racing subscriber can have copied that jog into the command box.
        const auto reopened = get_node()->get_clock()->now().nanoseconds();
        m_serviceBoundaryNs.store(std::max(reopened, m_serviceBoundaryNs.load()),
                                  std::memory_order_release);
        m_confirmedServiceStop.store(m_dispatchedServiceStop, std::memory_order_release);
      }
    }
    captureDiagnosticSnapshot(true);
    return publishState(i_time);
  }

  // A failed nonblocking read means contention, not missing input.  Keep
  // evaluating the last accepted command from its original receipt time.
  const auto pending = m_commandBox.try_get();
  if (pending && pending->valid && pending->sequence > m_seenSequence) {
    m_seenSequence = pending->sequence;
    if (pending->epoch == m_epoch.load(std::memory_order_acquire) &&
        m_acceptMotion.load(std::memory_order_acquire) &&
        pending->source_stamp_ns > m_serviceBoundaryNs.load(std::memory_order_acquire)) {
      m_cachedCommand = *pending;
      m_cachedValid = true;
    }
  }

  const uint64_t fence_sequence =
      m_stopFenceSequence.load(std::memory_order_acquire);
  const uint64_t fence_epoch = m_stopFenceEpoch.load(std::memory_order_relaxed);
  if (fence_sequence > m_appliedSequence &&
      fence_epoch == m_epoch.load(std::memory_order_acquire)) {
    if (!m_cachedValid || m_cachedCommand.sequence <= fence_sequence) {
      m_cachedValid = false;
    }
    m_stopPending = true;
    m_stopSequence = fence_sequence;
  }

  // Stop has priority over a motion published after it.  Leave that motion
  // cached for the next update, which preserves the explicit input order.
  if (m_stopPending && m_stopSequence != m_appliedSequence) {
    if (!writeStop(m_stopSequence)) {
      captureDiagnosticSnapshot(true);
      return controller_interface::return_type::ERROR;
    }
    m_appliedSequence = m_stopSequence;
    m_stopPending = false;
    if (!m_cachedValid || m_cachedCommand.sequence <= m_stopSequence) {
      m_cachedValid = false;
    }
    if (m_activationBoundaryPending) {
      m_sourceBoundaryNs.store(ros_now_ns, std::memory_order_release);
      m_activationBoundaryPending = false;
      m_acceptMotion.store(true, std::memory_order_release);
    }
    captureDiagnosticSnapshot(true);
    return publishState(i_time);
  }

  if (m_cachedValid) {
    // Sample after reading the command box. A callback may have delivered
    // this command after update() started; that is not a clock reversal.
    const int64_t steady_now_ns = steadyNowNs();
    const auto reason =
        expirationReason(m_cachedCommand, ros_now_ns, steady_now_ns);
    if (reason != WatchdogReason::None) {
      // Source time wins when both watchdogs expire in the same update.
      // Expiring the cache here makes this a single event even if Stop must
      // be retried on later updates.
      recordWatchdogStop(reason);
      m_cachedValid = false;
      requestStop();
    } else if (!validMotion(m_cachedCommand) ||
               m_cachedCommand.source_stamp_ns <=
                   m_sourceBoundaryNs.load(std::memory_order_acquire) ||
               ros_now_ns < m_cachedCommand.source_stamp_ns ||
               steady_now_ns < m_cachedCommand.received_at_steady_ns) {
      // Malformed, boundary-old, future-stamped and clock-reversal inputs
      // still request Stop, but are not command-timeout events by themselves.
      m_cachedValid = false;
      requestStop();
    } else if (m_cachedCommand.sequence > m_appliedSequence &&
               m_cachedCommand.sequence > fence_sequence) {
      // The service may have closed admission since this update read the
      // command box. Serialize only the final handoff; update never waits.
      std::unique_lock lock(m_serviceDispatchMutex, std::try_to_lock);
      if (!lock.owns_lock() || m_serviceStop.load(std::memory_order_acquire)) {
        captureDiagnosticSnapshot(true);
        return publishState(i_time);
      }
      const auto &command = m_cachedCommand;
      const double velocity = m_rgCoordinateProfile
                                  ? command.mechanism_angular_velocity
                                  : command.task_velocity;
      const bool mode_written =
          writeInterface(kMode, static_cast<double>(command.mode));
      const bool position_written =
          writeInterface(kTaskPosition, command.task_position);
      const bool velocity_written = writeInterface(kTaskVelocity, velocity);
      const bool force_written = writeInterface(kForce, command.force);
      const bool sequence_written =
          mode_written && position_written && velocity_written &&
          force_written &&
          writeInterface(kSequence, static_cast<double>(command.sequence));
      if (!sequence_written) {
        m_cachedValid = false;
        requestStop();
        // A failed payload write may have changed some command fields.  Try
        // the Stop immediately as well as retaining the pending fence for a
        // later update; the failed motion sequence is never committed.
        if (writeStop(m_stopSequence)) {
          m_appliedSequence = m_stopSequence;
          m_stopPending = false;
        }
        captureDiagnosticSnapshot(true);
        return controller_interface::return_type::ERROR;
      }
      m_appliedSequence = command.sequence;
      m_confirmedServiceStop.store(0, std::memory_order_release);
      m_stopPending = false;
    }
  }

  if (m_stopPending && m_stopSequence != m_appliedSequence) {
    if (!writeStop(m_stopSequence)) {
      captureDiagnosticSnapshot(true);
      return controller_interface::return_type::ERROR;
    }
    m_appliedSequence = m_stopSequence;
    m_stopPending = false;
  }

  captureDiagnosticSnapshot(true);
  return publishState(i_time);
}

controller_interface::return_type
OnRobotRealtimeController::publishState(const rclcpp::Time &i_time) {

  const auto controllerRateHz = get_update_rate();
  const bool publishEveryUpdate =
      controllerRateHz > 0 && m_statePublishRateHz >= controllerRateHz;
  if (publishEveryUpdate || !m_lastStatePublish.nanoseconds() ||
      (i_time - m_lastStatePublish).seconds() >= 1.0 / m_statePublishRateHz) {
    if (!m_statePublisher->trylock()) {
      return controller_interface::return_type::OK;
    }
    auto &state = m_statePublisher->msg_;
    state.header.stamp = i_time;
    state.sample_sequence = counterStateValue(stateValue(19));
    const double sampleAge = stateValue(20);
    const bool ageValid =
        std::isfinite(sampleAge) && sampleAge >= 0.0 &&
        sampleAge < static_cast<double>(std::numeric_limits<int32_t>::max());
    state.sample_age =
        rclcpp::Duration::from_seconds(ageValid ? sampleAge : -1.0);
    const bool sampleAvailable = ageValid && state.sample_sequence > 0;
    state.mechanism_linear_position_valid = false;
    state.mechanism_linear_velocity_valid = false;
    state.mechanism_angular_position_valid = false;
    state.mechanism_angular_velocity_valid = false;
    if (m_rgCoordinateProfile) {
      const double position = stateValue(0);
      const double velocity = stateValue(1);
      state.mechanism_angular_position_valid =
          sampleAvailable && stateValue(2) > 0.5;
      state.mechanism_angular_velocity_valid =
          sampleAvailable && stateValue(3) > 0.5;
      state.mechanism_angular_position =
          validStateValue(position, state.mechanism_angular_position_valid);
      state.mechanism_angular_velocity =
          validStateValue(velocity, state.mechanism_angular_velocity_valid);
    } else {
      const double position = stateValue(0);
      const double velocity = stateValue(1);
      state.mechanism_linear_position_valid =
          sampleAvailable && stateValue(2) > 0.5;
      state.mechanism_linear_velocity_valid =
          sampleAvailable && stateValue(3) > 0.5;
      state.mechanism_linear_position =
          validStateValue(position, state.mechanism_linear_position_valid);
      state.mechanism_linear_velocity =
          validStateValue(velocity, state.mechanism_linear_velocity_valid);
    }
    const double taskPosition = stateValue(4);
    const double taskVelocity = stateValue(5);
    state.task_position_valid = sampleAvailable && stateValue(6) > 0.5;
    state.task_velocity_valid = sampleAvailable && std::isfinite(taskVelocity);
    state.task_position =
        validStateValue(taskPosition, state.task_position_valid);
    state.task_velocity =
        validStateValue(taskVelocity, state.task_velocity_valid);
    const double force = stateValue(7);
    state.force_valid = sampleAvailable && stateValue(8) > 0.5;
    state.force = validStateValue(force, state.force_valid);
    const auto sessionMode = static_cast<uint8_t>(stateValue(9));
    state.realtime_active = sessionMode >= 2;
    state.active_mode = state.realtime_active
                            ? static_cast<uint8_t>(sessionMode - 1)
                            : onrobot_gripper_msgs::msg::RealtimeState::IDLE;
    state.faulted = stateValue(10) > 0.5;
    state.successful_cycles = counterStateValue(stateValue(11));
    state.failed_cycles = counterStateValue(stateValue(12));
    state.missed_deadlines = counterStateValue(stateValue(13));
    state.watchdog_stops = counterStateValue(stateValue(14));
    state.last_cycle_duration = stateValue(15);
    state.requested_command_sequence = counterStateValue(stateValue(16));
    state.applied_command_sequence = counterStateValue(stateValue(17));
    state.reconnects = counterStateValue(stateValue(18));
    m_statePublisher->unlockAndPublish();
    m_lastStatePublish = i_time;
  }
  return controller_interface::return_type::OK;
}

bool OnRobotRealtimeController::writeInterface(std::size_t i_index,
                                               double i_value) {
  return i_index < command_interfaces_.size() && std::isfinite(i_value) &&
         command_interfaces_[i_index].set_value(i_value);
}

bool OnRobotRealtimeController::writeStop(uint64_t i_sequence) {
  // Selector-first is deliberate: do not advance the sequence if Stop could
  // not replace a potentially actionable motion selector.
  if (!writeInterface(kMode, -1.0)) {
    return false;
  }
  return writeInterface(kSequence, static_cast<double>(i_sequence));
}

double OnRobotRealtimeController::stateValue(std::size_t i_index) const {
  if (i_index >= state_interfaces_.size()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return state_interfaces_[i_index].get_optional<double>().value_or(
      std::numeric_limits<double>::quiet_NaN());
}

void OnRobotRealtimeController::requestStop() {
  m_stopPending = true;
  m_stopSequence = nextSequence();
}

void OnRobotRealtimeController::queueStop() {
  std::lock_guard<std::mutex> lock(m_inputMutex);
  if (m_serviceStop.load(std::memory_order_acquire)) return;
  publishStopFence(nextSequence(), m_epoch.load(std::memory_order_acquire));
}

bool OnRobotRealtimeController::rgStopFeedbackValid() const {
  const double valid = stateValue(kVelocityValid);
  return stateValue(kApertureValid) > 0.5 && stateValue(kAngleValid) > 0.5 &&
      std::isfinite(stateValue(kAperture)) && std::isfinite(stateValue(kAngle)) &&
      (valid == 0.0 || (valid > 0.5 &&
       std::abs(stateValue(kVelocity)) <= m_rgStandstill->speedLimit()));
}

bool OnRobotRealtimeController::stoppedOnNewSample(uint64_t token) {
  const auto sample = counterStateValue(stateValue(kSample));
  const double position = stateValue(kAperture);
  if (stateValue(kFault) > 0.5 || stateValue(kReconnects) != m_stopReconnects ||
      (sample && sample < m_stopSample)) {
    m_stopInterrupted = true;
  }
  if (m_stopInterrupted || stateValue(kStopAck) != static_cast<double>(token) ||
      stateValue(kActiveMode) != 0.0 || stateValue(kFault) != 0.0 ||
      !recentStopSample(stateValue(kSampleAge)) || !(stateValue(kApertureValid) > 0.5) ||
      !std::isfinite(position) || !sample || sample < m_stopSample ||
      (m_rgStandstill && !rgStopFeedbackValid())) {
    m_hasStopPosition = false;
    if (m_rgStandstill) m_rgStandstill->reset();
    return false;
  }
  if (sample == m_stopSample) return false;
  m_stopSample = sample;
  if (m_rgStandstill) {
    const auto acquired = steadyNowNs() - static_cast<int64_t>(stateValue(kSampleAge) * 1e9);
    if (acquired < m_rgStopRequestedNs) {
      m_rgStandstill->reset();
      return false;
    }
    return m_rgStandstill->observe(acquired, position, stateValue(kAngle));
  }
  const bool stable = m_hasStopPosition && std::abs(position - m_stopPosition) <= 1e-5;
  m_stopPosition = position;
  m_hasStopPosition = true;
  // Some devices do not report velocity at rest. In that case use two
  // advancing aperture observations, never a default velocity of zero.
  const double velocityValid = stateValue(kVelocityValid);
  return stable && (velocityValid == 0.0 ||
                    (velocityValid > 0.5 &&
                     std::abs(stateValue(kVelocity)) <= (m_rgCoordinateProfile ? 1e-3 : 1e-4)));
}

bool OnRobotRealtimeController::validMotion(
    const PendingCommand &i_command) const {
  using Command = onrobot_gripper_msgs::msg::RealtimeCommand;
  if (i_command.mode != Command::POSITION &&
      i_command.mode != Command::VELOCITY &&
      i_command.mode != Command::FORCE_POSITION &&
      i_command.mode != Command::FORCE_VELOCITY) {
    return false;
  }
  if (!std::isfinite(i_command.task_position) ||
      !std::isfinite(i_command.force)) {
    return false;
  }
  const double velocity = m_rgCoordinateProfile
                              ? i_command.mechanism_angular_velocity
                              : i_command.task_velocity;
  if (!std::isfinite(velocity)) {
    return false;
  }
  if (!m_rgCoordinateProfile && i_command.force < 0.0) {
    return false;
  }
  // Firmware-dependent force minima are checked by the hardware SDK. Current
  // 2FG7 accepts zero (opening ignores force; closing uses its minimum).
  // Stop remains a separate event, never a zero-valued motion command.
  // RG realtime velocity is a pure angular-velocity selector and has no
  // force target. RG position does carry force, so reject its zero default
  // before it can reach the hardware adapter and SDK.
  if (m_rgCoordinateProfile && i_command.mode == Command::POSITION &&
      i_command.force <= 0.0) {
    return false;
  }
  if (!m_rgCoordinateProfile &&
      (i_command.mode == Command::POSITION ||
       i_command.mode == Command::FORCE_POSITION) &&
      i_command.task_velocity < 0.0) {
    return false;
  }
  if (m_rgCoordinateProfile && (i_command.mode == Command::FORCE_POSITION ||
                                i_command.mode == Command::FORCE_VELOCITY)) {
    return false;
  }
  return i_command.source_stamp_ns > 0 && i_command.received_at_steady_ns > 0;
}

OnRobotRealtimeController::WatchdogReason
OnRobotRealtimeController::expirationReason(const PendingCommand &i_command,
                                            int64_t i_ros_now_ns,
                                            int64_t i_steady_now_ns) const {
  if (!validMotion(i_command) ||
      i_command.source_stamp_ns <=
          m_sourceBoundaryNs.load(std::memory_order_acquire) ||
      i_ros_now_ns < i_command.source_stamp_ns ||
      i_steady_now_ns < i_command.received_at_steady_ns) {
    return WatchdogReason::None;
  }
  const auto timeout_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(m_timeout).count();
  const bool source_expired =
      i_ros_now_ns >= i_command.source_stamp_ns &&
      i_ros_now_ns - i_command.source_stamp_ns > timeout_ns;
  const bool receipt_expired =
      i_steady_now_ns >= i_command.received_at_steady_ns &&
      i_steady_now_ns - i_command.received_at_steady_ns > timeout_ns;
  if (source_expired) {
    return WatchdogReason::SourceTimestampTimeout;
  }
  return receipt_expired ? WatchdogReason::SteadyReceiptTimeout
                         : WatchdogReason::None;
}

void OnRobotRealtimeController::recordWatchdogStop(WatchdogReason i_reason) {
  if (m_controllerWatchdogStops < std::numeric_limits<uint64_t>::max()) {
    ++m_controllerWatchdogStops;
  }
  m_lastWatchdogReason = i_reason;
}

void OnRobotRealtimeController::captureDiagnosticSnapshot(
    bool i_capture_backend_state) {
  if (i_capture_backend_state) {
    const double backend_count = stateValue(14);
    m_backendWatchdogStopsValid = std::isfinite(backend_count) &&
                                  backend_count >= 0.0 &&
                                  backend_count < std::ldexp(1.0, 64);
    m_backendWatchdogStops = counterStateValue(backend_count);
  }
  DiagnosticSnapshot snapshot;
  snapshot.controller_watchdog_stops = m_controllerWatchdogStops;
  snapshot.backend_watchdog_stops = m_backendWatchdogStops;
  snapshot.last_update_steady_ns = m_lastUpdateSteadyNs;
  snapshot.last_watchdog_reason = static_cast<uint8_t>(m_lastWatchdogReason);
  snapshot.backend_watchdog_stops_valid = m_backendWatchdogStopsValid;
  snapshot.controller_active = m_controllerActive;
  snapshot.has_update = m_hasUpdate;
  snapshot.cached_command_valid = m_cachedValid;
  snapshot.valid = true;
  if (i_capture_backend_state) {
    // update() must never wait for the diagnostics reader. A later update
    // will publish any snapshot skipped while its small copy is in progress.
    m_diagnosticBox.try_set(snapshot);
  } else {
    // Lifecycle callbacks have no next update after deactivation. Deliver
    // their final state reliably; the reader holds this lock only to copy,
    // never while formatting or publishing ROS messages.
    m_diagnosticBox.set(snapshot);
  }
}

void OnRobotRealtimeController::publishDiagnostics() {
  std::lock_guard<std::mutex> diagnostics_lock(m_diagnosticMutex);
  if (!m_diagnosticPublisher) {
    return;
  }
  const auto snapshot = m_diagnosticBox.try_get();
  if (!snapshot || !snapshot->valid) {
    return;
  }

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_node()->now();
  const auto now_steady_ns = steadyNowNs();
  double update_age_s = -1.0;
  if (snapshot->has_update && snapshot->last_update_steady_ns > 0 &&
      now_steady_ns >= snapshot->last_update_steady_ns) {
    update_age_s =
        static_cast<double>(now_steady_ns - snapshot->last_update_steady_ns) *
        1e-9;
  }
  const double stale_after_s = std::max(2.0, 3.0 / m_diagnosticRateHz);
  const bool stale = snapshot->controller_active &&
                     std::isfinite(update_age_s) && update_age_s >= 0.0 &&
                     update_age_s > stale_after_s;

  std::string command_state;
  uint8_t level = diagnostic_msgs::msg::DiagnosticStatus::OK;
  std::string message;
  if (!snapshot->controller_active) {
    command_state = "inactive";
    message = "controller inactive";
  } else if (!snapshot->has_update) {
    command_state = "waiting_for_update";
    level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    message = "waiting for first controller update";
  } else if (stale) {
    command_state = "stale";
    level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
    message = "controller updates are stale";
  } else if (snapshot->cached_command_valid) {
    command_state = "command_cached";
    message = "valid realtime command cached";
  } else {
    command_state = "waiting_for_command";
    message = "waiting for a fresh realtime command";
  }

  const char *last_watchdog_reason = "none";
  switch (static_cast<WatchdogReason>(snapshot->last_watchdog_reason)) {
  case WatchdogReason::SourceTimestampTimeout:
    last_watchdog_reason = "source_timestamp_timeout";
    break;
  case WatchdogReason::SteadyReceiptTimeout:
    last_watchdog_reason = "steady_receipt_timeout";
    break;
  case WatchdogReason::None:
    break;
  }

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name =
      get_node()->get_fully_qualified_name() + std::string("/command_watchdog");
  status.hardware_id = get_node()->get_fully_qualified_name();
  status.level = level;
  status.message = std::move(message);
  status.values = {
      diagnosticValue("controller_watchdog_stops",
                      std::to_string(snapshot->controller_watchdog_stops)),
      diagnosticValue("backend_watchdog_stops",
                      snapshot->backend_watchdog_stops_valid
                          ? std::to_string(snapshot->backend_watchdog_stops)
                          : "N/A"),
      diagnosticValue("backend_watchdog_stops_valid",
                      snapshot->backend_watchdog_stops_valid ? "true"
                                                             : "false"),
      diagnosticValue("last_watchdog_reason", last_watchdog_reason),
      diagnosticValue("controller_active",
                      snapshot->controller_active ? "true" : "false"),
      diagnosticValue("command_state", command_state),
      diagnosticValue("controller_update_age_s",
                      update_age_s >= 0.0 ? std::to_string(update_age_s)
                                          : "N/A"),
  };
  array.status.push_back(std::move(status));
  m_diagnosticPublisher->publish(array);
}

uint64_t OnRobotRealtimeController::nextSequence() {
  return m_nextSequence.fetch_add(1, std::memory_order_relaxed);
}

void OnRobotRealtimeController::publishStopFence(uint64_t i_sequence,
                                                 uint64_t i_epoch) {
  m_stopFenceEpoch.store(i_epoch, std::memory_order_relaxed);
  m_stopFenceSequence.store(i_sequence, std::memory_order_release);
}

} // namespace onrobot_gripper_controllers

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_controllers::OnRobotRealtimeController,
                       controller_interface::ControllerInterface)
