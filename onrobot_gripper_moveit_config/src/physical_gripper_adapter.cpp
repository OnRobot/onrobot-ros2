#include <algorithm>
#include <chrono>
#include <csignal>
#include <cmath>
#include <memory>
#include <map>
#include <functional>
#include <type_traits>
#include <yaml-cpp/yaml.h>
#include <onrobot_gripper_description/three_finger_geometry.hpp>
#include <onrobot_gripper_msgs/action/three_finger_command.hpp>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>

#include <control_msgs/action/parallel_gripper_command.hpp>
#include <control_msgs/msg/float64_values.hpp>
#include <onrobot_gripper_description/gripper_profile.hpp>
#include <onrobot_gripper_msgs/msg/gripper_state.hpp>
#include <onrobot_gripper_msgs/msg/contact_spans.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace {
using Action = control_msgs::action::ParallelGripperCommand;
using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;
using ClientHandle = rclcpp_action::ClientGoalHandle<Action>;
using ThreeAction = onrobot_gripper_msgs::action::ThreeFingerCommand;
using ThreeState = onrobot_gripper_msgs::msg::ThreeFingerState;
using Geometry = onrobot_gripper_description::ThreeFingerGeometry;
using Profile = onrobot_gripper_description::GripperProfile;
using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using State = onrobot_gripper_msgs::msg::GripperState;
using Contacts = onrobot_gripper_msgs::msg::ContactSpans;
volatile std::sig_atomic_t interrupted = 0;
void handleSignal(int) { interrupted = 1; }

double secondsSince(Time value) {
  return std::chrono::duration<double>(Clock::now() - value).count();
}

// All state belongs to the default mutually-exclusive callback group. No
// detached workers, blocking device calls, or additional hardware owner.
class PhysicalGripperAdapter : public rclcpp::Node {
public:
  PhysicalGripperAdapter() : Node("physical_gripper_adapter") {
    rcl_interfaces::msg::ParameterDescriptor immutable;
    immutable.read_only = true;
    const auto configuration = declare_parameter<std::string>("three_finger_configuration", "", immutable);
    three_ = !configuration.empty();
    std::string expected;
    if (three_) {
      geometry_ = std::make_unique<Geometry>(Geometry::resolved(configuration));
      model_ = YAML::Load(configuration)["model"].as<std::string>();
    } else {
      const auto path = declare_parameter<std::string>("profile", "");
      const auto text = declare_parameter<std::string>("profile_yaml", "");
      if (path.empty() == text.empty())
        throw std::invalid_argument("provide exactly one of profile and profile_yaml");
      profile_ = std::make_unique<Profile>(text.empty() ? Profile::load(path) : Profile::loadText(text));
      expected = declare_parameter<std::string>("profile_hash", "");
      if (expected.empty() || expected != profile_->profileHash())
        throw std::invalid_argument("profile_hash must match the resolved profile");
      model_ = profile_->model();
    }
    const bool linear = model_.rfind("2fg", 0) == 0;
    const auto prefix = declare_parameter<std::string>("joint_prefix", "");
    physical_joint_ = prefix + (three_ ? "finger_angle" : (linear ? "finger_stroke" : "finger_joint"));
    task_joint_ = prefix + (three_ ? "grip_diameter" : "grip_stroke");
    const auto direction = declare_parameter<std::string>("grip_direction", "external", immutable);
    internal_ = direction == "internal";
    internal_offset_ = declare_parameter<double>(
        "internal_span_offset_m", std::numeric_limits<double>::quiet_NaN(), immutable);
    if ((direction != "external" && !internal_) ||
        (!three_ && internal_ && (!linear || !std::isfinite(internal_offset_) || internal_offset_ <= 0)))
      throw std::invalid_argument("internal planning requires an explicit 2FG outer-contact offset");
    action_joint_ = internal_ ? task_joint_ + "/internal_span" : task_joint_;
    freshness_s_ = declare_parameter<double>("state_timeout_s", 0.5);
    timeout_s_ = declare_parameter<double>("goal_timeout_s", 20.0);
    agreement_ = declare_parameter<double>("joint_agreement_tolerance", linear ? 0.00025 : 0.003);
    task_goal_tolerance_m_ = declare_parameter<double>("task_goal_tolerance_m", three_ ? 0.003 : 0.001, immutable);
    for (double value : {freshness_s_, timeout_s_, agreement_, task_goal_tolerance_m_}) {
      if (!std::isfinite(value) || value <= 0.0)
        throw std::invalid_argument("adapter timeouts and tolerance must be positive and finite");
    }
    if (three_) {
      three_client_ = rclcpp_action::create_client<ThreeAction>(this,
          declare_parameter<std::string>("task_action", "diameter_controller/command"));
      three_sub_ = create_subscription<ThreeState>(
          declare_parameter<std::string>("three_finger_state_topic", "diameter_controller/state"),
          rclcpp::SensorDataQoS(), [this](ThreeState::ConstSharedPtr state, const rclcpp::MessageInfo &info) {
            if (state->model != model_ || state->task_resource != task_joint_) {
              three_usable_ = false;
              return;
            }
            const auto &gid = info.get_rmw_message_info().publisher_gid;
            const std::string publisher(reinterpret_cast<const char *>(gid.data), sizeof(gid.data));
            if (publisher != three_publisher_) {
              if (!three_publisher_.empty() && active_) latched_ = true;
              evidence_.clear();
              ++evidence_epoch_;
              three_publisher_ = publisher;
              three_sequence_ = 0;
              three_usable_ = false;
            }
            const bool advanced = state->sample_sequence > three_sequence_;
            if (advanced) {
              three_sequence_ = state->sample_sequence;
              three_sample_received_ = Clock::now();
              three_usable_ = true;
            }
            three_received_ = Clock::now();
            three_state_ = state;
            if (state->sample_sequence != three_sequence_ || !validThree(*state)) three_usable_ = false;
            if (three_usable_) remember(state, advanced);
            else evidence_.clear();
          });
    } else {
      client_ = rclcpp_action::create_client<Action>(
          this, declare_parameter<std::string>("task_action", internal_
              ? "internal_gripper_controller/gripper_cmd" : "gripper_controller/gripper_cmd"));
    }
    if (internal_ && !three_) contact_sub_ = create_subscription<Contacts>(
        declare_parameter<std::string>("contact_spans_topic", "gripper_state_broadcaster/contact_spans"),
        rclcpp::SensorDataQoS(), [this](Contacts::ConstSharedPtr spans) {
          if (!contacts_ || contacts_->sample_sequence != spans->sample_sequence)
            contact_sample_received_ = Clock::now();
          contact_received_ = Clock::now();
          contact_delivery_s_ = deliveryDelay(spans->header.stamp);
          contacts_ = spans;
        });
    state_sub_ = create_subscription<State>(
        declare_parameter<std::string>("state_topic", "gripper_state_broadcaster/state"),
        rclcpp::SensorDataQoS(), [this](State::ConstSharedPtr state, const rclcpp::MessageInfo &info) {
          if (state->task_resource != task_joint_ || state->model != model_ ||
              state->physical_joint_name != physical_joint_) {
            sample_usable_ = false;
            return;
          }
          const auto &gid = info.get_rmw_message_info().publisher_gid;
          const std::string publisher(reinterpret_cast<const char *>(gid.data), sizeof(gid.data));
          if (publisher != state_publisher_) {
            if (three_ && !state_publisher_.empty() && active_) latched_ = true;
            if (three_) { evidence_.clear(); ++evidence_epoch_; }
            state_publisher_ = publisher;
            last_sample_sequence_ = 0;
            sample_usable_ = false;
          }
          const bool advanced = state->sample_sequence > last_sample_sequence_;
          if (advanced) {
            last_sample_sequence_ = state->sample_sequence;
            sample_received_ = Clock::now();
            sample_usable_ = true;
          }
          state_received_ = Clock::now();
          if (!three_) state_delivery_s_ = deliveryDelay(state->header.stamp);
          state_ = state;
          // A later status update can invalidate the cached measurement. A
          // duplicate healthy status must not restore it without new feedback.
          if (!(three_ ? validGeneric() : healthy())) sample_usable_ = false;
          if (three_) {
            if (sample_usable_) remember(state, advanced);
            else evidence_.clear();
          }
        });
    if (!three_) limits_sub_ = create_subscription<control_msgs::msg::Float64Values>(
        declare_parameter<std::string>("limits_topic", "parallel_gripper_limit_broadcaster/values"),
        rclcpp::SensorDataQoS(), [this](control_msgs::msg::Float64Values::ConstSharedPtr message) {
          const auto &v = message->values;
          if (v.size() != 2 || !std::isfinite(v[0]) || !std::isfinite(v[1]) ||
              v[0] < 0.0 || v[0] >= v[1]) {
            limits_.reset();
          } else {
            limits_ = std::make_pair(v[0], v[1]);
          }
          limits_received_ = Clock::now();
        });
    server_ = rclcpp_action::create_server<Action>(
        this, declare_parameter<std::string>("physical_action", "physical_gripper_controller/gripper_cmd"),
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
          try {
            if (latched_ || pending_ || !healthy() || !downstreamReady() ||
                (three_ && !active_ && !threeIdle()))
              throw std::invalid_argument("fresh matching geometry/state and an idle action slot are required");
            const auto &command = goal->command;
            if (command.name != std::vector<std::string>{physical_joint_} ||
                command.position.size() != 1 || !command.velocity.empty() || !command.effort.empty())
              throw std::invalid_argument("use the physical joint name, one position and empty velocity/effort arrays");
            validateTarget(command.position[0]);
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          } catch (const std::exception &error) {
            RCLCPP_WARN(get_logger(), "Planning goal rejected: %s", error.what());
            return rclcpp_action::GoalResponse::REJECT;
          }
        },
        [this](std::shared_ptr<ServerHandle> goal) {
          if (pending_ == goal) return rclcpp_action::CancelResponse::ACCEPT;
          if (active_ && active_->upstream == goal) {
            requestCancel(active_);
            return rclcpp_action::CancelResponse::ACCEPT;
          }
          return rclcpp_action::CancelResponse::REJECT;
        },
        [this](std::shared_ptr<ServerHandle> goal) {
          // Preemption is bounded to one pending request. Do not submit the new
          // command until the previous downstream action reaches terminal state.
          pending_ = goal;
          if (active_) {
            active_->superseded = true;
            requestCancel(active_);
          }
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this] { tick(); });
    RCLCPP_INFO(get_logger(), "Physical planning for %s; device feedback remains measured.", model_.c_str());
  }

  void beginShutdown() {
    latched_ = true;
    if (active_ && !active_->finished) {
      active_->failed = true;
      requestCancel(active_);
    }
  }

  bool shutdownComplete() const { return !active_ && !pending_; }
  bool stopUnconfirmed() const { return stop_unconfirmed_; }

private:
  struct DeliveryResult {
    rclcpp_action::ResultCode code;
    std::shared_ptr<Action::Result> result;
    std::shared_ptr<ThreeAction::Result> three;
  };
  struct Request {
    std::shared_ptr<ServerHandle> upstream;
    std::function<void()> cancel_downstream;
    std::optional<DeliveryResult> terminal;
    Time terminal_received{};
    std::uint64_t initial_sample{0}, initial_applied{0}, initial_stop_ack{0};
    std::uint64_t cancel_sample{0}, cancel_stop_ack{0}, evidence_epoch{0};
    std::vector<double> initial_bounds;
    Time started{Clock::now()}, canceled{};
    bool superseded{false}, cancel_sent{false};
    bool failed{false}, finished{false};
  };

  // sample_age ends at publication. Count time spent in the queue once, on
  // receipt, then use the steady clock even if simulation time stops.
  double deliveryDelay(const builtin_interfaces::msg::Time &stamp) const {
    if (stamp.sec == 0 && stamp.nanosec == 0) return 0.0;
    const auto published_ns = static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
    return std::max(0.0, (now().nanoseconds() - published_ns) * 1e-9);
  }

  bool healthy() const {
    if (three_) return validGeneric() && three_state_ && three_usable_ &&
        secondsSince(three_received_) <= freshness_s_ &&
        secondsSince(three_sample_received_) <= freshness_s_ &&
        three_state_->sample_age + secondsSince(three_received_) <= freshness_s_ &&
        three_state_->sample_sequence == three_sequence_ && validThree(*three_state_) &&
        matchingEvidence() != nullptr;
    if (internal_) {
      if (!contacts_ || secondsSince(contact_received_) > freshness_s_ ||
          secondsSince(contact_sample_received_) > freshness_s_) return false;
      const auto &c = *contacts_;
      const double age = c.sample_age.sec + c.sample_age.nanosec*1e-9;
      if (!c.internal_span_valid || !c.external_span_valid || !c.internal_limits_valid ||
          (c.internal_span_source != Contacts::SOURCE_DEVICE_COMPENSATED &&
           c.internal_span_source != Contacts::SOURCE_DECLARATIVE) ||
          !std::isfinite(c.internal_span) || !std::isfinite(c.external_span) ||
          !std::isfinite(c.minimum_internal_span) || !std::isfinite(c.maximum_internal_span) ||
          c.minimum_internal_span < 0 || c.maximum_internal_span <= c.minimum_internal_span ||
          c.sample_age.nanosec >= 1000000000u ||
          age < 0 || age + contact_delivery_s_ + secondsSince(contact_received_) > freshness_s_ ||
          std::abs(c.internal_span-c.external_span-internal_offset_) > 2*agreement_)
        return false;
    }
    if (!state_ || !sample_usable_ || !limits_ ||
        secondsSince(limits_received_) > freshness_s_ || secondsSince(state_received_) > freshness_s_ ||
        secondsSince(sample_received_) > freshness_s_) return false;
    const auto &s = *state_;
    const double age = s.sample_age.sec + s.sample_age.nanosec * 1e-9;
    if (s.sample_sequence == 0 || s.sample_sequence != last_sample_sequence_ ||
        s.model != model_ || s.task_resource != task_joint_ || !s.task_aperture_valid ||
        s.physical_joint_name != physical_joint_ || !s.physical_position_valid ||
        !std::isfinite(s.physical_position) ||
        !std::isfinite(s.task_aperture) || s.sample_age.nanosec >= 1000000000u ||
        age < 0.0 || age + state_delivery_s_ + secondsSince(state_received_) > freshness_s_ ||
        s.mapping_validity != State::MAPPING_VALID || s.fault_source != State::FAULT_SOURCE_NONE ||
        s.fault_code != 0 || (s.connection_state != State::CONNECTION_IDLE &&
                             s.connection_state != State::CONNECTION_ACTIVE) ||
        (s.safety_status_valid && (s.safety_1_pushed || s.safety_2_pushed ||
          s.safety_1_triggered || s.safety_2_triggered || s.safety_dc_error))) return false;
    try {
      // Both values were captured by the broadcaster in the same hardware read.
      // Independent JointState publications can describe a different instant.
      return std::abs(measuredJoint(s.task_aperture) - s.physical_position) <= agreement_;
    } catch (const std::exception &) { return false; }
  }

  // Keep both publication orders and unequal topic rates without treating two
  // unrelated fresh streams as a measurement. A duplicate never renews age.
  struct Evidence {
    State::ConstSharedPtr generic;
    ThreeState::ConstSharedPtr typed;
    Time first_seen{Clock::now()}, generic_expires{}, typed_expires{};
  };
  std::map<std::uint64_t, Evidence> evidence_;
  std::uint64_t evidence_epoch_{0};

  template<class Message>
  void remember(const std::shared_ptr<const Message> &s, bool advanced) {
    for (auto it = evidence_.begin(); it != evidence_.end();) {
      if (secondsSince(it->second.first_seen) > freshness_s_) it = evidence_.erase(it);
      else ++it;
    }
    auto it = evidence_.find(s->sample_sequence);
    // In particular, an expired repeated sequence cannot re-enter the cache.
    if (it == evidence_.end() && !advanced) return;
    auto &e = evidence_[s->sample_sequence];
    double age;
    if constexpr (std::is_same_v<Message, State>)
      age = s->sample_age.sec + s->sample_age.nanosec*1e-9;
    else age = s->sample_age;
    const auto expires = Clock::now() + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(freshness_s_ - age));
    if constexpr (std::is_same_v<Message, State>) {
      e.generic_expires = e.generic ? std::min(e.generic_expires, expires) : expires;
      e.generic = s;
    } else {
      e.typed_expires = e.typed ? std::min(e.typed_expires, expires) : expires;
      e.typed = s;
    }
    if (e.generic && e.typed &&
        std::abs(e.generic->task_aperture - e.typed->external_diameter) > .00011) {
      sample_usable_ = three_usable_ = false;
      evidence_.clear();
    }
    // Independent of the configured timeout and publication frequency.
    while (evidence_.size() > 256) evidence_.erase(evidence_.begin());
  }

  const Evidence *matchingEvidence(std::uint64_t maximum = std::numeric_limits<std::uint64_t>::max()) const {
    for (auto it = evidence_.rbegin(); it != evidence_.rend(); ++it) {
      const auto &e = it->second;
      if (it->first <= maximum && e.generic && e.typed && Clock::now() <= e.generic_expires &&
          Clock::now() <= e.typed_expires && secondsSince(e.first_seen) <= freshness_s_)
        return &e;
    }
    return nullptr;
  }

  const Evidence *physicalEvidence(std::uint64_t sequence) const {
    const auto it = evidence_.find(sequence);
    if (it == evidence_.end()) return nullptr;
    const auto &e = it->second;
    return e.generic && Clock::now() <= e.generic_expires &&
        secondsSince(e.first_seen) <= freshness_s_ ? &e : nullptr;
  }

  bool threeIdle() const {
    return three_state_ && state_ && three_state_->ready &&
        !three_state_->command_active && !three_state_->stopping &&
        !three_state_->busy && std::abs(three_state_->velocity) <= .0015 && !state_->busy;
  }

  std::vector<double> threeBounds() const {
    if (!three_state_) return {};
    return {three_state_->minimum_external_diameter, three_state_->maximum_external_diameter,
            three_state_->minimum_internal_diameter, three_state_->maximum_internal_diameter};
  }

  bool downstreamReady() const {
    return three_ ? three_client_->action_server_is_ready() : client_->action_server_is_ready();
  }

  bool validThree(const ThreeState &s) const {
    if (!s.valid || !s.calibration_valid || !s.controller_active ||
        s.model != model_ || s.task_resource != task_joint_ || s.sample_sequence == 0 ||
        !std::isfinite(s.sample_age) || s.sample_age < 0 || s.sample_age > freshness_s_ ||
        !std::isfinite(s.velocity) || s.grip_lost) return false;
    for (double value : {s.external_diameter, s.internal_diameter,
        s.minimum_external_diameter, s.maximum_external_diameter,
        s.minimum_internal_diameter, s.maximum_internal_diameter})
      if (!std::isfinite(value) || value < 0) return false;
    // Device diameter limits are quantized to 0.1 mm. This is configuration
    // agreement, independent of the 3 mm Move completion tolerance.
    constexpr double quantization = 0.00011;
    const double tip = geometry_->tipDiameter();
    return s.minimum_external_diameter < s.maximum_external_diameter &&
        s.minimum_internal_diameter < s.maximum_internal_diameter &&
        std::abs(s.internal_diameter - s.external_diameter - 2*tip) <= quantization &&
        std::abs(s.minimum_external_diameter - geometry_->minimum()) <= quantization &&
        std::abs(s.maximum_external_diameter - geometry_->maximum()) <= quantization &&
        std::abs(s.minimum_internal_diameter - (geometry_->diameter(geometry_->closedAngle())+2*tip)) <= quantization &&
        std::abs(s.maximum_internal_diameter - (geometry_->maximum()+2*tip)) <= quantization;
  }

  bool validGeneric() const {
    if (!state_ || !sample_usable_ || secondsSince(state_received_) > freshness_s_ ||
        secondsSince(sample_received_) > freshness_s_) return false;
    const auto &s = *state_;
    const double age = s.sample_age.sec + s.sample_age.nanosec*1e-9;
    if (s.sample_sequence == 0 || s.sample_sequence != last_sample_sequence_ ||
        s.model != model_ || s.task_resource != task_joint_ ||
        s.physical_joint_name != physical_joint_ || !s.physical_position_valid ||
        !s.task_aperture_valid || !std::isfinite(s.physical_position) ||
        !std::isfinite(s.task_aperture) || s.sample_age.nanosec >= 1000000000u ||
        age < 0 || age + secondsSince(state_received_) > freshness_s_ ||
        (s.mapping_validity != State::MAPPING_MISSING && s.mapping_validity != State::MAPPING_VALID) || s.fault_code != 0 ||
        s.fault_source != State::FAULT_SOURCE_NONE ||
        (s.connection_state != State::CONNECTION_IDLE && s.connection_state != State::CONNECTION_ACTIVE))
      return false;
    // The generic broadcaster's profile flag describes parallel finger-profile
    // metadata. Stock 3FG configurations have no such profile, so their mapping
    // is checked here against typed calibration, limits and the shared geometry.
    // Preserve actual native-angle feedback, including small physical deviations
    // from an ideal endpoint. Do not clamp it to a commanded or derived angle.
    const double native = geometry_->visualOffset() - s.physical_position;
    return native >= 0 && native <= std::acos(-1.0) &&
        std::abs(geometry_->diameter(native) - s.task_aperture) <= 0.00025;
  }

  sensor_msgs::msg::JointState threePhysicalState(const ThreeState &s) const {
    const auto *e = physicalEvidence(s.sample_sequence);
    if (!validThree(s) || !e ||
        std::abs(e->generic->task_aperture - s.external_diameter) > .00011)
      throw std::invalid_argument("No fresh matching physical measurement for 3FG action state");
    sensor_msgs::msg::JointState result;
    result.header = e->generic->header;
    result.name = {physical_joint_};
    result.position = {e->generic->physical_position};
    return result;
  }

  double validateTarget(double joint) const {
    if (three_) {
      const double diameter = geometry_->physicalToDiameter(joint, internal_);
      if (!three_state_) throw std::invalid_argument("No typed 3FG limits");
      const double low = internal_ ? three_state_->minimum_internal_diameter : three_state_->minimum_external_diameter;
      const double high = internal_ ? three_state_->maximum_internal_diameter : three_state_->maximum_external_diameter;
      if (diameter < low || diameter > high)
        throw std::invalid_argument("3FG target exceeds live diameter limits");
      return diameter;
    }
    const double aperture = profile_->planningJointToAperture(joint);
    // Command input has already passed strict profile-domain validation. Only
    // absorb arithmetic rounding of the derived value at a live decimal bound.
    constexpr double roundoff = 8.0 * std::numeric_limits<double>::epsilon();
    if (!limits_ || aperture < limits_->first - roundoff || aperture > limits_->second + roundoff)
      throw std::invalid_argument("planning target exceeds the live device aperture limits");
    const double external = std::clamp(aperture, limits_->first, limits_->second);
    if (!internal_) return external;
    const double span = external+internal_offset_;
    if (!contacts_ || span < contacts_->minimum_internal_span-roundoff ||
        span > contacts_->maximum_internal_span+roundoff)
      throw std::invalid_argument("planning target exceeds the live internal span limits");
    return std::clamp(span, contacts_->minimum_internal_span, contacts_->maximum_internal_span);
  }

  double measuredJoint(double aperture) const {
    if (!std::isfinite(aperture)) throw std::invalid_argument("non-finite measured aperture");
    const auto a = profile_->safeAperture();
    const double bounded = std::clamp(aperture, a.minimum, a.maximum);
    const double q = profile_->apertureToPlanningJoint(bounded);
    // Measured pad compression/encoder quantization can lie just outside the
    // ideal rigid geometry. Keep that raw task feedback untouched on its own
    // topic, and permit only the already-declared joint agreement tolerance
    // for the derived physical state. Never apply this to command targets.
    const double tolerance = std::abs(profile_->map().apertureJacobian(q)) * agreement_;
    if (std::abs(aperture - bounded) > tolerance)
      throw std::invalid_argument("measured aperture is outside the geometry agreement tolerance");
    return q;
  }

  sensor_msgs::msg::JointState physicalState(const sensor_msgs::msg::JointState &state) const {
    if (state.position.size() != 1 ||
        (!state.name.empty() && state.name != std::vector<std::string>{action_joint_}))
      throw std::invalid_argument("downstream action returned an invalid task state");
    sensor_msgs::msg::JointState output;
    output.header = state.header;
    output.name = {physical_joint_};
    output.position = {measuredJoint(state.position[0] - (internal_ ? internal_offset_ : 0.0))};
    // Neither task force in N nor its optional speed is a physical-joint
    // effort/velocity contract. Do not forward dimensionally different fields.
    return output;
  }

  void requestCancel(const std::shared_ptr<Request> &request) {
    if (request->canceled == Time{}) {
      request->canceled = Clock::now();
      if (three_ && three_state_ && state_) {
        request->cancel_sample = std::max(three_state_->sample_sequence, state_->sample_sequence);
        request->cancel_stop_ack = three_state_->stop_ack_sequence;
      }
    }
    if (request->cancel_downstream && !request->cancel_sent) {
      request->cancel_sent = true;
      try { request->cancel_downstream(); }
      catch (const std::exception &error) {
        request->failed = true;
        RCLCPP_ERROR(get_logger(), "Downstream cancellation failed: %s", error.what());
      }
    }
  }

  void finish(const std::shared_ptr<Request> &request,
              const DeliveryResult *wrapped = nullptr) {
    if (request->finished) return;
    request->finished = true;
    // The downstream goal handle owns a feedback callback that captures this
    // request. Once terminal, release our handle and its action client.
    request->cancel_downstream = {};
    // A terminal callback can precede the next watchdog tick. Never report a
    // successful motion using state that already became invalid in that gap.
    if (!healthy() || (three_ && latched_)) request->failed = true;
    try { validateTarget(request->upstream->get_goal()->command.position[0]);
      if (three_ && threeBounds() != request->initial_bounds) request->failed = true; }
    catch (const std::exception &) { request->failed = true; }
    auto result = std::make_shared<Action::Result>();
    if (three_ && wrapped && !wrapped->three) {
      request->failed = true;
      latched_ = stop_unconfirmed_ = true;
    }
    if (three_ && wrapped && wrapped->three) {
      const auto &terminal = *wrapped->three;
      const auto &t = terminal.state;
      try {
        if (t.sample_age + secondsSince(request->terminal_received) > freshness_s_)
          throw std::invalid_argument("3FG terminal sample expired while waiting for physical feedback");
        // Topic rates can skip the exact terminal sequence. Fresh coherent
        // samples bracketing it establish its age in this publisher epoch.
        // The older bound must still be retained; result receipt cannot renew it.
        const auto *before = matchingEvidence(t.sample_sequence);
        const auto *current = matchingEvidence();
        if (!validThree(t) || !before || !current ||
            current->generic->sample_sequence < t.sample_sequence)
          throw std::invalid_argument("3FG terminal sample has no fresh correlated provenance");
        result->state.header = current->generic->header;
        result->state.name = {physical_joint_};
        result->state.position = {current->generic->physical_position};
        const double target = validateTarget(request->upstream->get_goal()->command.position[0]);
        const double diameter = internal_ ? t.internal_diameter : t.external_diameter;
        const double actual = current->generic->task_aperture + (internal_ ? 2*geometry_->tipDiameter() : 0);
        const bool provenance = evidence_epoch_ == request->evidence_epoch &&
            t.sample_sequence > request->initial_sample &&
            three_state_->sample_sequence >= t.sample_sequence &&
            state_->sample_sequence >= t.sample_sequence &&
            current->generic->sample_sequence >= t.sample_sequence &&
            three_state_->applied_command_sequence == t.applied_command_sequence &&
            three_state_->stop_ack_sequence == t.stop_ack_sequence &&
            current->typed->applied_command_sequence == t.applied_command_sequence &&
            current->typed->stop_ack_sequence == t.stop_ack_sequence;
        const bool settled = healthy() && provenance && threeIdle() &&
            !t.busy && !t.stopping && std::abs(t.velocity) <= .0015 &&
            !current->generic->busy && !current->typed->busy && !current->typed->stopping &&
            std::abs(current->typed->velocity) <= .0015 &&
            std::abs(state_->task_aperture - t.external_diameter) <= .00025 &&
            std::abs(three_state_->external_diameter - t.external_diameter) <= .00025 &&
            std::abs(actual - diameter) <= .00025;
        result->reached_goal = settled && terminal.outcome == ThreeAction::Result::TARGET_REACHED &&
            !t.grip_detected && !t.force_grip_detected &&
            !three_state_->grip_detected && !three_state_->force_grip_detected &&
            std::abs(diameter-target) <= task_goal_tolerance_m_ &&
            std::abs(actual-target) <= task_goal_tolerance_m_;
        if (!settled) latched_ = stop_unconfirmed_ = true;
        if (!settled || t.sample_sequence <= request->initial_sample ||
            (request->canceled == Time{} && t.applied_command_sequence <= request->initial_applied)) request->failed = true;
        // Completion may win a race with cancellation. A verified completed
        // Move is already at standstill and need not produce a later Stop ack.
        const bool completed_move = result->reached_goal &&
            wrapped->code == rclcpp_action::ResultCode::SUCCEEDED &&
            t.sample_sequence > request->initial_sample &&
            t.applied_command_sequence > request->initial_applied;
        if (request->canceled != Time{} &&
            (!settled || (!completed_move &&
              (t.sample_sequence <= request->cancel_sample ||
               t.stop_ack_sequence <= request->cancel_stop_ack ||
               t.stop_ack_sequence <= request->initial_stop_ack)))) {
          latched_ = stop_unconfirmed_ = true;
          request->failed = true;
        }
      } catch (const std::exception &error) {
        request->failed = true;
        latched_ = stop_unconfirmed_ = true;
        RCLCPP_ERROR(get_logger(), "Invalid 3FG terminal state: %s", error.what());
      }
    } else if (wrapped && wrapped->result) {
      try {
        result->state = physicalState(wrapped->result->state);
        result->stalled = wrapped->result->stalled;
        // Action completion uses the conventional controller's task-coordinate
        // tolerance. agreement_ checks whether two measured coordinates agree;
        // it is not the downstream controller's position completion tolerance.
        const double target = validateTarget(request->upstream->get_goal()->command.position[0]);
        result->reached_goal = wrapped->result->reached_goal &&
            std::abs(wrapped->result->state.position[0] - target) <= task_goal_tolerance_m_;
      } catch (const std::exception &error) {
        request->failed = true;
        RCLCPP_ERROR(get_logger(), "Invalid action result: %s", error.what());
      }
    }
    if (three_ && request->failed) result->reached_goal = false;
    if (request->upstream->is_canceling()) request->upstream->canceled(result);
    else if (wrapped && (wrapped->result || wrapped->three) &&
             wrapped->code == rclcpp_action::ResultCode::SUCCEEDED &&
             (result->reached_goal || result->stalled) &&
             !request->failed && !request->superseded) request->upstream->succeed(result);
    else request->upstream->abort(result);
  }

  void begin(std::shared_ptr<ServerHandle> goal) {
    auto request = std::make_shared<Request>();
    request->upstream = std::move(goal);
    active_ = request;
    if (three_) {
      request->evidence_epoch = evidence_epoch_;
      request->initial_sample = std::max(three_state_->sample_sequence, state_->sample_sequence);
      request->initial_applied = three_state_->applied_command_sequence;
      request->initial_stop_ack = three_state_->stop_ack_sequence;
      request->initial_bounds = threeBounds();
    }
    const double target = validateTarget(request->upstream->get_goal()->command.position[0]);
    if (three_) {
      ThreeAction::Goal converted;
      converted.command = ThreeAction::Goal::MOVE;
      converted.grip_type = internal_ ? ThreeAction::Goal::INTERNAL : ThreeAction::Goal::EXTERNAL;
      converted.diameter = target;
      // Required protocol setting, not physical effort or Move cruise speed.
      converted.force_percent = 20.0;
      deliver<ThreeAction>(request, three_client_, converted);
    } else {
      Action::Goal converted;
      converted.command.name = {action_joint_};
      converted.command.position = {target};
      deliver<Action>(request, client_, converted);
    }
  }

  // Only action delivery differs. Both protocols retain the same upstream
  // lifetime, pending slot, cancellation deadline and shutdown machinery.
  template<class Downstream>
  void deliver(const std::shared_ptr<Request> &request,
               const typename rclcpp_action::Client<Downstream>::SharedPtr &client,
               const typename Downstream::Goal &goal) {
    using Handle = rclcpp_action::ClientGoalHandle<Downstream>;
    typename rclcpp_action::Client<Downstream>::SendGoalOptions options;
    options.goal_response_callback = [this, request, client](typename Handle::SharedPtr handle) {
      if (!handle) { finish(request); return; }
      request->cancel_downstream = [client, handle] { client->async_cancel_goal(handle); };
      if (request->canceled != Time{} || request->finished) requestCancel(request);
      if (request->finished) request->cancel_downstream = {};
    };
    options.feedback_callback = [this, request](typename Handle::SharedPtr,
        std::shared_ptr<const typename Downstream::Feedback> feedback) {
      if (request->finished || !request->upstream->is_active()) return;
      try {
        auto converted = std::make_shared<Action::Feedback>();
        if constexpr (std::is_same_v<Downstream, ThreeAction>) {
          if (!validThree(feedback->state)) throw std::invalid_argument("Invalid typed action feedback");
          // The matching generic publication may arrive later or be skipped at
          // its lower rate. The watchdog still requires recent coherent pairs.
          if (!physicalEvidence(feedback->state.sample_sequence)) return;
          converted->state = threePhysicalState(feedback->state);
        } else converted->state = physicalState(feedback->state);
        request->upstream->publish_feedback(converted);
      } catch (const std::exception &error) {
        request->failed = true;
        requestCancel(request);
        RCLCPP_ERROR(get_logger(), "Invalid action feedback: %s", error.what());
      }
    };
    options.result_callback = [this, request](const typename Handle::WrappedResult &wrapped) {
      DeliveryResult result{wrapped.code, {}, {}};
      if constexpr (std::is_same_v<Downstream, ThreeAction>) {
        result.three = wrapped.result;
        // Generic and action state can arrive in either order. Wait briefly for
        // the measured physical stream to reach the terminal sample.
        request->terminal = result;
        request->terminal_received = Clock::now();
      } else {
        result.result = wrapped.result;
        finish(request, &result);
      }
    };
    try { client->async_send_goal(goal, options); }
    catch (const std::exception &error) {
      request->failed = true;
      finish(request);
      RCLCPP_ERROR(get_logger(), "Task action submission failed: %s", error.what());
    }
  }

  void tick() {
    if (active_ && !active_->finished && active_->terminal) {
      const auto &terminal = active_->terminal->three;
      const auto *current = matchingEvidence();
      if (!terminal || (matchingEvidence(terminal->state.sample_sequence) && current &&
          current->generic->sample_sequence >= terminal->state.sample_sequence &&
          threeIdle()) || secondsSince(active_->terminal_received) > freshness_s_)
        finish(active_, &*active_->terminal);
    }
    if (active_ && !active_->finished) {
      bool target_valid = true;
      try { validateTarget(active_->upstream->get_goal()->command.position[0]);
        if (three_ && threeBounds() != active_->initial_bounds) target_valid = false; }
      catch (const std::exception &) { target_valid = false; }
      if (!target_valid || !healthy() || (three_ && latched_) || secondsSince(active_->started) > timeout_s_) {
        active_->failed = true;
        requestCancel(active_);
      }
      if (active_->canceled != Time{} && secondsSince(active_->canceled) > 2.0) {
        // An unacknowledged cancellation must never free the slot for another
        // motion. Recreate the adapter after diagnosing the downstream owner.
        latched_ = true;
        stop_unconfirmed_ = true;
        active_->failed = true;
        finish(active_);
        RCLCPP_ERROR(get_logger(), "Cancellation did not reach terminal state; adapter inhibited");
      }
    }
    if (active_ && active_->finished) active_.reset();
    if (pending_ && pending_->is_canceling()) {
      pending_->canceled(std::make_shared<Action::Result>());
      pending_.reset();
    }
    if (!active_ && pending_) {
      auto goal = std::move(pending_);
      pending_.reset();
      if (latched_ || !healthy() || !downstreamReady() || (three_ && !threeIdle()))
        goal->abort(std::make_shared<Action::Result>());
      else {
        try { begin(goal); }
        catch (const std::exception &error) {
          if (active_) { active_->failed = true; finish(active_); }
          else goal->abort(std::make_shared<Action::Result>());
          RCLCPP_ERROR(get_logger(), "Planning target became invalid: %s", error.what());
        }
      }
    }
  }

  bool three_{false};
  std::string model_;
  std::unique_ptr<Geometry> geometry_;
  ThreeState::ConstSharedPtr three_state_;
  rclcpp_action::Client<ThreeAction>::SharedPtr three_client_;
  rclcpp::Subscription<ThreeState>::SharedPtr three_sub_;
  std::string three_publisher_;
  std::uint64_t three_sequence_{0};
  bool three_usable_{false};
  Time three_received_{}, three_sample_received_{};
  std::unique_ptr<Profile> profile_;
  std::string physical_joint_, task_joint_, action_joint_;
  bool internal_{false};
  double internal_offset_{0};
  Contacts::ConstSharedPtr contacts_;
  Time contact_received_{}, contact_sample_received_{};
  double contact_delivery_s_{0.0}, state_delivery_s_{0.0};
  double freshness_s_, timeout_s_, agreement_, task_goal_tolerance_m_;
  bool latched_{false};
  bool stop_unconfirmed_{false};
  State::ConstSharedPtr state_;
  std::string state_publisher_;
  std::uint64_t last_sample_sequence_{0};
  bool sample_usable_{false};
  std::optional<std::pair<double, double>> limits_;
  Time sample_received_{}, state_received_{}, limits_received_{};
  std::shared_ptr<Request> active_;
  std::shared_ptr<ServerHandle> pending_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Subscription<State>::SharedPtr state_sub_;
  rclcpp::Subscription<Contacts>::SharedPtr contact_sub_;
  rclcpp::Subscription<control_msgs::msg::Float64Values>::SharedPtr limits_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, handleSignal);
  std::signal(SIGTERM, handleSignal);
  try {
    auto node = std::make_shared<PhysicalGripperAdapter>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !interrupted)
      executor.spin_once(std::chrono::milliseconds(50));
    node->beginShutdown();
    const auto deadline = Clock::now() + std::chrono::seconds(3);
    while (rclcpp::ok() && !node->shutdownComplete() && Clock::now() < deadline)
      executor.spin_once(std::chrono::milliseconds(20));
    const bool stopped = node->shutdownComplete() && !node->stopUnconfirmed();
    if (!stopped)
      RCLCPP_ERROR(node->get_logger(), "Shutdown cannot confirm downstream motion stopped");
    // Keep the action endpoints alive until the executor is detached and the
    // ROS context has stopped. Other launch processes can disappear concurrently.
    executor.remove_node(node);
    rclcpp::shutdown();
    return stopped ? 0 : 2;
  }
  catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("physical_gripper_adapter"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
}
