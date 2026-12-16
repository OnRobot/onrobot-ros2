#include "onrobot_gripper_rviz_plugins/gripper_control_panel.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>

#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFontMetrics>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSizePolicy>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rclcpp/qos.hpp>

#include "onrobot_gripper_rviz_plugins/branded_panel.hpp"
#include "onrobot_gripper_rviz_plugins/safety_panel_semantics.hpp"

namespace onrobot_gripper_rviz_plugins {
namespace {

void updateWrappedLabelHeight(QLabel *label) {
  const int width = std::max(label->width(), label->minimumWidth());
  const int height = label->heightForWidth(width);
  if (height > 0) {
    label->setMinimumHeight(height);
  }
  label->updateGeometry();
}

constexpr int kActionAccepted = 1;
constexpr int kActionMoving = 2;
constexpr int kActionSucceeded = 3;
constexpr int kActionCanceled = 4;
constexpr int kActionAborted = 5;
constexpr int kActionRejected = 6;
constexpr std::int64_t kSpeedReadTimeoutNs = 3000000000LL;
constexpr std::int64_t kSpeedPollIntervalNs = 2000000000LL;
constexpr std::int64_t kStopReplyNoticeNs = 3000000000LL;

std::int64_t steadyNowNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

} // namespace

QString formatMeasuredGripperState(double i_positionM, double i_effortN) {
  const QString position = QString("%1 m").arg(i_positionM, 0, 'f', 4);
  if (!std::isfinite(i_effortN)) {
    return position;
  }
  return position + QString(", %1 N").arg(i_effortN, 0, 'f', 1);
}

GripperControlPanel::GripperControlPanel(QWidget *i_parent)
    : rviz_common::Panel(i_parent) {
  setObjectName("OnRobotGripperControlPanel");
  applyOnRobotPanelStyle(this);
  m_sharedState = std::make_shared<SharedState>();

  auto *layout = new QVBoxLayout(this);
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(3);
  layout->addWidget(createOnRobotPanelHeader(
      this, "Parallel gripper control",
      "Control the gripper with conventional commands", 95));

  auto *targetGroup = new QGroupBox("Command", this);
  targetGroup->setObjectName("gripperCommandGroup");
  auto *targetLayout = new QFormLayout(targetGroup);
  targetLayout->setVerticalSpacing(4);

  m_targetSpinBox = new QDoubleSpinBox(targetGroup);
  m_targetSpinBox->setObjectName("conventionalTargetAperture");
  m_targetSpinBox->setRange(m_jointLowerM, m_jointUpperM);
  m_targetSpinBox->setDecimals(4);
  m_targetSpinBox->setSingleStep(0.001);
  m_targetSpinBox->setValue(m_jointUpperM);
  m_targetSpinBox->setSuffix(" m");
  m_targetSpinBox->setToolTip("Target task aperture in metres");
  m_targetCaption = new QLabel("Target aperture:", targetGroup);
  targetLayout->addRow(m_targetCaption, m_targetSpinBox);

  m_effortSpinBox = new QDoubleSpinBox(targetGroup);
  m_effortSpinBox->setObjectName("conventionalEffort");
  m_effortSpinBox->setRange(0.0, m_maximumEffortN);
  m_effortSpinBox->setDecimals(1);
  m_effortSpinBox->setValue(10.0);
  m_effortSpinBox->setSuffix(" N");
  m_effortSpinBox->setToolTip(
      "Force limit sent through the standard action effort field");
  targetLayout->addRow("Force limit:", m_effortSpinBox);
  layout->addWidget(targetGroup);

  auto *buttonLayout = new QHBoxLayout();
  auto *openButton = new QPushButton("Open", this);
  auto *closeButton = new QPushButton("Close", this);
  m_openButton = openButton;
  m_closeButton = closeButton;
  auto *sendButton = new QPushButton("Send target", this);
  buttonLayout->addWidget(openButton);
  buttonLayout->addWidget(closeButton);
  buttonLayout->addWidget(sendButton);
  layout->addLayout(buttonLayout);
  // A separate row keeps Stop reachable in narrow docks. It does not need
  // fresh motion limits or feedback and is not one of the motion controls.
  m_stopButton = new QPushButton("Stop", this);
  m_stopButton->setObjectName("conventionalStop");
  m_stopButton->setToolTip("Stop conventional motion without opening the gripper");
  m_stopButton->setEnabled(false);
  layout->addWidget(m_stopButton);
  m_commandWidgets = {targetGroup, openButton, closeButton, sendButton};
  for (auto *widget : m_commandWidgets) {
    widget->setEnabled(false);
  }

  m_speedGroup = new QGroupBox("Conventional speed", this);
  m_speedGroup->setObjectName("conventionalSpeedGroup");
  m_speedGroup->setVisible(false);
  auto *speedLayout = new QVBoxLayout(m_speedGroup);
  auto *speedInputLayout = new QHBoxLayout();
  speedInputLayout->addWidget(new QLabel("Max aperture speed:", m_speedGroup));
  m_speedSpinBox = new QDoubleSpinBox(m_speedGroup);
  m_speedSpinBox->setObjectName("conventionalSpeedMps");
  m_speedSpinBox->setDecimals(3);
  m_speedSpinBox->setRange(0.001, 0.400);
  m_speedSpinBox->setSingleStep(0.010);
  m_speedSpinBox->setSuffix(" m/s");
  m_speedSpinBox->setValue(0.100);
  m_speedSpinBox->setToolTip(
      "Optional maximum aperture speed, in m/s. The controller selects the "
      "native speed using an estimated full-travel peak at the requested force.");
  speedInputLayout->addWidget(m_speedSpinBox, 1);
  speedLayout->addLayout(speedInputLayout);
  m_speedStatusLabel = new QLabel("Used by the next command.", m_speedGroup);
  m_speedStatusLabel->setObjectName("conventionalSpeedStatus");
  m_speedStatusLabel->setWordWrap(true);
  speedLayout->addWidget(m_speedStatusLabel);
  layout->addWidget(m_speedGroup);

  auto *stateGroup = new QGroupBox("Live state", this);
  auto *stateLayout = new QVBoxLayout(stateGroup);
  stateLayout->setSpacing(2);
  auto *measuredGrid = new QGridLayout();
  measuredGrid->setColumnStretch(0, 1);
  measuredGrid->setColumnMinimumWidth(1, 74);
  m_measuredLabel = new QLabel("Waiting for joint state", stateGroup);
  m_statusLabel = new QLabel("RViz panel is starting", stateGroup);
  m_measuredLabel->setObjectName("conventionalMeasuredState");
  m_statusLabel->setObjectName("conventionalActionStatus");
  m_safetyLabel = new QLabel(stateGroup);
  m_measuredPositionValue = new QLabel(QString::fromUtf8("\u2014"), stateGroup);
  m_gripDetectedValue = new QLabel("Unknown", stateGroup);
  m_gripDetectedValue->setObjectName("conventionalGripDetected");
  m_gripDetectedValue->setToolTip(
      "Reported by the gripper. Unknown when state is unavailable or stale.");
  m_measuredEffortCaption = new QLabel("Force", stateGroup);
  m_measuredEffortValue = new QLabel(QString::fromUtf8("\u2014"), stateGroup);
  m_measuredEffortUnit = new QLabel("N", stateGroup);
  for (auto *value : {m_measuredPositionValue, m_measuredEffortValue, m_gripDetectedValue}) {
    value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    value->setMinimumWidth(74);
  }
  m_gripDetectedValue->ensurePolished();
  m_gripDetectedValue->setMinimumWidth(std::max(74,
      m_gripDetectedValue->fontMetrics().horizontalAdvance("Unknown") + 8));
  m_positionCaption = new QLabel("Aperture", stateGroup);
  measuredGrid->addWidget(m_positionCaption, 0, 0);
  measuredGrid->addWidget(m_measuredPositionValue, 0, 1);
  measuredGrid->addWidget(new QLabel("m", stateGroup), 0, 2);
  measuredGrid->addWidget(new QLabel("Grip detected", stateGroup), 1, 0);
  measuredGrid->addWidget(m_gripDetectedValue, 1, 1);
  measuredGrid->addWidget(m_measuredEffortCaption, 2, 0);
  measuredGrid->addWidget(m_measuredEffortValue, 2, 1);
  measuredGrid->addWidget(m_measuredEffortUnit, 2, 2);
  measuredGrid->addWidget(m_measuredLabel, 3, 0, 1, 3);
  m_statusLabel->setSizePolicy(QSizePolicy::Preferred,
                               QSizePolicy::Preferred);
  m_measuredLabel->setMinimumWidth(180);
  m_statusLabel->setMinimumWidth(180);
  m_measuredLabel->setWordWrap(true);
  m_statusLabel->setWordWrap(true);
  m_safetyLabel->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
  m_safetyLabel->setMinimumWidth(180);
  m_safetyLabel->setObjectName("conventionalSafetyStatus");
  m_safetyLabel->setWordWrap(true);
  m_safetyLabel->setVisible(false);
  stateLayout->addLayout(measuredGrid);
  stateLayout->addWidget(m_statusLabel);
  m_safetyCaption = new QLabel("Safety:", stateGroup);
  m_safetyCaption->setVisible(false);
  auto *safetyLayout = new QHBoxLayout();
  safetyLayout->addWidget(m_safetyCaption);
  safetyLayout->addWidget(m_safetyLabel, 1);
  stateLayout->addLayout(safetyLayout);
  layout->addWidget(stateGroup);
  layout->addStretch(1);

  // Polling is intentional here: it keeps all widget access on the Qt GUI
  // thread and avoids a ROS callback retaining a QWidget during RViz exit.
  m_stateTimer = new QTimer(this);
  m_stateTimer->setInterval(100);
  connect(m_stateTimer, &QTimer::timeout, this, [this]() {
    if (!m_sharedState) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(m_sharedState->grip_mutex);
      m_gripDetectedValue->setText(m_sharedState->grip.text(steadyNowNs()));
    }
    const bool standard_ready =
        m_actionClient && m_actionClient->action_server_is_ready();
    const bool controller_manager_ready =
        m_controllerListClient && m_controllerListClient->service_is_ready();
    m_sharedState->standard_action_ready.store(standard_ready,
                                               std::memory_order_release);
    const bool has_limits =
        m_sharedState->has_limits.load(std::memory_order_acquire);
    if (has_limits) {
      const double minimum =
          m_sharedState->minimum_aperture_m.load(std::memory_order_relaxed);
      const double maximum =
          m_sharedState->maximum_aperture_m.load(std::memory_order_relaxed);
      if (std::isfinite(minimum) && std::isfinite(maximum) && minimum >= 0.0 &&
          maximum > minimum &&
          (minimum != m_jointLowerM || maximum != m_jointUpperM)) {
        m_jointLowerM = minimum;
        m_jointUpperM = maximum;
        m_targetSpinBox->setRange(minimum, maximum);
      }
    }

    const bool safety_valid =
        m_sharedState->safety_status_valid.load(std::memory_order_acquire);
    m_safetyLabel->setVisible(safety_valid);
    m_safetyCaption->setVisible(safety_valid);
    if (safety_valid) {
      const bool pushed =
          m_sharedState->safety_1_pushed.load(std::memory_order_relaxed) ||
          m_sharedState->safety_2_pushed.load(std::memory_order_relaxed);
      const bool triggered =
          m_sharedState->safety_1_triggered.load(std::memory_order_relaxed) ||
          m_sharedState->safety_2_triggered.load(std::memory_order_relaxed);
      const bool dc_error =
          m_sharedState->safety_dc_error.load(std::memory_order_relaxed);
      m_safetyLabel->setText(formatSafetyState(
          m_sharedState->safety_1_pushed.load(),
          m_sharedState->safety_1_triggered.load(),
          m_sharedState->safety_2_pushed.load(),
          m_sharedState->safety_2_triggered.load(), dc_error));
      updateWrappedLabelHeight(m_safetyLabel);
      m_safetyLabel->setStyleSheet(
          pushed || dc_error ? "QLabel { color: #d32f2f; font-weight: bold; }"
          : triggered        ? "QLabel { color: #ef6c00; font-weight: bold; }"
                             : "QLabel { color: #2e7d32; font-weight: bold; }");
    }

    const bool has_measurement =
        m_sharedState->has_measurement.load(std::memory_order_acquire);
    std::int64_t age_ms = 0;
    if (has_measurement) {
      updateMeasuredState(
          m_sharedState->measured_position.load(std::memory_order_relaxed),
          m_sharedState->measured_effort.load(std::memory_order_relaxed));
      const auto now_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch())
              .count();
      const auto sample_ns =
          m_sharedState->last_measurement_ns.load(std::memory_order_acquire);
      age_ms = sample_ns > 0 && now_ns >= sample_ns
                   ? (now_ns - sample_ns) / 1000000
                   : 0;
    }

    const bool state_fresh = hasFreshMeasurement();
    if (!state_fresh) {
      m_measuredPositionValue->setText(QString::fromUtf8("\u2014"));
      m_measuredEffortValue->setText(QString::fromUtf8("\u2014"));
      m_measuredLabel->setText(has_measurement ? "Joint state is stale"
                                             : "Waiting for valid joint state");
    }
    const bool safety_blocked =
        safety_valid &&
        (m_sharedState->safety_1_pushed.load(std::memory_order_relaxed) ||
         m_sharedState->safety_1_triggered.load(std::memory_order_relaxed) ||
         m_sharedState->safety_2_pushed.load(std::memory_order_relaxed) ||
         m_sharedState->safety_2_triggered.load(std::memory_order_relaxed) ||
         m_sharedState->safety_dc_error.load(std::memory_order_relaxed));
    const auto speed_now_ns = steadyNowNs();
    if (m_sharedState->speed_read_in_flight.load() &&
        speed_now_ns - m_sharedState->speed_read_started_ns.load() >= kSpeedReadTimeoutNs) {
      m_sharedState->speed_request_generation.fetch_add(1);
      m_sharedState->speed_read_in_flight.store(false);
    }
    if (!m_sharedState->speed_read_in_flight.load() && m_speedGetParametersClient &&
        m_speedGetParametersClient->service_is_ready() &&
        speed_now_ns - m_sharedState->speed_last_read_ns.load() >= kSpeedPollIntervalNs) {
      requestSpeedParameters();
    }
    const bool speed_ready = !m_sharedState->speed_control_available.load() ||
        speed_now_ns - m_sharedState->speed_confirmed_ns.load() <
            kSpeedPollIntervalNs + kSpeedReadTimeoutNs;
    pollStop();
    const bool command_ready = !stopPending() &&
        state_fresh && standard_ready && has_limits && !safety_blocked && speed_ready &&
        !m_sharedState->faulted.load();
    setCommandWidgetsEnabled(command_ready);
    updateSpeedPanel(command_ready);

    const auto stop_status = m_stopState ? m_stopState->status : QString{};
    const auto withStopStatus = [&stop_status](const QString &status) {
      return stop_status.isEmpty() ? status : status + '\n' + stop_status;
    };
    if (m_sharedState->faulted.load()) {
      setStatus(withStopStatus("FAULT: restore valid state, then call recovery_controller/recover"));
      return;
    }

    if (has_measurement && !state_fresh) {
      setStatus(withStopStatus(QString("CONNECTION LOST: last state %1 ms ago")
                                   .arg(static_cast<qlonglong>(age_ms))));
      return;
    }

    if (!stop_status.isEmpty()) {
      setStatus(stop_status);
      return;
    }
    const int action_status =
        m_sharedState->action_status.load(std::memory_order_acquire);
    switch (action_status) {
    case kActionAccepted:
      setStatus("Goal accepted; gripper is moving");
      break;
    case kActionMoving:
      setStatus("Moving; controller feedback received");
      break;
    case kActionSucceeded:
      setStatus("Goal succeeded");
      break;
    case kActionCanceled:
      setStatus("Goal canceled");
      break;
    case kActionAborted:
      setStatus("Goal aborted");
      break;
    case kActionRejected:
      setStatus("Goal rejected by controller");
      break;
    default: {
      if (has_measurement) {
        if (standard_ready) {
          setStatus("Connected: ros2_control controller and state online");
        } else if (!has_limits) {
          setStatus("State online; waiting for live finger-profile limits");
        }
      } else if (standard_ready) {
        setStatus(QString("Controller online; waiting for %1 on %2")
                      .arg(QString::fromStdString(m_jointName),
                           m_gripperStateSubscription
                               ? QString::fromUtf8(m_gripperStateSubscription->get_topic_name())
                               : QString::fromStdString(m_gripperStateTopic)));
      } else if (controller_manager_ready) {
        setStatus("Controller manager online; gripper controller unavailable");
      } else {
        setStatus("DISCONNECTED: no gripper controller or state received");
      }
      break;
    }
    }
  });
  m_stateTimer->start();

  connect(sendButton, &QPushButton::clicked, this,
          [this]() { sendGoal(m_targetSpinBox->value()); });
  connect(m_stopButton, &QPushButton::clicked, this, [this]() { requestStop(); });
  connect(openButton, &QPushButton::clicked, this, [this]() {
    m_targetSpinBox->setValue(m_jointUpperM);
    sendGoal(m_jointUpperM);
  });
  connect(closeButton, &QPushButton::clicked, this, [this]() {
    m_targetSpinBox->setValue(m_jointLowerM);
    sendGoal(m_jointLowerM);
  });

}

GripperControlPanel::~GripperControlPanel() {
  if (m_stateTimer) {
    m_stateTimer->stop();
  }
  m_contactSpanSubscription.reset();
  m_limitSubscription.reset();
  m_gripperStateSubscription.reset();
  m_actionClient.reset();
  m_controllerListClient.reset();
  m_speedGetParametersClient.reset();
}

void GripperControlPanel::onInitialize() {
  // Disable commands synchronously at the start of a rebind.  The polling
  // timer may not run before the new namespace is attached, so an old state
  // sample must never keep these controls operable during that interval.
  setCommandWidgetsEnabled(false);
  m_stopButton->setEnabled(false);
  m_stopClient.reset();
  m_stopState.reset();
  m_gripDetectedValue->setText("Unknown");
  // Discard the previous device's observations even when a rebind fails.
  m_sharedState = std::make_shared<SharedState>();
  const auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    setStatus("RViz ROS node is unavailable");
    return;
  }

  m_node = abstraction->get_raw_node();
  // A remove/re-add or a panel Config reload starts a fresh observation
  // epoch. Do not let a sample from the previous namespace enable controls
  // while the new subscriptions are still waiting for state.
  auto readDouble = [this](const char *i_key, double &io_value) {
    if (!m_panelSettings.readDouble(QString::fromUtf8(i_key), io_value)) {
      io_value = readOrDeclare(m_node, i_key, io_value);
    }
  };
  auto readString = [this](const char *i_key, std::string &io_value) {
    if (!m_panelSettings.readString(QString::fromUtf8(i_key), io_value)) {
      io_value = readOrDeclare(m_node, i_key, io_value);
    }
  };
  readDouble("joint_lower_m", m_jointLowerM);
  readDouble("joint_upper_m", m_jointUpperM);
  readDouble("minimum_effort_n", m_minimumEffortN);
  readDouble("maximum_effort_n", m_maximumEffortN);
  readDouble("default_effort_n", m_defaultEffortN);
  readString("joint_name", m_jointName);
  readString("conventional_grip_direction", m_gripDirection);
  readString("contact_spans_topic", m_contactSpansTopic);
  if (m_gripDirection != "external" && m_gripDirection != "internal") {
    setStatus("Unknown conventional grip direction");
    return;
  }
  const bool internal = m_gripDirection == "internal";
  readString("action_name", m_actionName);
  readString("limits_topic", m_limitsTopic);
  readString("gripper_state_topic", m_gripperStateTopic);
  readString("controller_manager_service", m_controllerManagerService);
  m_targetCaption->setText(internal ? "Target internal span:" : "Target aperture:");
  m_positionCaption->setText(internal ? "Internal span" : "Aperture");
  m_targetSpinBox->setToolTip(internal ? "Distance between the outer contact faces, in metres"
                                    : "Target task aperture in metres");
  std::string taskLabel;
  readString("task_position_label", taskLabel);
  if (!internal && !taskLabel.empty()) {
    m_targetCaption->setText("Target " + QString::fromStdString(taskLabel).toLower() + ":");
    m_positionCaption->setText(QString::fromStdString(taskLabel));
    m_targetSpinBox->setToolTip("Device-reported fingertip opening in metres");
  }
  m_openButton->setText(internal ? "Grip / expand" : "Open");
  m_closeButton->setText(internal ? "Release / contract" : "Close");
  if (!std::isfinite(m_jointLowerM) || !std::isfinite(m_jointUpperM) ||
      m_jointUpperM <= m_jointLowerM) {
    m_jointLowerM = 0.0;
    m_jointUpperM = 0.019;
  }
  if (!std::isfinite(m_maximumEffortN) || m_maximumEffortN <= 0.0) {
    m_maximumEffortN = 95.0;
  }
  if (!std::isfinite(m_minimumEffortN) || m_minimumEffortN < 0.0 ||
      m_minimumEffortN >= m_maximumEffortN) {
    m_minimumEffortN = 0.0;
  }
  if (!std::isfinite(m_defaultEffortN) ||
      m_defaultEffortN < m_minimumEffortN) {
    m_defaultEffortN = m_minimumEffortN;
  }
  m_effortSpinBox->setRange(m_minimumEffortN, m_maximumEffortN);
  std::string coordinateProfile{"2fg"};
  readString("realtime_coordinate_profile", coordinateProfile);
  const bool rgDefault = coordinateProfile == "rg" && m_minimumEffortN == 0.0;
  m_effortSpinBox->setSpecialValueText(rgDefault ? "Default" : "");
  m_effortSpinBox->setToolTip(rgDefault
      ? "Enter 0 to use the configured default force. Higher force increases travel speed."
      : "Force limit sent through the standard action effort field");
  const double effort = std::isfinite(m_savedEffortN)
                            ? m_savedEffortN
                            : m_defaultEffortN;
  m_effortSpinBox->setValue(
      std::clamp(effort, m_minimumEffortN, m_maximumEffortN));
  m_targetSpinBox->setRange(m_jointLowerM, m_jointUpperM);
  if (std::isfinite(m_savedTargetM)) {
    m_targetSpinBox->setValue(
        std::clamp(m_savedTargetM, m_jointLowerM, m_jointUpperM));
  }
  m_contactSpanSubscription.reset();
  m_limitSubscription.reset();
  m_gripperStateSubscription.reset();
  m_actionClient.reset();
  m_controllerListClient.reset();
  m_speedGetParametersClient.reset();
  m_actionClient =
      rclcpp_action::create_client<GripperAction>(m_node, m_actionName);
  m_controllerListClient =
      m_node->create_client<controller_manager_msgs::srv::ListControllers>(
          m_controllerManagerService);
  const auto resolved_action = m_node->get_node_topics_interface()->resolve_topic_name(m_actionName);
  const auto controller = resolved_action.substr(0, resolved_action.rfind('/'));
  try {
    m_stopClient = m_node->create_client<std_srvs::srv::Trigger>(controller + "/stop");
    m_stopState = stopStateFor(m_node, m_stopClient->get_service_name());
    m_speedGetParametersClient = m_node->create_client<GetParameters>(
        controller + "/get_parameters");
  } catch (const std::exception &error) {
    RCLCPP_WARN(m_node->get_logger(), "Cannot create gripper controller service clients: %s", error.what());
  }
  const auto state = m_sharedState;
  if (!internal) m_limitSubscription =
      m_node->create_subscription<control_msgs::msg::Float64Values>(
          m_limitsTopic, rclcpp::SensorDataQoS(),
          [state](const control_msgs::msg::Float64Values::SharedPtr message) {
            if (message->values.size() != 2) {
              return;
            }
            const double minimum = message->values[0];
            const double maximum = message->values[1];
            if (!std::isfinite(minimum) || !std::isfinite(maximum) ||
                minimum < 0.0 || maximum <= minimum) {
              return;
            }
            state->minimum_aperture_m.store(minimum, std::memory_order_relaxed);
            state->maximum_aperture_m.store(maximum, std::memory_order_relaxed);
            state->has_limits.store(true, std::memory_order_release);
          });
  if (internal) {
    m_contactSpanSubscription = m_node->create_subscription<onrobot_gripper_msgs::msg::ContactSpans>(
        m_contactSpansTopic, rclcpp::SensorDataQoS(),
        [state](const onrobot_gripper_msgs::msg::ContactSpans::SharedPtr msg) {
          const double age = msg->sample_age.sec + msg->sample_age.nanosec * 1e-9;
          const bool valid = msg->internal_span_valid && msg->internal_limits_valid &&
              (msg->internal_span_source == onrobot_gripper_msgs::msg::ContactSpans::SOURCE_DEVICE_COMPENSATED ||
               msg->internal_span_source == onrobot_gripper_msgs::msg::ContactSpans::SOURCE_DECLARATIVE) &&
              std::isfinite(msg->internal_span) && std::isfinite(msg->minimum_internal_span) &&
              std::isfinite(msg->maximum_internal_span) && msg->minimum_internal_span >= 0 &&
              msg->minimum_internal_span < msg->maximum_internal_span && age >= 0 && age <= 0.5;
          state->has_limits.store(valid);
          if (!valid) {
            state->has_measurement.store(false, std::memory_order_release);
            return;
          }
          state->measured_position.store(msg->internal_span);
          state->minimum_aperture_m.store(msg->minimum_internal_span);
          state->maximum_aperture_m.store(msg->maximum_internal_span);
          // Preserve source age rather than making a repeatedly published old
          // device sample appear fresh at every ROS arrival.
          state->last_measurement_ns.store(steadyNowNs() - static_cast<std::int64_t>(age * 1e9));
          state->has_measurement.store(true, std::memory_order_release);
        });
  }
  m_gripperStateSubscription =
      m_node->create_subscription<onrobot_gripper_msgs::msg::GripperState>(
          m_gripperStateTopic, rclcpp::SensorDataQoS(),
          [state, internal, taskResource = m_jointName](
              const onrobot_gripper_msgs::msg::GripperState::SharedPtr msg,
              const rclcpp::MessageInfo &info) {
            if (msg->task_resource != taskResource ||
                (msg->model != "2fg7" && msg->model != "2fg14" &&
                 msg->model != "rg2" && msg->model != "rg6" && msg->model != "rg2ft") ||
                (internal && msg->model != "2fg7" && msg->model != "2fg14")) {
              std::lock_guard<std::mutex> lock(state->grip_mutex);
              state->grip.valid = false;
              state->has_measurement.store(false, std::memory_order_release);
              return;
            }
            {
              std::lock_guard<std::mutex> lock(state->grip_mutex);
              const bool advanced = state->grip.observe(*msg, info, steadyNowNs());
              if (!internal && advanced) {
                state->measured_position.store(msg->task_aperture);
                state->last_measurement_ns.store(state->grip.observed_ns);
                state->has_measurement.store(state->grip.valid, std::memory_order_release);
              } else if (!internal && !state->grip.valid) {
                state->has_measurement.store(false, std::memory_order_release);
              }
            }
            state->faulted.store(msg->fault_code != 0 || msg->connection_state ==
                onrobot_gripper_msgs::msg::GripperState::CONNECTION_FAULTED);
            state->measured_effort.store(msg->force_valid && std::isfinite(msg->force)
                ? msg->force : std::numeric_limits<double>::quiet_NaN());
            state->safety_1_pushed.store(msg->safety_1_pushed);
            state->safety_1_triggered.store(msg->safety_1_triggered);
            state->safety_2_pushed.store(msg->safety_2_pushed);
            state->safety_2_triggered.store(msg->safety_2_triggered);
            state->safety_dc_error.store(msg->safety_dc_error);
            state->safety_status_valid.store(msg->safety_status_valid,
                                             std::memory_order_release);
          });
  if (m_speedSpinBox) {
    m_speedSpinBox->setEnabled(false);
  }
  RCLCPP_INFO(m_node->get_logger(),
              "Gripper panel: task '%s', feedback '%s', action '%s'",
              m_jointName.c_str(), internal ? m_contactSpanSubscription->get_topic_name()
                                           : m_gripperStateSubscription->get_topic_name(),
              resolved_action.c_str());
  setStatus("Connected to RViz ROS node; waiting for controller action");
}

bool GripperControlPanel::hasFreshMeasurement() const {
  const auto state = m_sharedState;
  if (!state || !state->has_measurement.load(std::memory_order_acquire) ||
      !std::isfinite(state->measured_position.load(std::memory_order_relaxed))) {
    return false;
  }
  const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  const auto received = state->last_measurement_ns.load(std::memory_order_acquire);
  std::lock_guard<std::mutex> lock(state->grip_mutex);
  // Internal contact spans supply the displayed opening, but must never
  // replace fresh typed identity and health information for command admission.
  return received > 0 && now >= received && now - received <= 1500000000LL &&
      state->grip.fresh(now);
}

void GripperControlPanel::sendGoal(double i_positionM) {
  if (stopPending()) return;
  if (m_sharedState && m_sharedState->faulted.load()) {
    setCommandWidgetsEnabled(false);
    setStatus("FAULT: restore valid state, then call recovery_controller/recover");
    return;
  }
  if (m_sharedState && m_sharedState->speed_control_available.load() &&
      steadyNowNs() - m_sharedState->speed_confirmed_ns.load() >=
          kSpeedPollIntervalNs + kSpeedReadTimeoutNs) {
    setStatus("Waiting for current conventional speed support");
    return;
  }
  auto action_client = m_actionClient;
  if (!action_client ||
      !action_client->wait_for_action_server(std::chrono::milliseconds(100))) {
    setStatus("Standard ros2_control gripper action is unavailable");
    return;
  }

  // Recheck at the click, even if the GUI's next periodic refresh has not
  // disabled the widgets yet. Never command from unavailable raw feedback.
  if (!hasFreshMeasurement()) {
    setCommandWidgetsEnabled(false);
    setStatus("State unavailable or stale; waiting for valid gripper feedback");
    return;
  }

  GripperAction::Goal goal;
  const auto stamp = m_node->now();
  if (stamp.nanoseconds() == 0) {
    setStatus("Waiting for ROS time");
    return;
  }
  goal.command.header.stamp = stamp;
  goal.command.name = {m_gripDirection == "internal" ? m_jointName + "/internal_span" : m_jointName};
  goal.command.position = {
      std::clamp(i_positionM, m_jointLowerM, m_jointUpperM)};
  goal.command.effort = {m_effortSpinBox->value()};
  if (m_sharedState->speed_control_available.load()) {
    goal.command.velocity = {m_speedSpinBox->value()};
  }

  const auto state = m_sharedState;
  if (m_stopState) {
    m_stopState->status.clear();
  }
  const auto generation = state->stop_generation.load();
  rclcpp_action::Client<GripperAction>::SendGoalOptions options;
  options.goal_response_callback = [state, generation](GoalHandle::SharedPtr i_goal) {
    if (generation != state->stop_generation.load()) return;
    state->action_status.store(i_goal ? kActionAccepted : kActionRejected,
                               std::memory_order_release);
  };
  options.feedback_callback =
      [state, generation](GoalHandle::SharedPtr,
              const std::shared_ptr<const GripperAction::Feedback> i_feedback) {
        if (generation != state->stop_generation.load() || !i_feedback || i_feedback->state.position.empty()) {
          return;
        }
        state->action_status.store(kActionMoving, std::memory_order_release);
      };
  options.result_callback = [state, generation](const GoalHandle::WrappedResult &i_result) {
    if (generation != state->stop_generation.load()) return;
    int status = kActionAborted;
    switch (i_result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      status = kActionSucceeded;
      break;
    case rclcpp_action::ResultCode::CANCELED:
      status = kActionCanceled;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      status = kActionAborted;
      break;
    default:
      break;
    }
    state->action_status.store(status, std::memory_order_release);
  };
  action_client->async_send_goal(goal, options);
  setStatus(QString("Sending %1 m goal")
                .arg(goal.command.position.front(), 0, 'f', 4));
}

std::shared_ptr<GripperControlPanel::StopState> GripperControlPanel::stopStateFor(
    const rclcpp::Node::SharedPtr &node, const char *service) {
  // RViz panels access this registry on the GUI thread. Keep requests with the
  // ROS node and resolved service when a panel is reloaded or removed.
  using WeakNode = std::weak_ptr<rclcpp::Node>;
  using Services = std::map<std::string, std::shared_ptr<StopState>>;
  static std::map<WeakNode, Services, std::owner_less<WeakNode>> states;
  for (auto entry = states.begin(); entry != states.end();) {
    if (entry->first.expired()) {
      entry = states.erase(entry);
    } else {
      ++entry;
    }
  }
  auto &state = states[node][service];
  if (!state) {
    state = std::make_shared<StopState>();
  }
  return state;
}

void GripperControlPanel::requestStop() {
  if (!m_stopState || stopPending() || !m_stopClient->service_is_ready()) return;
  ++m_sharedState->stop_generation;
  try {
    m_stopState->pending.emplace(m_stopClient->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>()));
    m_stopState->pending_client = m_stopClient;
    m_stopState->started_ns = steadyNowNs();
    m_stopState->status = "Requesting Stop";
    setCommandWidgetsEnabled(false);
    m_stopButton->setEnabled(false);
  } catch (const std::exception &) {
    m_stopState->status = "Could not send Stop. Check the gripper.";
  }
  setStatus(m_stopState->status);
}

void GripperControlPanel::pollStop() {
  if (stopPending()) {
    auto &state = *m_stopState;
    auto &pending = *state.pending;
    if (pending.valid() &&
        pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      try {
        const auto reply = pending.get();
        state.status = reply->success ? "Stop submitted. Check standstill."
            : "Stop unconfirmed. " + QString::fromStdString(reply->message);
        state.pending.reset();
        state.pending_client.reset();
      } catch (const std::exception &) {
        // A broken future leaves the delivery outcome unresolved.
      }
    }
    if (state.pending) {
      if (!state.pending->valid()) {
        state.status = "Stop response unavailable. Motion disabled.";
      } else if (steadyNowNs() - state.started_ns >= kStopReplyNoticeNs) {
        state.status = "Waiting for Stop response. Motion disabled.";
      }
    }
  }
  m_stopButton->setEnabled(m_stopState && !stopPending() && m_stopClient->service_is_ready());
}

bool GripperControlPanel::stopPending() const {
  return m_stopState && m_stopState->pending.has_value();
}

void GripperControlPanel::updateMeasuredState(double i_positionM,
                                              double i_effortN) {
  m_measuredLabel->clear();
  m_measuredPositionValue->setText(QString::number(i_positionM, 'f', 4));
  const bool effortValid = std::isfinite(i_effortN);
  m_measuredEffortCaption->setVisible(effortValid);
  m_measuredEffortValue->setVisible(effortValid);
  m_measuredEffortUnit->setVisible(effortValid);
  if (effortValid) {
    m_measuredEffortValue->setText(QString::number(i_effortN, 'f', 1));
  }
}

void GripperControlPanel::setCommandWidgetsEnabled(bool i_enabled) {
  if (m_commandWidgetsEnabled == i_enabled) {
    return;
  }
  for (auto *widget : m_commandWidgets) {
    widget->setEnabled(i_enabled);
  }
  m_commandWidgetsEnabled = i_enabled;
}

void GripperControlPanel::setStatus(const QString &i_text) {
  if (m_statusLabel) {
    m_statusLabel->setText(i_text);
    updateWrappedLabelHeight(m_statusLabel);
    if (i_text.startsWith("DISCONNECTED") ||
        i_text.startsWith("CONNECTION LOST") || i_text.startsWith("FAULT:")) {
      m_statusLabel->setStyleSheet(
          "QLabel { color: #d32f2f; font-weight: bold; }");
    } else if (i_text.startsWith("Connected")) {
      m_statusLabel->setStyleSheet(
          "QLabel { color: #2e7d32; font-weight: bold; }");
    } else if (i_text.startsWith("Controller online") ||
               i_text.startsWith("State online")) {
      m_statusLabel->setStyleSheet(
          "QLabel { color: #ef6c00; font-weight: bold; }");
    } else {
      m_statusLabel->setStyleSheet(QString());
    }
  }
}

void GripperControlPanel::requestSpeedParameters() {
  const auto state = m_sharedState;
  if (!state || !m_speedGetParametersClient) return;
  const auto generation = state->speed_request_generation.fetch_add(1) + 1;
  state->speed_read_in_flight.store(true);
  state->speed_read_started_ns.store(steadyNowNs());
  state->speed_last_read_ns.store(steadyNowNs());
  auto request = std::make_shared<GetParameters::Request>();
  request->names = {"conventional_speed_control", "model"};
  try {
    m_speedGetParametersClient->async_send_request(
        request, [state, generation](GetParametersClient::SharedFuture future) {
          if (state->speed_request_generation.load() != generation) return;
          state->speed_read_in_flight.store(false);
          try {
            const auto response = future.get();
            using Type = rcl_interfaces::msg::ParameterType;
            if (response->values.size() != 2 ||
                response->values[0].type != Type::PARAMETER_BOOL) return;
            const bool enabled = response->values[0].bool_value;
            const auto &model = response->values[1];
            const int model_id = model.type == Type::PARAMETER_STRING ?
                (model.string_value == "2fg7" ? 7 : model.string_value == "2fg14" ? 14 : 0) : 0;
            // Never silently fall back to an unbounded native command if a
            // speed-capable controller returns incomplete model information.
            if (enabled && model_id == 0) return;
            state->speed_model.store(model_id);
            state->speed_control_available.store(enabled);
            state->speed_confirmed_ns.store(steadyNowNs());
          } catch (const std::exception &) {
            // Existing confirmed state expires; a later poll can recover.
          }
        });
  } catch (const std::exception &) {
    state->speed_read_in_flight.store(false);
  }
}

void GripperControlPanel::updateSpeedPanel(bool command_ready) {
  if (!m_sharedState || !m_speedGroup) return;
  const bool supported = m_sharedState->speed_control_available.load();
  m_speedGroup->setVisible(supported);
  if (!supported) return;
  m_speedSpinBox->setMaximum(m_sharedState->speed_model.load() == 14 ? 0.360 : 0.400);
  m_speedSpinBox->setEnabled(command_ready);
  m_speedStatusLabel->setText(command_ready
      ? "Used by the next command."
      : "Waiting for current controller and feedback.");
}

void GripperControlPanel::load(const rviz_common::Config &i_config) {
  rviz_common::Panel::load(i_config);
  m_panelSettings.load(i_config);
  m_panelSettings.readDouble("target_aperture_m", m_savedTargetM);
  m_panelSettings.readDouble("effort_n", m_savedEffortN);
  double saved_speed = 0.100;
  if (m_panelSettings.readDouble("conventional_speed_m_s", saved_speed) &&
      std::isfinite(saved_speed) && saved_speed > 0.0) {
    m_speedSpinBox->setValue(saved_speed);
  }
  m_panelSettings.readDouble("joint_lower_m", m_jointLowerM);
  m_panelSettings.readDouble("joint_upper_m", m_jointUpperM);
  m_panelSettings.readDouble("minimum_effort_n", m_minimumEffortN);
  m_panelSettings.readDouble("maximum_effort_n", m_maximumEffortN);
  m_panelSettings.readDouble("default_effort_n", m_defaultEffortN);
  m_panelSettings.readString("joint_name", m_jointName);
  m_panelSettings.readString("action_name", m_actionName);
  m_panelSettings.readString("conventional_grip_direction", m_gripDirection);
  m_panelSettings.readString("contact_spans_topic", m_contactSpansTopic);
  m_panelSettings.readString("limits_topic", m_limitsTopic);
  m_panelSettings.readString("gripper_state_topic", m_gripperStateTopic);
  m_panelSettings.readString("controller_manager_service",
                             m_controllerManagerService);
  if (m_targetSpinBox && std::isfinite(m_savedTargetM) &&
      m_jointUpperM > m_jointLowerM) {
    m_targetSpinBox->setRange(m_jointLowerM, m_jointUpperM);
    m_targetSpinBox->setValue(
        std::clamp(m_savedTargetM, m_jointLowerM, m_jointUpperM));
  }
  if (m_effortSpinBox && std::isfinite(m_savedEffortN)) {
    m_effortSpinBox->setValue(
        std::clamp(m_savedEffortN, m_minimumEffortN, m_maximumEffortN));
  }
  // RViz versions differ in whether Panel::load runs before or after
  // onInitialize(). Recreating only this panel's ROS handles makes both
  // orders equivalent and applies saved per-instance routing immediately.
  if (m_node) {
    onInitialize();
  }
}

void GripperControlPanel::save(rviz_common::Config i_config) const {
  rviz_common::Panel::save(i_config);
  m_panelSettings.writeDouble(
      "target_aperture_m",
      m_targetSpinBox ? m_targetSpinBox->value()
                     : m_savedTargetM);
  m_panelSettings.writeDouble("effort_n",
                              m_effortSpinBox ? m_effortSpinBox->value()
                                              : m_savedEffortN);
  m_panelSettings.writeDouble("conventional_speed_m_s", m_speedSpinBox->value());
  m_panelSettings.writeDouble("joint_lower_m", m_jointLowerM);
  m_panelSettings.writeDouble("joint_upper_m", m_jointUpperM);
  m_panelSettings.writeDouble("minimum_effort_n", m_minimumEffortN);
  m_panelSettings.writeDouble("maximum_effort_n", m_maximumEffortN);
  m_panelSettings.writeDouble("default_effort_n", m_defaultEffortN);
  m_panelSettings.writeString("joint_name", m_jointName);
  m_panelSettings.writeString("action_name", m_actionName);
  m_panelSettings.writeString("conventional_grip_direction", m_gripDirection);
  m_panelSettings.writeString("contact_spans_topic", m_contactSpansTopic);
  m_panelSettings.writeString("limits_topic", m_limitsTopic);
  m_panelSettings.writeString("gripper_state_topic", m_gripperStateTopic);
  m_panelSettings.writeString("controller_manager_service",
                              m_controllerManagerService);
  m_panelSettings.save(i_config);
}

} // namespace onrobot_gripper_rviz_plugins

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_rviz_plugins::GripperControlPanel,
                       rviz_common::Panel)
