#include "onrobot_gripper_rviz_plugins/three_finger_control_panel.hpp"
#include "onrobot_gripper_rviz_plugins/branded_panel.hpp"
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
namespace onrobot_gripper_rviz_plugins {
ThreeFingerControlPanel::ThreeFingerControlPanel(QWidget *parent)
    : rviz_common::Panel(parent),
      shared_state_(std::make_shared<SharedState>()) {
  setObjectName("OnRobotThreeFingerControlPanel");
  applyOnRobotPanelStyle(this);
  auto *layout = new QVBoxLayout(this);
  layout->addWidget(createOnRobotPanelHeader(
      this, "Three-finger gripper control",
      "Move or grip by diameter through ros2_control"));
  auto *group = new QGroupBox("Conventional control", this);
  auto *form = new QFormLayout(group);
  form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  form->setRowWrapPolicy(QFormLayout::WrapLongRows);
  direction_box_ = new QComboBox(group);
  direction_box_->setObjectName("threeFingerDirection");
  direction_box_->addItems({"External grip", "Internal grip"});
  direction_box_->setToolTip(
      "External: inner edges of tips. Internal: outer edges of tips.");
  form->addRow("Direction:", direction_box_);
  target_spin_box_ = new QDoubleSpinBox(group);
  target_spin_box_->setObjectName("threeFingerTarget");
  target_spin_box_->setDecimals(1);
  target_spin_box_->setSingleStep(1);
  target_spin_box_->setSuffix(" mm");
  form->addRow("Target diameter:", target_spin_box_);
  force_spin_box_ = new QDoubleSpinBox(group);
  force_spin_box_->setObjectName("threeFingerForceTarget");
  force_spin_box_->setDecimals(1);
  force_spin_box_->setRange(1, 100);
  force_spin_box_->setValue(20);
  force_spin_box_->setSuffix(" %");
  form->addRow("Force target:", force_spin_box_);
  force_label_ =
      new QLabel("Device force setting in percent, not newtons.", group);
  force_label_->setObjectName("threeFingerForce");
  force_label_->setWordWrap(true);
  force_label_->setMinimumWidth(180);
  form->addRow(force_label_);
  layout->addWidget(group);
  auto *buttons = new QGridLayout();
  auto *close = new QPushButton("Close / Minimum", this);
  auto *open = new QPushButton("Open / Maximum", this);
  auto *demo = new QPushButton("70 mm", this);
  auto *move = new QPushButton("Move to target", this);
  auto *grip = grip_button_ = new QPushButton("Grip", this);
  stop_button_ = new QPushButton("Stop", this);
  move->setObjectName("threeFingerMove");
  grip->setObjectName("threeFingerGrip");
  stop_button_->setObjectName("threeFingerStop");
  buttons->addWidget(close, 0, 0);
  buttons->addWidget(open, 0, 1);
  buttons->addWidget(demo, 1, 0);
  buttons->addWidget(move, 1, 1);
  buttons->addWidget(grip, 2, 0);
  buttons->addWidget(stop_button_, 2, 1);
  layout->addLayout(buttons);
  command_widgets_ = {direction_box_,
                      target_spin_box_,
                      force_spin_box_,
                      close,
                      open,
                      demo,
                      move,
                      grip};
  for (auto *w : command_widgets_)
    w->setEnabled(false);
  stop_button_->setEnabled(false);
  auto *state_group = new QGroupBox("Live physical state", this);
  auto *state_form = new QFormLayout(state_group);
  state_form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
  state_form->setRowWrapPolicy(QFormLayout::WrapLongRows);
  measured_label_ = new QLabel("Waiting for gripper state", state_group);
  status_label_ = new QLabel("RViz panel is starting", state_group);
  measured_label_->setObjectName("threeFingerMeasured");
  status_label_->setObjectName("threeFingerConnection");
  for (auto *label : {measured_label_, status_label_}) {
    label->setWordWrap(true);
    label->setMinimumWidth(180);
  }
  state_form->addRow("Measured:", measured_label_);
  state_form->addRow("Connection:", status_label_);
  layout->addWidget(state_group);
  layout->addStretch(1);
  connect(move, &QPushButton::clicked, this,
          [this] { publishDiameter(target_spin_box_->value() / 1000); });
  connect(grip, &QPushButton::clicked, this,
          [this] { publishDiameter(target_spin_box_->value() / 1000, true); });
  connect(close, &QPushButton::clicked, this, [this] {
    target_spin_box_->setValue(minimum_diameter_m_ * 1000);
    publishDiameter(minimum_diameter_m_);
  });
  connect(open, &QPushButton::clicked, this, [this] {
    target_spin_box_->setValue(maximum_diameter_m_ * 1000);
    publishDiameter(maximum_diameter_m_);
  });
  connect(demo, &QPushButton::clicked, this, [this] {
    const double d = std::clamp(.070, minimum_diameter_m_, maximum_diameter_m_);
    target_spin_box_->setValue(d * 1000);
    publishDiameter(d);
  });
  connect(direction_box_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          [this] {
            direction_ =
                direction_box_->currentIndex() ? "internal" : "external";
            updateLiveState();
          });
  connect(stop_button_, &QPushButton::clicked, this, [this] {
    if (!stop_client_ || !stop_client_->service_is_ready())
      return;
    const auto shared = shared_state_;
    stop_client_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>(),
        [shared](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
          std::lock_guard<std::mutex> lock(shared->mutex);
          shared->result = future.get()->message;
          shared->result_time = Clock::now();
        });
  });
  state_timer_ = new QTimer(this);
  state_timer_->setInterval(100);
  connect(state_timer_, &QTimer::timeout, this, [this] { updateLiveState(); });
  state_timer_->start();
}
ThreeFingerControlPanel::~ThreeFingerControlPanel() { state_timer_->stop(); }
void ThreeFingerControlPanel::readSettings() {
  auto read = [this](const char *key, std::string &value) {
    if (!panel_settings_.readString(key, value) && node_)
      value = readOrDeclare(node_, key, value);
  };
  read("three_finger_command_topic", command_topic_);
  read("task_resource", task_resource_);
  read("limits_topic", limits_topic_);
  read("gripper_state_topic", gripper_state_topic_);
  read("three_finger_grip_direction", direction_);
  if (!panel_settings_.readDouble("three_finger_default_force_percent",
                                  configured_force_percent_) &&
      node_)
    configured_force_percent_ = readOrDeclare(
        node_, "three_finger_default_force_percent", configured_force_percent_);
  if (!std::isfinite(configured_force_percent_) ||
      configured_force_percent_ < 1 || configured_force_percent_ > 100)
    configured_force_percent_ = 20;
}
void ThreeFingerControlPanel::onInitialize() {
  state_subscription_.reset();
  gripper_state_subscription_.reset();
  client_.reset();
  stop_client_.reset();
  shared_state_ = std::make_shared<SharedState>();
  command_ready_ = false;
  for (auto *widget : command_widgets_)
    widget->setEnabled(false);
  stop_button_->setEnabled(false);
  measured_label_->setText("Waiting for gripper state");
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) {
    status_label_->setText("DISCONNECTED: RViz ROS node unavailable");
    return;
  }
  node_ = abstraction->get_raw_node();
  readSettings();
  force_spin_box_->setValue(configured_force_percent_);
  direction_box_->setCurrentIndex(direction_ == "internal" ? 1 : 0);
  // Preserve saved controller topic settings from earlier panel versions.
  const std::string suffix = "/commands";
  if (command_topic_.size() <= suffix.size() ||
      command_topic_.compare(command_topic_.size() - suffix.size(),
                             suffix.size(), suffix) != 0) {
    status_label_->setText(
        "Set three_finger_command_topic to <controller>/commands");
    return;
  }
  const auto controller =
      command_topic_.substr(0, command_topic_.size() - suffix.size());
  client_ =
      rclcpp_action::create_client<Action>(node_, controller + "/command");
  stop_client_ =
      node_->create_client<std_srvs::srv::Trigger>(controller + "/stop");
  const auto shared = shared_state_;
  state_subscription_ = node_->create_subscription<State>(
      controller + "/state", rclcpp::SensorDataQoS(),
      [shared, task = task_resource_](State::ConstSharedPtr message,
                                      const rclcpp::MessageInfo &info) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        const auto now = Clock::now();
        if (message->task_resource != task ||
            (message->model != "3fg15" && message->model != "3fg25")) {
          shared->has_state = false;
          return;
        }
        const auto &gid = info.get_rmw_message_info().publisher_gid;
        const std::string publisher(reinterpret_cast<const char *>(gid.data),
                                    sizeof(gid.data));
        if (shared->publisher != publisher) {
          shared->publisher = publisher;
          shared->sequence = 0;
          // A restarted controller cannot return the previous action result.
          // Its fresh ready state must be able to enable this panel again.
          shared->pending = false;
          ++shared->command_generation;
          shared->result.clear();
        }
        const bool healthy = message->valid && message->sample_sequence > 0 &&
                             std::isfinite(message->external_diameter) &&
                             std::isfinite(message->internal_diameter) &&
                             std::isfinite(message->velocity) &&
                             std::isfinite(message->sample_age) &&
                             message->sample_age >= 0 &&
                             message->sample_age <= .5;
        if (!healthy)
          shared->measurement_healthy = false;
        if (message->sample_sequence > shared->sequence) {
          shared->sequence = message->sample_sequence;
          shared->measured = now;
          shared->measurement_healthy = healthy;
        }
        shared->state = *message;
        shared->received = now;
        shared->has_state = true;
      });
  gripper_state_subscription_ =
      node_->create_subscription<onrobot_gripper_msgs::msg::GripperState>(
          gripper_state_topic_, rclcpp::SensorDataQoS(),
          [shared, task = task_resource_](
              onrobot_gripper_msgs::msg::GripperState::ConstSharedPtr m) {
            if (m->task_resource != task || !m->physical_position_valid ||
                !std::isfinite(m->physical_position))
              return;
            std::lock_guard<std::mutex> lock(shared->mutex);
            shared->angle = m->physical_position;
            shared->angle_time = Clock::now();
          });
}
void ThreeFingerControlPanel::publishDiameter(double diameter, bool grip) {
  updateLiveState();
  if (!command_ready_ || !std::isfinite(diameter) ||
      (grip && !grip_button_->isEnabled()))
    return;
  Action::Goal goal;
  goal.command = grip ? Action::Goal::GRIP : Action::Goal::MOVE;
  goal.grip_type = direction_box_->currentIndex() ? Action::Goal::INTERNAL
                                                  : Action::Goal::EXTERNAL;
  goal.diameter =
      std::clamp(diameter, minimum_diameter_m_, maximum_diameter_m_);
  goal.force_percent = force_spin_box_->value();
  const auto shared = shared_state_;
  uint64_t generation;
  {
    std::lock_guard<std::mutex> lock(shared->mutex);
    generation = ++shared->command_generation;
    shared->pending = true;
    shared->result.clear();
  }
  rclcpp_action::Client<Action>::SendGoalOptions options;
  options.goal_response_callback = [shared, generation](auto handle) {
    if (!handle) {
      std::lock_guard<std::mutex> lock(shared->mutex);
      if (generation != shared->command_generation)
        return;
      shared->pending = false;
      shared->result =
          "Command rejected; check live limits and controller state";
      shared->result_time = Clock::now();
    }
  };
  options.result_callback = [shared, generation](const auto &result) {
    std::lock_guard<std::mutex> lock(shared->mutex);
    if (generation != shared->command_generation)
      return;
    shared->pending = false;
    shared->result = result.result ? result.result->message
                                   : "Command ended without a result";
    shared->result_time = Clock::now();
  };
  try {
    (void)client_->async_send_goal(goal, options);
  } catch (const std::exception &e) {
    std::lock_guard<std::mutex> lock(shared->mutex);
    shared->pending = false;
    shared->result = e.what();
    shared->result_time = Clock::now();
  }
  updateLiveState();
}
void ThreeFingerControlPanel::updateLiveState() {
  const auto now = Clock::now();
  std::lock_guard<std::mutex> lock(shared_state_->mutex);
  const auto &shared = *shared_state_;
  const auto &s = shared.state;
  const double elapsed =
      std::chrono::duration<double>(now - shared.received).count();
  const bool fresh =
      shared.has_state && shared.measurement_healthy && s.valid &&
      std::isfinite(s.sample_age) && s.sample_age >= 0 &&
      elapsed + s.sample_age <= .5 &&
      std::chrono::duration<double>(now - shared.measured).count() <= .5;
  const bool internal = direction_box_->currentIndex() == 1;
  const double low =
      internal ? s.minimum_internal_diameter : s.minimum_external_diameter;
  const double high =
      internal ? s.maximum_internal_diameter : s.maximum_external_diameter;
  const bool limits =
      std::isfinite(low) && std::isfinite(high) && low >= 0 && high > low;
  command_ready_ = fresh && limits && s.ready && s.controller_active &&
                   s.calibration_valid && !shared.pending && client_ &&
                   client_->action_server_is_ready();
  for (auto *w : command_widgets_)
    w->setEnabled(command_ready_);
  grip_button_->setEnabled(command_ready_ && s.grip_supported);
  force_spin_box_->setEnabled(command_ready_ && s.grip_supported);
  stop_button_->setEnabled(stop_client_ && stop_client_->service_is_ready());
  if (limits) {
    minimum_diameter_m_ = low;
    maximum_diameter_m_ = high;
    target_spin_box_->setRange(std::ceil(low * 10000 - 1e-8) / 10,
                               std::floor(high * 10000 + 1e-8) / 10);
  }
  if (fresh) {
    auto yes = [](bool value) { return value ? "Yes" : "No"; };
    QString text =
        QString("External diameter %1 mm\nInternal diameter %2 mm\nVelocity %3 "
                "mm/s\nGrip detected: %4\nForce grip detected: %5\nCalibration "
                "valid: %6\nGrip lost: %7")
            .arg(s.external_diameter * 1000, 0, 'f', 1)
            .arg(s.internal_diameter * 1000, 0, 'f', 1)
            .arg(s.velocity * 1000, 0, 'f', 1)
            .arg(s.grip_supported ? yes(s.grip_detected) : "N/A")
            .arg(s.grip_supported ? yes(s.force_grip_detected) : "N/A")
            .arg(yes(s.calibration_valid))
            .arg(s.grip_supported ? yes(s.grip_lost) : "N/A");
    if (std::chrono::duration<double>(now - shared.angle_time).count() <= .5)
      text +=
          QString("\nURDF finger joint %1 rad").arg(shared.angle, 0, 'f', 3);
    measured_label_->setText(text);
    force_label_->setText(
        !s.grip_supported
            ? QString("Isaac evaluation: Move only. Grip and force control unavailable.")
            : s.force_percent_valid
            ? QString("Device setting: %1% (not measured contact force)")
                  .arg(s.force_percent, 0, 'f', 1)
            : "Device force setting unavailable");
    status_label_->setText("Connected: " + QString::fromStdString(s.status));
  } else {
    measured_label_->setText("Diameter unavailable or stale");
    force_label_->setText("Device force setting unavailable");
    status_label_->setText("Waiting for fresh controller state");
  }
  if (!shared.result.empty() &&
      std::chrono::duration<double>(now - shared.result_time).count() < 2)
    status_label_->setText(QString::fromStdString(shared.result));
}
void ThreeFingerControlPanel::load(const rviz_common::Config &config) {
  rviz_common::Panel::load(config);
  panel_settings_.load(config);
  readSettings();
  force_spin_box_->setValue(configured_force_percent_);
  direction_box_->setCurrentIndex(direction_ == "internal" ? 1 : 0);
  if (node_)
    onInitialize();
}
void ThreeFingerControlPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  panel_settings_.writeString("three_finger_command_topic", command_topic_);
  panel_settings_.writeString("task_resource", task_resource_);
  panel_settings_.writeString("limits_topic", limits_topic_);
  panel_settings_.writeString("gripper_state_topic", gripper_state_topic_);
  panel_settings_.writeString("three_finger_grip_direction", direction_);
  panel_settings_.writeDouble("three_finger_default_force_percent",
                              force_spin_box_->value());
  panel_settings_.save(config);
}
} // namespace onrobot_gripper_rviz_plugins
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_rviz_plugins::ThreeFingerControlPanel,
                       rviz_common::Panel)
