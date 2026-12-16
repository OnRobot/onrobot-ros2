#include "onrobot_gripper_rviz_plugins/rg2ft_sensor_panel.hpp"
#include "onrobot_gripper_rviz_plugins/branded_panel.hpp"
#include <algorithm>
#include <cmath>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QPointer>
#include <QSignalBlocker>
#include <QScreen>
#include <QScrollArea>
#include <QTimer>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace onrobot_gripper_rviz_plugins {
namespace {
bool recent(double age, double limit) {
  return std::isfinite(age) && age >= 0 && age < limit;
}
}

Rg2FtSensorPanel::Rg2FtSensorPanel(QWidget *parent) : rviz_common::Panel(parent) {
  applyOnRobotPanelStyle(this);
  auto *outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);
  auto *scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  auto *content = new QWidget(scroll);
  auto *layout = new QVBoxLayout(content);
  layout->setSizeConstraint(QLayout::SetMinimumSize);
  scroll->setWidget(content);
  outer->addWidget(scroll);
  layout->addWidget(createOnRobotPanelHeader(this, QStringLiteral("RG2-FT sensors"), QString(), 120));
  auto *table = new QGridLayout;
  const std::array<QString, 7> names = {"Proximity (mm)", "Fx (N)", "Fy (N)", "Fz (N)",
                                       "Tx (Nm)", "Ty (Nm)", "Tz (Nm)"};
  table->addWidget(new QLabel("Left", this), 0, 0, Qt::AlignRight);
  table->addWidget(new QLabel("Reading", this), 0, 1, Qt::AlignCenter);
  table->addWidget(new QLabel("Right", this), 0, 2, Qt::AlignRight);
  for (size_t row = 0; row < names.size(); ++row) {
    table->addWidget(new QLabel(names[row], this), row + 1, 1, Qt::AlignCenter);
    for (size_t side = 0; side < 2; ++side) {
      auto *value = new QLabel("N/A", this);
      value->setObjectName(QString("rg2ftValue%1_%2").arg(side).arg(row));
      value->setMinimumWidth(65);
      value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
      value->setTextInteractionFlags(Qt::TextSelectableByMouse);
      m_values[side][row] = value;
      table->addWidget(value, row + 1, side * 2);
    }
  }
  table->setColumnStretch(0, 1); table->setColumnStretch(2, 1);
  for (int row = 0; row < table->rowCount(); ++row)
    table->setRowMinimumHeight(row, m_values[0][0]->sizeHint().height());
  layout->addLayout(table);
  m_health = new QLabel("Waiting for sensor state", this);
  m_health->setWordWrap(true);
  layout->addWidget(m_health);
  auto *tareHint = new QLabel("Remove external loads and press Stop before zeroing.", this);
  tareHint->setWordWrap(true); layout->addWidget(tareHint);
  m_zeroButton = new QPushButton("Zero fingertip F/T", this);
  m_zeroButton->setObjectName("rg2ftZeroFt"); m_zeroButton->setEnabled(false);
  m_zeroButton->setToolTip("Tare both fingertips in this stationary setup. This changes reported forces and torques.");
  connect(m_zeroButton, &QPushButton::clicked, this, [this] { sendTrigger(false); });
  layout->addWidget(m_zeroButton);
  layout->addWidget(new QLabel("Proximity offsets (mm)", this));
  auto *offsets = new QGridLayout;
  for (size_t side = 0; side < 2; ++side) {
    offsets->addWidget(new QLabel(side == 0 ? "Left" : "Right", this), 0, side);
    auto *input = new QDoubleSpinBox(this);
    input->setObjectName(side == 0 ? "rg2ftLeftOffset" : "rg2ftRightOffset");
    input->setRange(0, 3276.7); input->setDecimals(1); input->setSingleStep(0.1);
    input->setKeyboardTracking(false); input->setEnabled(false);
    input->setToolTip("Subtracted from the sensor distance. Apply to update the Compute Box configuration.");
    connect(input, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double) { m_edited = true; });
    m_offsets[side] = input; offsets->addWidget(input, 1, side);
  }
  layout->addLayout(offsets);
  m_readback = new QLabel("Current offsets: N/A", this);
  m_readback->setObjectName("rg2ftOffsetReadback");
  m_readback->setWordWrap(true); layout->addWidget(m_readback);
  m_save = new QPushButton("Apply offsets", this);
  m_save->setObjectName("rg2ftSaveOffsets"); m_save->setEnabled(false);
  connect(m_save, &QPushButton::clicked, this, &Rg2FtSensorPanel::saveOffsets);
  layout->addWidget(m_save);
  m_status = new QLabel("Settings are read-only", this);
  m_status->setObjectName("rg2ftSettingsStatus"); m_status->setWordWrap(true);
  layout->addWidget(m_status);
  m_tiltButton = new QPushButton("Set current tilt as upright", this);
  m_tiltButton->setObjectName("rg2ftZeroTilt"); m_tiltButton->setEnabled(false);
  m_tiltButton->setToolTip("Change only the RViz tilt reference. Requires the IMU pose viewer and fresh IMU data.");
  connect(m_tiltButton, &QPushButton::clicked, this, [this] { sendTrigger(true); });
  layout->addWidget(m_tiltButton);
  m_tiltStatus = new QLabel(this); m_tiltStatus->setObjectName("rg2ftTiltStatus");
  m_tiltStatus->setWordWrap(true); layout->addWidget(m_tiltStatus);
  layout->addStretch();
  m_timer = new QTimer(this); m_timer->setInterval(50);
  connect(m_timer, &QTimer::timeout, this, &Rg2FtSensorPanel::updateView);
  m_timer->start();
}

Rg2FtSensorPanel::~Rg2FtSensorPanel() {
  m_timer->stop(); clearRequest();
  m_stateSubscription.reset(); m_settingsSubscription.reset();
}

void Rg2FtSensorPanel::clearRequest() {
  if (m_request && m_client) m_client->remove_pending_request(m_request->request_id);
  m_request.reset();
  m_zero.clear(); m_tilt.clear();
}

void Rg2FtSensorPanel::TriggerCall::clear() {
  if (request && client) client->remove_pending_request(request->request_id);
  request.reset();
}

void Rg2FtSensorPanel::onInitialize() {
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction) return;
  m_node = abstraction->get_raw_node();
  // Write authority is not stored in RViz files or inferred from replayed state.
  m_allowWrites = readOrDeclare(m_node, "rg2ft_enable_sensor_settings", false);
  bindRos();
  QTimer::singleShot(300, this, &Rg2FtSensorPanel::placeInRightDock);
}

void Rg2FtSensorPanel::bindRos() {
  clearRequest();
  m_stateSubscription.reset(); m_settingsSubscription.reset(); m_imuSubscription.reset(); m_client.reset();
  m_zero.client.reset(); m_tilt.client.reset();
  m_initialized = false; m_edited = false; m_capture.clear(); m_canSave = false;
  m_shared = std::make_shared<Shared>();
  if (m_service.empty() && m_zeroService.empty() && m_tiltService.empty()) {
    m_status->setText("Read-only view. Sensor settings and the tilt reference cannot be changed here.");
  } else {
    m_status->setText(m_allowWrites ? "Press Stop before changing fingertip settings." :
        "Read-only. Use enable_sensor_settings:=true to change fingertip settings.");
  }
  m_tiltStatus->clear();
  if (!m_node) return;
  const auto shared = m_shared;
  m_stateSubscription = m_node->create_subscription<State>(m_stateTopic, rclcpp::SensorDataQoS(),
      [shared](State::SharedPtr message) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        const auto now = Clock::now();
        const bool changed = !shared->state || shared->state->capture_id != message->capture_id;
        const std::array<const onrobot_gripper_msgs::msg::Rg2FtSensorHealth *, 4> health = {
            &message->left_force_torque.health, &message->right_force_torque.health,
            &message->left_proximity.health, &message->right_proximity.health};
        for (size_t i = 0; i < health.size(); ++i) {
          if (changed || health[i]->observed_accepted_update_count > shared->counts[i])
            shared->progressed[i] = now;
          shared->counts[i] = health[i]->observed_accepted_update_count;
        }
        shared->state = std::move(message); shared->received = now;
      });
  m_settingsSubscription = m_node->create_subscription<Settings>(m_settingsTopic, rclcpp::SensorDataQoS(),
      [shared](Settings::SharedPtr message) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        shared->settings = std::move(message); shared->settings_received = Clock::now();
      });
  if (!m_service.empty()) m_client = m_node->create_client<Offsets>(m_service);
  if (!m_zeroService.empty()) m_zero.client = m_node->create_client<Trigger>(m_zeroService);
  if (!m_tiltService.empty()) m_tilt.client = m_node->create_client<Trigger>(m_tiltService);
  const auto clock = m_node->get_clock();
  m_imuSubscription = m_node->create_subscription<Imu>(m_imuTopic, rclcpp::SensorDataQoS(),
      [shared, clock](Imu::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        const auto now = clock->now().nanoseconds();
        const auto stamp = int64_t(msg->received_time.sec) * 1000000000 + msg->received_time.nanosec;
        if (now < shared->imu_clock) { shared->imu_stamp.reset(); shared->imu_deadline = {}; }
        shared->imu_clock = now;
        const double age = std::max(msg->response_age_s, (now - stamp) * 1e-9);
        double norm = 0;
        for (double v : msg->tilt_wxyz) norm += v * v;
        if (!msg->available || !msg->usable || stamp < 0 || msg->received_time.nanosec >= 1000000000 ||
            !std::isfinite(norm) || norm < 1e-12 ||
            !recent(msg->response_age_s, 0.5) || !recent(age, 0.5) || stamp > now + 500000000) {
          shared->imu_deadline = {};
        } else if (!shared->imu_stamp || stamp > *shared->imu_stamp) {
          shared->imu_stamp = stamp;
          shared->imu_deadline = Clock::now() +
              std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(0.5 - age));
        }
      });
  updateView();
}

void Rg2FtSensorPanel::updateView() {
  if (!m_shared) return;
  const auto now = Clock::now();
  if (m_request) {
    if (m_request->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      try {
        const auto result = m_request->get();
        m_status->setText(QString::fromStdString(result->message));
      } catch (const std::exception &) { m_status->setText("Result unavailable. Check configured offsets before trying again."); }
      m_request.reset();
    } else if (now - m_requestedAt > std::chrono::seconds(10)) {
      m_client->remove_pending_request(m_request->request_id); m_request.reset();
      m_status->setText("Result timed out. Check configured offsets before trying again. No automatic retry.");
    }
  }
  auto pollTrigger = [now](TriggerCall &call, QLabel *status, bool tilt) {
    if (!call.request) return;
    if (call.request->wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
      try {
        const auto result = call.request->get();
        if (result->success && tilt) status->setText("Reference requested. The next fresh tilt defines upright.");
        else status->setText((result->success ? QString("F/T zero confirmed. ") : QString("Not confirmed: ")) +
            QString::fromStdString(result->message));
      } catch (const std::exception &) { status->setText("Result unknown. No automatic retry."); }
      call.request.reset();
    } else if (now - call.sent > std::chrono::seconds(10)) {
      call.clear(); status->setText("Result timed out. Outcome unknown. No automatic retry.");
    }
  };
  pollTrigger(m_zero, m_status, false); pollTrigger(m_tilt, m_tiltStatus, true);
  std::lock_guard<std::mutex> lock(m_shared->mutex);
  const auto &state = m_shared->state;
  const auto &settings = m_shared->settings;
  const auto age = std::chrono::duration<double>(now - m_shared->received).count();
  const bool connected = state && state->connected && state->response_recent && !state->transport_fault &&
      recent(age, 0.25) && recent(state->response_age_s + age, 0.5);
  if (state && state->capture_id != m_capture) {
    if (!m_capture.empty()) {
      clearRequest();
      if (m_client || m_zero.client || m_tilt.client)
        m_status->setText("Device session changed. Check fingertip settings before making changes.");
      m_tiltStatus->clear();
    }
    m_capture = state->capture_id; m_initialized = false; m_edited = false;
  }
  auto usable = [&](const auto &health, size_t index) {
    return connected && health.observed && health.valid && health.usable && health.accepted_update_age_available &&
        recent(health.accepted_update_age_s + age, 0.1) &&
        recent(std::chrono::duration<double>(now - m_shared->progressed[index]).count(), 0.1);
  };
  int available = 0;
  for (size_t side = 0; side < 2; ++side) {
    for (size_t row = 0; row < 7; ++row) {
      double number = 0; bool valid = false; uint32_t status = 0;
      if (state) {
        const auto &ft = side == 0 ? state->left_force_torque : state->right_force_torque;
        const auto &proximity = side == 0 ? state->left_proximity : state->right_proximity;
        const auto &health = row == 0 ? proximity.health : ft.health;
        valid = usable(health, row == 0 ? side + 2 : side);
        number = row == 0 ? proximity.distance_m * 1000.0 : row <= 3 ? ft.force_n[row - 1] : ft.torque_nm[row - 4];
        status = health.status;
      }
      valid = valid && std::isfinite(number);
      if (valid) ++available;
      m_values[side][row]->setText(valid ? QString::number(number, 'f', row >= 4 ? 3 : row == 0 ? 1 : 2) : "N/A");
      m_values[side][row]->setToolTip(valid ? "Live sensor reading" :
          QString("Unavailable or stale. Sensor status: %1").arg(status));
    }
  }
  m_health->setText(!connected ? "Waiting for fresh sensor state" : available == 14 ?
      "Live readings" : "N/A: sensor unavailable or stale (hover for status)");
  const bool current_settings = settings && settings->capture_id == m_capture &&
      recent(std::chrono::duration<double>(now - m_shared->settings_received).count(), 0.5);
  const bool have_settings = current_settings && settings->available &&
      std::isfinite(settings->readback_age_s) && settings->readback_age_s >= 0 &&
      std::isfinite(settings->left_proximity_offset_m) && std::isfinite(settings->right_proximity_offset_m) &&
      settings->left_proximity_offset_m >= 0 && settings->left_proximity_offset_m <= 3.2767 &&
      settings->right_proximity_offset_m >= 0 && settings->right_proximity_offset_m <= 3.2767;
  if (have_settings) {
    m_readback->setText(QString("Current offsets: left %1 mm, right %2 mm")
        .arg(settings->left_proximity_offset_m * 1000, 0, 'f', 1)
        .arg(settings->right_proximity_offset_m * 1000, 0, 'f', 1));
    m_readback->setToolTip(QString("Configuration read %1 seconds ago")
        .arg(settings->readback_age_s, 0, 'f', 1));
    if (!m_initialized && !m_edited) {
      const QSignalBlocker left(m_offsets[0]), right(m_offsets[1]);
      m_offsets[0]->setValue(settings->left_proximity_offset_m * 1000);
      m_offsets[1]->setValue(settings->right_proximity_offset_m * 1000);
      m_initialized = true;
    }
  } else m_readback->setText("Current offsets: N/A");
  const bool canWrite = m_allowWrites && connected && current_settings && settings->write_enabled &&
      !settings->operation_pending && state->mechanics_usable && !state->busy &&
      !m_request && !m_zero.request;
  m_canSave = canWrite && have_settings && m_client && m_client->service_is_ready();
  auto usableWrench = [&](const auto &ft, size_t side) {
    auto finite = [](double value) { return std::isfinite(value); };
    return usable(ft.health, side) && std::all_of(ft.force_n.begin(), ft.force_n.end(), finite) &&
        std::all_of(ft.torque_nm.begin(), ft.torque_nm.end(), finite);
  };
  m_zeroButton->setEnabled(canWrite && !state->grip_detected && usableWrench(state->left_force_torque, 0) &&
      usableWrench(state->right_force_torque, 1) && m_zero.client && m_zero.client->service_is_ready());
  m_tiltButton->setEnabled(now < m_shared->imu_deadline && m_tilt.client &&
      m_tilt.client->service_is_ready() && !m_tilt.request);
  m_save->setEnabled(m_canSave);
  for (auto *offset : m_offsets) offset->setEnabled(m_allowWrites && have_settings && !m_request && !m_zero.request);
}

void Rg2FtSensorPanel::sendTrigger(bool tilt) {
  updateView();
  if (!(tilt ? m_tiltButton : m_zeroButton)->isEnabled()) return;
  auto &call = tilt ? m_tilt : m_zero;
  auto *status = tilt ? m_tiltStatus : m_status;
  try {
    call.request.emplace(call.client->async_send_request(std::make_shared<Trigger::Request>()));
    call.sent = Clock::now();
    status->setText(tilt ? "Requesting tilt reference..." : "Zeroing both fingertips; waiting for confirmation...");
  } catch (const std::exception &) { status->setText("Could not send request. No automatic retry."); }
  updateView();
}

void Rg2FtSensorPanel::saveOffsets() {
  updateView(); // Do not use an enabled button as proof of current feedback.
  if (!m_canSave) return;
  auto request = std::make_shared<Offsets::Request>();
  request->left_offset_m = m_offsets[0]->value() * 0.001;
  request->right_offset_m = m_offsets[1]->value() * 0.001;
  try {
    m_request.emplace(m_client->async_send_request(request));
    m_requestedAt = Clock::now(); m_status->setText("Applying offsets; waiting for confirmation...");
  } catch (const std::exception &) { m_status->setText("Could not send offsets. No automatic retry."); }
  updateView();
}

void Rg2FtSensorPanel::load(const rviz_common::Config &config) {
  rviz_common::Panel::load(config); m_panelSettings.load(config);
  m_panelSettings.readString("rg2ft_state_topic", m_stateTopic);
  m_panelSettings.readString("rg2ft_settings_topic", m_settingsTopic);
  m_panelSettings.readString("rg2ft_offsets_service", m_service);
  m_panelSettings.readString("rg2ft_zero_service", m_zeroService);
  m_panelSettings.readString("rg2ft_tilt_service", m_tiltService);
  m_panelSettings.readString("rg2ft_imu_topic", m_imuTopic);
  if (m_node) bindRos();
}

void Rg2FtSensorPanel::save(rviz_common::Config config) const {
  rviz_common::Panel::save(config);
  m_panelSettings.writeString("rg2ft_state_topic", m_stateTopic);
  m_panelSettings.writeString("rg2ft_settings_topic", m_settingsTopic);
  m_panelSettings.writeString("rg2ft_offsets_service", m_service);
  m_panelSettings.writeString("rg2ft_zero_service", m_zeroService);
  m_panelSettings.writeString("rg2ft_tilt_service", m_tiltService);
  m_panelSettings.writeString("rg2ft_imu_topic", m_imuTopic);
  m_panelSettings.save(config);
}

void Rg2FtSensorPanel::placeInRightDock() {
  QDockWidget *dock = nullptr; QMainWindow *window = nullptr;
  for (auto *parent = parentWidget(); parent; parent = parent->parentWidget()) {
    if (!dock) dock = qobject_cast<QDockWidget *>(parent);
    if (!window) window = qobject_cast<QMainWindow *>(parent);
  }
  if (dock && window && window->dockWidgetArea(dock) == Qt::LeftDockWidgetArea) {
    window->addDockWidget(Qt::RightDockWidgetArea, dock); dock->setMinimumWidth(300);
    // Recalculate after Qt has removed this panel from its initial left stack.
    // Otherwise that temporary stack can leave the window taller than the screen.
    const QPointer<QMainWindow> main_window(window);
    const QPointer<QDockWidget> sensor_dock(dock);
    QTimer::singleShot(0, this, [this, main_window, sensor_dock]() {
      if (!main_window || !sensor_dock || sensor_dock->isFloating() ||
          main_window->dockWidgetArea(sensor_dock) != Qt::RightDockWidgetArea) return;
      main_window->layout()->invalidate();
      main_window->layout()->activate();
      if (auto *screen = main_window->screen()) {
        const int height = std::max(480, screen->availableGeometry().height() - 80);
        main_window->resize(main_window->width(), std::min(main_window->height(), height));
      }
      main_window->resizeDocks({sensor_dock}, {sizeHint().height() + 30}, Qt::Vertical);
    });
  }
}
}
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_rviz_plugins::Rg2FtSensorPanel, rviz_common::Panel)
