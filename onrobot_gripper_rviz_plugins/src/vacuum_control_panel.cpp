#include "onrobot_gripper_rviz_plugins/vacuum_control_panel.hpp"
#include "onrobot_gripper_rviz_plugins/branded_panel.hpp"
#include <QEvent>
#include <QGridLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTextDocument>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace onrobot_gripper_rviz_plugins {
namespace {
// Reserve space for messages without letting long replies resize the controls.
// Longer messages remain selectable and readable by scrolling.
class MessageView final : public QPlainTextEdit {
public:
  MessageView(int lines, QWidget *parent)
      : QPlainTextEdit(parent), lines_(lines) {
    setReadOnly(true);
    setFrameShape(QFrame::NoFrame);
    setStyleSheet("QPlainTextEdit { background: transparent; }");
    document()->setDocumentMargin(0);
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    ensurePolished();
    updateHeight();
  }

protected:
  void changeEvent(QEvent *event) override {
    QPlainTextEdit::changeEvent(event);
    if (event->type() == QEvent::FontChange || event->type() == QEvent::StyleChange)
      updateHeight();
  }

private:
  void updateHeight() { setFixedHeight(lines_ * fontMetrics().lineSpacing() + 2); }
  int lines_;
};
} // namespace

using namespace std::chrono_literals;
VacuumControlPanel::VacuumControlPanel(QWidget *parent)
    : rviz_common::Panel(parent), shared_(std::make_shared<Shared>()) {
  applyOnRobotPanelStyle(this);
  auto *layout = new QVBoxLayout(this);
  layout->addWidget(
      createOnRobotPanelHeader(this, "Vacuum control", QString(), 120));
  connection_ = new MessageView(2, this);
  connection_->setPlainText("Waiting for vacuum state");
  connection_->setObjectName("vacuumConnection");
  layout->addWidget(connection_);
  auto *measurements = new QGridLayout;
  for (size_t i = 0; i < 2; ++i) {
    measurements->addWidget(
        new QLabel(i == 0 ? "Channel A" : "Channel B", this), 0, i);
    values_[i] = new QLabel("N/A", this);
    values_[i]->setObjectName(QString("vacuumValue%1").arg(i));
    values_[i]->setMinimumWidth(90);
    values_[i]->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    measurements->addWidget(values_[i], 1, i);
    measurements->setColumnStretch(i, 1);
  }
  measurements->addWidget(new QLabel("Pump", this), 2, 0);
  measurements->addWidget(new QLabel("Temperature", this), 2, 1);
  pump_speed_ = new QLabel("N/A", this);
  pump_speed_->setObjectName("vacuumPumpSpeed");
  pump_speed_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  temperature_ = new QLabel("N/A", this);
  temperature_->setObjectName("vacuumTemperature");
  temperature_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  measurements->addWidget(pump_speed_, 3, 0);
  measurements->addWidget(temperature_, 3, 1);
  layout->addLayout(measurements);
  layout->addWidget(new QLabel("Vacuum target (%)", this));
  target_ = new QSpinBox(this);
  target_->setObjectName("vacuumTarget");
  target_->setRange(5, 80);
  target_->setValue(20);
  target_->setSuffix(" %");
  target_->setToolTip("Vacuum relative to atmospheric pressure. This does not "
                      "confirm a seal or holding force.");
  layout->addWidget(target_);
  auto *commands = new QGridLayout;
  for (uint8_t channel = 0; channel < 3; ++channel) {
    commands->addWidget(new QLabel(channel == 0   ? "A"
                                   : channel == 1 ? "B"
                                                  : "Both",
                                   this),
                        channel, 0);
    const std::array<const char *, 3> names{"Release", "Grip", "Idle"};
    for (uint8_t mode = 0; mode < 3; ++mode) {
      auto *button = new QPushButton(names[mode], this);
      button->setObjectName(
          QString("vacuum%1%2").arg(names[mode]).arg(channel));
      button->setEnabled(false);
      button->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
      button->setToolTip(
          mode == 0   ? "Vent this channel"
          : mode == 1 ? "Start vacuum regulation at the selected target"
                      : "Stop pumping without opening the release valve");
      connect(button, &QPushButton::clicked, this,
              [this, channel, mode] { send(channel, mode); });
      buttons_[channel * 3 + mode] = button;
      commands->addWidget(button, channel, mode == 1 ? 1 : mode == 2 ? 2 : 3);
    }
  }
  layout->addLayout(commands);
  recover_ = new QPushButton("Recover connection", this);
  recover_->setObjectName("vacuumRecover");
  recover_->setEnabled(false);
  recover_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  connect(recover_, &QPushButton::clicked, this, &VacuumControlPanel::recover);
  layout->addWidget(recover_);
  status_ = new MessageView(3, this);
  status_->setPlainText("No command sent");
  status_->setObjectName("vacuumCommandStatus");
  layout->addWidget(status_);
  auto *note = new QLabel("Release both channels when finished. Closing RViz "
                          "does not release vacuum.",
                          this);
  note->setWordWrap(true);
  layout->addWidget(note);
  layout->addStretch();
  timer_ = new QTimer(this);
  timer_->setInterval(50);
  connect(timer_, &QTimer::timeout, this, &VacuumControlPanel::updateView);
  timer_->start();
}
VacuumControlPanel::~VacuumControlPanel() {
  timer_->stop();
  if (request_ && command_)
    command_->remove_pending_request(request_->request_id);
  if (recovery_request_ && recovery_)
    recovery_->remove_pending_request(recovery_request_->request_id);
  subscription_.reset();
}
void VacuumControlPanel::onInitialize() {
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction)
    return;
  node_ = abstraction->get_raw_node();
  const auto shared = shared_;
  subscription_ = node_->create_subscription<State>(
      "vacuum_controller/state", rclcpp::QoS(1).reliable(),
      [shared](State::SharedPtr state) {
        std::lock_guard<std::mutex> lock(shared->mutex);
        shared->state = std::move(state);
        shared->received = Clock::now();
      });
  command_ = node_->create_client<Command>("vacuum_controller/command");
  recovery_ = node_->create_client<Trigger>("vacuum_controller/recover");
}
bool VacuumControlPanel::usable() const {
  std::lock_guard<std::mutex> lock(shared_->mutex);
  const auto &s = shared_->state;
  const double age =
      std::chrono::duration<double>(Clock::now() - shared_->received).count();
  return s && age < .5 && s->connected && s->feedback_valid && !s->faulted &&
         (s->model == "vg10" || s->model == "vgc10") &&
         std::isfinite(s->vacuum_percent[0]) &&
         std::isfinite(s->vacuum_percent[1]);
}
void VacuumControlPanel::send(uint8_t channel, uint8_t mode) {
  if (!command_ || !command_->service_is_ready() || !usable() || request_ ||
      recovery_request_ || pending_sequence_)
    return;
  auto request = std::make_shared<Command::Request>();
  request->channel = channel;
  request->mode = mode;
  request->vacuum_percent =
      mode == Command::Request::GRIP ? target_->value() : 0;
  request->expires_at = node_->now() + rclcpp::Duration::from_seconds(2.);
  try {
    request_ = command_->async_send_request(request);
    requested_at_ = Clock::now();
    status_->setPlainText("Sending vacuum command");
  } catch (const std::exception &) {
    status_->setPlainText(
        "Could not send command. Check the connection before trying again.");
  }
  updateView();
}
void VacuumControlPanel::recover() {
  if (!recovery_ || !recovery_->service_is_ready() || request_ ||
      recovery_request_)
    return;
  try {
    recovery_request_ =
        recovery_->async_send_request(std::make_shared<Trigger::Request>());
    requested_at_ = Clock::now();
    pending_sequence_ = 0;
    status_->setPlainText("Requesting recovery");
  } catch (const std::exception &) {
    status_->setPlainText("Could not request recovery. Check the connection.");
  }
  updateView();
}
void VacuumControlPanel::updateView() {
  const auto now = Clock::now();
  if (request_) {
    if (request_->wait_for(0s) == std::future_status::ready) {
      try {
        const auto response = request_->get();
        status_->setPlainText(QString::fromStdString(response->message));
        pending_sequence_ = response->accepted ? response->sequence : 0;
      } catch (const std::exception &) {
        status_->setPlainText("Command result unavailable. No automatic retry. "
                             "Check vacuum before sending another command.");
      }
      request_.reset();
    } else if (now - requested_at_ > 3s) {
      command_->remove_pending_request(request_->request_id);
      request_.reset();
      status_->setPlainText(
          "Command result timed out. Check vacuum before trying again.");
    }
  }
  if (recovery_request_) {
    if (recovery_request_->wait_for(0s) == std::future_status::ready) {
      try {
        status_->setPlainText(
            QString::fromStdString(recovery_request_->get()->message));
      } catch (const std::exception &) {
        status_->setPlainText("Recovery result unavailable");
      }
      recovery_request_.reset();
    } else if (now - requested_at_ > 3s) {
      recovery_->remove_pending_request(recovery_request_->request_id);
      recovery_request_.reset();
      status_->setPlainText("Recovery result timed out. Check the connection.");
    }
  }
  const bool valid = usable();
  std::lock_guard<std::mutex> lock(shared_->mutex);
  const auto &s = shared_->state;
  const bool recent = s && now - shared_->received < 500ms;
  const QString connectionText =
      !recent ? "Waiting for vacuum state"
      : s->faulted
          ? QString::fromStdString(
                s->fault_message.empty()
                    ? "Connection fault; restore communication and recover"
                    : s->fault_message)
      : valid ? QString::fromStdString(s->model == "vg10" ? "VG10 connected"
                                                          : "VGC10 connected")
              : "Waiting for fresh device feedback";
  // Preserve the scroll position and text selection between identical samples.
  if (connection_->toPlainText() != connectionText)
    connection_->setPlainText(connectionText);
  for (size_t i = 0; i < 2; ++i)
    values_[i]->setText(
        valid ? QString::number(s->vacuum_percent[i], 'f', 1) + " %" : "N/A");
  pump_speed_->setText(valid && std::isfinite(s->pump_speed_rpm)
                           ? QString("%1 rpm").arg(s->pump_speed_rpm, 0, 'f', 0)
                           : "N/A");
  temperature_->setText(valid && std::isfinite(s->temperature_c)
                            ? QString("%1 C").arg(s->temperature_c, 0, 'f', 1)
                            : "N/A");
  if (pending_sequence_) {
    if (recent && s->applied_command_sequence == pending_sequence_) {
      status_->setPlainText("Command acknowledged by device");
      pending_sequence_ = 0;
    } else if (recent && (s->rejected_command_sequence == pending_sequence_ ||
                          s->faulted)) {
      status_->setPlainText(
          "Command failed or was rejected. Check connection state.");
      pending_sequence_ = 0;
    } else if (now - requested_at_ > 5s) {
      status_->setPlainText("Command acknowledgement unavailable. Check vacuum "
                       "before trying again.");
      pending_sequence_ = 0;
    }
  }
  const bool ready = valid && command_ && command_->service_is_ready() &&
                     !request_ && !recovery_request_ && !pending_sequence_;
  for (auto *button : buttons_)
    button->setEnabled(ready);
  recover_->setEnabled(recent && s->faulted && recovery_ &&
                       recovery_->service_is_ready() && !request_ &&
                       !recovery_request_);
}
} // namespace onrobot_gripper_rviz_plugins
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_rviz_plugins::VacuumControlPanel,
                       rviz_common::Panel)
