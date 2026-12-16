#include "onrobot_gripper_rviz_plugins/vgp20_control_panel.hpp"
#include "onrobot_gripper_rviz_plugins/branded_panel.hpp"
#include <QCheckBox>
#include <QEvent>
#include <QGridLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QTextDocument>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace onrobot_gripper_rviz_plugins {
namespace {
using SteadyClock = std::chrono::steady_clock;
// Map publication time onto the local steady clock once. An unusable stamp
// consumes the whole budget; later wall-clock adjustments cannot renew it.
SteadyClock::time_point publicationTime(const builtin_interfaces::msg::Time &stamp) {
  using namespace std::chrono;
  const auto steady = SteadyClock::now();
  const auto wall = system_clock::now().time_since_epoch();
  const auto sent = seconds(stamp.sec) + nanoseconds(stamp.nanosec);
  if (stamp.sec <= 0 || stamp.nanosec >= 1000000000u || sent > wall ||
      wall - sent >= milliseconds(500))
    return steady - milliseconds(500);
  return steady - duration_cast<SteadyClock::duration>(wall - sent);
}
bool fresh(const onrobot_gripper_msgs::msg::Vgp20State &state,
           std::chrono::steady_clock::time_point received,
           std::chrono::steady_clock::time_point now) {
  const auto &age = state.response_age;
  return age.sec >= 0 && age.nanosec < 1000000000u &&
         age.sec + age.nanosec * 1e-9 +
                 std::chrono::duration<double>(now - received).count() <
             .5;
}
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
    if (event->type() == QEvent::FontChange ||
        event->type() == QEvent::StyleChange)
      updateHeight();
  }

private:
  void updateHeight() {
    setFixedHeight(lines_ * fontMetrics().lineSpacing() + 2);
  }
  int lines_;
};
} // namespace

using namespace std::chrono_literals;
Vgp20ControlPanel::Vgp20ControlPanel(QWidget *parent)
    : rviz_common::Panel(parent), shared_(std::make_shared<Shared>()) {
  applyOnRobotPanelStyle(this);
  auto *layout = new QVBoxLayout(this);
  layout->addWidget(
      createOnRobotPanelHeader(this, "VGP20 control", QString(), 120));
  connection_ = new MessageView(2, this);
  connection_->setPlainText("Waiting for vacuum state");
  connection_->setObjectName("vgp20Connection");
  layout->addWidget(connection_);
  auto *measurements = new QGridLayout;
  for (int column = 0; column < 4; ++column) {
    const std::array<const char *, 4> headings{"Ch.", "Vacuum", "Grip",
                                               "Release"};
    measurements->addWidget(new QLabel(headings[column], this), 0, column);
    measurements->setColumnStretch(column, column == 0 ? 0 : 1);
  }
  for (size_t i = 0; i < 4; ++i) {
    measurements->addWidget(
        new QLabel(QString(QChar(static_cast<char>('A' + i))), this), i + 1, 0);
    values_[i] = new QLabel("N/A", this);
    grip_[i] = new QLabel("N/A", this);
    release_[i] = new QLabel("N/A", this);
    values_[i]->setObjectName(QString("vgp20Value%1").arg(i));
    grip_[i]->setObjectName(QString("vgp20GripStatus%1").arg(i));
    release_[i]->setObjectName(QString("vgp20ReleaseStatus%1").arg(i));
    for (auto *label : {values_[i], grip_[i], release_[i]})
      label->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    measurements->addWidget(values_[i], i + 1, 1);
    measurements->addWidget(grip_[i], i + 1, 2);
    measurements->addWidget(release_[i], i + 1, 3);
  }
  measurements->addWidget(new QLabel("Pump current", this), 5, 0, 1, 2);
  measurements->addWidget(new QLabel("Temperature", this), 5, 2, 1, 2);
  pump_current_ = new QLabel("N/A", this);
  pump_current_->setObjectName("vgp20PumpCurrent");
  pump_current_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  temperature_ = new QLabel("N/A", this);
  temperature_->setObjectName("vgp20Temperature");
  temperature_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  measurements->addWidget(pump_current_, 6, 0, 1, 2);
  measurements->addWidget(temperature_, 6, 2, 1, 2);
  layout->addLayout(measurements);
  layout->addWidget(new QLabel("Vacuum target (%)", this));
  target_ = new QSpinBox(this);
  target_->setObjectName("vgp20Target");
  target_->setRange(5, 60);
  target_->setValue(20);
  target_->setSuffix(" %");
  target_->setToolTip("Vacuum relative to atmospheric pressure. This does not "
                      "confirm holding force.");
  layout->addWidget(target_);
  require_grip_ = new QCheckBox("Require selected channels for grip", this);
  require_grip_->setObjectName("vgp20RequireGrip");
  require_grip_->setChecked(true);
  require_grip_->setToolTip("Set the device's required-channel option. This "
                            "does not prove payload retention.");
  layout->addWidget(require_grip_);
  auto *commands = new QGridLayout;
  for (uint8_t channel = 0; channel < 5; ++channel) {
    commands->addWidget(
        new QLabel(channel == 4
                       ? "All"
                       : QString(QChar(static_cast<char>('A' + channel))),
                   this),
        channel, 0);
    const std::array<const char *, 2> names{"Release", "Grip"};
    for (uint8_t index = 0; index < 2; ++index) {
      const uint8_t mode =
          index == 0 ? Command::Request::RELEASE : Command::Request::GRIP;
      auto *button = new QPushButton(names[index], this);
      button->setObjectName(
          QString("vgp20%1%2").arg(names[index]).arg(channel));
      button->setEnabled(false);
      button->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
      button->setToolTip(index == 0 ? "Vent the selected channels"
                                    : "Grip with the selected vacuum target");
      connect(button, &QPushButton::clicked, this,
              [this, channel, mode] { send(channel, mode); });
      buttons_[channel * 2 + index] = button;
      commands->addWidget(button, channel, index == 1 ? 1 : 2);
    }
  }
  layout->addLayout(commands);
  recover_ = new QPushButton("Recover connection", this);
  recover_->setObjectName("vgp20Recover");
  recover_->setEnabled(false);
  recover_->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
  connect(recover_, &QPushButton::clicked, this, &Vgp20ControlPanel::recover);
  layout->addWidget(recover_);
  status_ = new MessageView(3, this);
  status_->setPlainText("No command sent");
  status_->setObjectName("vgp20CommandStatus");
  layout->addWidget(status_);
  auto *note = new QLabel("Support the workpiece, then release all four "
                          "channels when finished. Closing RViz "
                          "does not release vacuum.",
                          this);
  note->setWordWrap(true);
  layout->addWidget(note);
  layout->addStretch();
  timer_ = new QTimer(this);
  timer_->setInterval(50);
  connect(timer_, &QTimer::timeout, this, &Vgp20ControlPanel::updateView);
  timer_->start();
}
Vgp20ControlPanel::~Vgp20ControlPanel() {
  timer_->stop();
  if (request_ && command_)
    command_->remove_pending_request(request_->request_id);
  if (recovery_request_ && recovery_)
    recovery_->remove_pending_request(recovery_request_->request_id);
  subscription_.reset();
}
void Vgp20ControlPanel::onInitialize() {
  auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!abstraction)
    return;
  node_ = abstraction->get_raw_node();
  const auto shared = shared_;
  subscription_ = node_->create_subscription<State>(
      "vgp20_controller/state", rclcpp::QoS(1).reliable(),
      [shared](State::SharedPtr state) {
        const auto published = publicationTime(state->header.stamp);
        std::lock_guard<std::mutex> lock(shared->mutex);
        // An unavailable sample can clear the reported sequences while Qt is
        // stalled. Keep the command evidence apart from the latest telemetry.
        const auto remember = [&](uint64_t &saved, uint64_t received) {
          if (shared->reply_sequence == 0)
            saved = std::max(saved, received);  // The service reply may still be queued.
          else if (received == shared->reply_sequence)
            saved = received;
        };
        remember(shared->applied_sequence, state->applied_command_sequence);
        remember(shared->rejected_sequence, state->rejected_command_sequence);
        shared->state = std::move(state);
        shared->published = published;
      });
  command_ = node_->create_client<Command>("vgp20_controller/command");
  recovery_ = node_->create_client<Trigger>("vgp20_controller/recover");
}
bool Vgp20ControlPanel::usable(bool for_grip) const {
  std::lock_guard<std::mutex> lock(shared_->mutex);
  const auto &s = shared_->state;
  return s && fresh(*s, shared_->published, Clock::now()) && s->connected &&
         s->feedback_valid && !s->faulted && (!for_grip || !s->busy) &&
         std::isfinite(s->vacuum_percent[0]) &&
         std::isfinite(s->vacuum_percent[1]) &&
         std::isfinite(s->vacuum_percent[2]) &&
         std::isfinite(s->vacuum_percent[3]);
}
void Vgp20ControlPanel::send(uint8_t channel, uint8_t mode) {
  if (!command_ || !command_->service_is_ready() ||
      !usable(mode == Command::Request::GRIP) || request_ ||
      recovery_request_ || pending_sequence_)
    return;
  auto request = std::make_shared<Command::Request>();
  request->channel = channel;
  request->mode = mode;
  request->vacuum_percent =
      mode == Command::Request::GRIP ? target_->value() : 0;
  request->require_grip =
      mode == Command::Request::GRIP && require_grip_->isChecked();
  request->expires_at = node_->now() + rclcpp::Duration::from_seconds(2.);
  try {
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->reply_sequence = shared_->applied_sequence = shared_->rejected_sequence = 0;
    }
    request_ = command_->async_send_request(request);
    requested_at_ = Clock::now();
    status_->setPlainText("Sending vacuum command");
  } catch (const std::exception &) {
    status_->setPlainText(
        "Could not send command. Check the connection before trying again.");
  }
  updateView();
}
void Vgp20ControlPanel::recover() {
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
void Vgp20ControlPanel::updateView() {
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
  std::lock_guard<std::mutex> lock(shared_->mutex);
  const auto &s = shared_->state;
  const auto view_time = Clock::now();
  const bool recent = s && view_time - shared_->published < 500ms;
  const bool readable =
      recent && s->feedback_valid && fresh(*s, shared_->published, view_time);
  const bool valid =
      readable && s->connected && !s->faulted &&
      std::all_of(s->vacuum_percent.begin(), s->vacuum_percent.end(),
                  [](double value) { return std::isfinite(value); });
  const QString connectionText =
      s && s->faulted
          ? QString::fromStdString(
                s->fault_message.empty()
                    ? "Connection fault; restore communication and recover"
                    : s->fault_message)
      : !recent ? "Waiting for vacuum state"
      : valid ? (s->busy ? "VGP20 busy" : "VGP20 connected")
              : "Waiting for fresh device feedback";
  // Preserve the scroll position and text selection between identical samples.
  if (connection_->toPlainText() != connectionText)
    connection_->setPlainText(connectionText);
  const std::array<const char *, 4> grip_names{"No", "Detected", "Timed out",
                                               "Lost"};
  const std::array<const char *, 4> release_names{"No", "Complete", "Failed",
                                                  "Unknown"};
  for (size_t i = 0; i < 4; ++i) {
    values_[i]->setText(readable && std::isfinite(s->vacuum_percent[i])
                            ? QString::number(s->vacuum_percent[i], 'f', 1) +
                                  " %"
                            : "N/A");
    grip_[i]->setText(readable && s->grip_status[i] < 4
                          ? grip_names[s->grip_status[i]]
                          : "N/A");
    release_[i]->setText(readable && s->release_status[i] < 4
                             ? release_names[s->release_status[i]]
                             : "N/A");
  }
  pump_current_->setText(readable && std::isfinite(s->pump_current_a)
                             ? QString("%1 A").arg(s->pump_current_a, 0, 'f', 2)
                             : "N/A");
  temperature_->setText(readable && std::isfinite(s->temperature_c)
                            ? QString("%1 C").arg(s->temperature_c, 0, 'f', 1)
                            : "N/A");
  if (pending_sequence_) {
    shared_->reply_sequence = pending_sequence_;
    if (shared_->applied_sequence == pending_sequence_) {
      status_->setPlainText("Command acknowledged by device");
      pending_sequence_ = 0;
    } else if (shared_->rejected_sequence == pending_sequence_) {
      status_->setPlainText(
          "Command rejected before sending. Check connection state.");
      pending_sequence_ = 0;
    } else if (recent && s->faulted) {
      status_->setPlainText(
          "Command outcome unknown. No automatic retry. Check vacuum, restore "
          "communication and recover.");
      pending_sequence_ = 0;
    } else if (now - requested_at_ > 5s) {
      status_->setPlainText("Command acknowledgement unavailable. Check vacuum "
                            "before trying again.");
      pending_sequence_ = 0;
    }
  }
  const bool ready = valid && command_ && command_->service_is_ready() &&
                     !request_ && !recovery_request_ && !pending_sequence_;
  for (size_t i = 0; i < buttons_.size(); ++i)
    buttons_[i]->setEnabled(ready && (i % 2 == 0 || !s->busy));
  recover_->setEnabled(recent && s->faulted && recovery_ &&
                       recovery_->service_is_ready() && !request_ &&
                       !recovery_request_);
}
} // namespace onrobot_gripper_rviz_plugins
PLUGINLIB_EXPORT_CLASS(onrobot_gripper_rviz_plugins::Vgp20ControlPanel,
                       rviz_common::Panel)
