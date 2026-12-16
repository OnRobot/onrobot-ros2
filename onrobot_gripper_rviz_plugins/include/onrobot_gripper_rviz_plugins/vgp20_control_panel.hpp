#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <onrobot_gripper_msgs/msg/vgp20_state.hpp>
#include <onrobot_gripper_msgs/srv/vgp20_command.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>

class QLabel;
class QPlainTextEdit;
class QSpinBox;
class QPushButton;
class QTimer;
class QCheckBox;

namespace onrobot_gripper_rviz_plugins {
/// Four-channel VGP20 commands and received measurements.
class Vgp20ControlPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  /// @cond INTERNAL
  explicit Vgp20ControlPanel(QWidget *parent = nullptr);
  ~Vgp20ControlPanel() override;
  void onInitialize() override;

private:
  friend struct Vgp20ControlPanelTestAccess;
  using State = onrobot_gripper_msgs::msg::Vgp20State;
  using Command = onrobot_gripper_msgs::srv::Vgp20Command;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;
  struct Shared {
    std::mutex mutex;
    State::SharedPtr state;
    Clock::time_point published{};
    uint64_t reply_sequence{}, applied_sequence{}, rejected_sequence{};
  };
  void updateView();
  void send(uint8_t channel, uint8_t mode);
  void recover();
  bool usable(bool for_grip = false) const;
  std::shared_ptr<Shared> shared_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<State>::SharedPtr subscription_;
  rclcpp::Client<Command>::SharedPtr command_;
  rclcpp::Client<Trigger>::SharedPtr recovery_;
  std::optional<rclcpp::Client<Command>::FutureAndRequestId> request_;
  std::optional<rclcpp::Client<Trigger>::FutureAndRequestId> recovery_request_;
  Clock::time_point requested_at_{};
  uint64_t pending_sequence_{0};
  QTimer *timer_;
  QSpinBox *target_;
  std::array<QLabel *, 4> values_{}, grip_{}, release_{};
  std::array<QPushButton *, 10> buttons_{};
  QCheckBox *require_grip_;
  QPushButton *recover_;
  QLabel *pump_current_, *temperature_;
  QPlainTextEdit *connection_, *status_;
  /// @endcond
};
} // namespace onrobot_gripper_rviz_plugins
