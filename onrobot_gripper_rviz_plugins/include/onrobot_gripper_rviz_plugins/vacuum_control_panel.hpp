#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <onrobot_gripper_msgs/msg/vacuum_state.hpp>
#include <onrobot_gripper_msgs/srv/vacuum_command.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>

class QLabel;
class QPlainTextEdit;
class QSpinBox;
class QPushButton;
class QTimer;

namespace onrobot_gripper_rviz_plugins {
/// Explicit A/B vacuum commands and measured values for VG10 and VGC10.
class VacuumControlPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  /// @cond INTERNAL
  explicit VacuumControlPanel(QWidget *parent = nullptr);
  ~VacuumControlPanel() override;
  void onInitialize() override;

private:
  friend struct VacuumControlPanelTestAccess;
  using State = onrobot_gripper_msgs::msg::VacuumState;
  using Command = onrobot_gripper_msgs::srv::VacuumCommand;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;
  struct Shared {
    std::mutex mutex;
    State::SharedPtr state;
    Clock::time_point received{};
  };
  void updateView();
  void send(uint8_t channel, uint8_t mode);
  void recover();
  bool usable() const;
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
  std::array<QLabel *, 2> values_{};
  std::array<QPushButton *, 9> buttons_{};
  QPushButton *recover_;
  QLabel *pump_speed_, *temperature_;
  QPlainTextEdit *connection_, *status_;
  /// @endcond
};
} // namespace onrobot_gripper_rviz_plugins
