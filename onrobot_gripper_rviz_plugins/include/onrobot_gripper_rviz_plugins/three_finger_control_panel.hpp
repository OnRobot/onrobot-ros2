#pragma once
#include "onrobot_gripper_rviz_plugins/panel_settings.hpp"
#include <chrono>
#include <memory>
#include <mutex>
#include <onrobot_gripper_msgs/action/three_finger_command.hpp>
#include <onrobot_gripper_msgs/msg/gripper_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <vector>
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QTimer;
class QWidget;
namespace onrobot_gripper_rviz_plugins {
/// Conventional external/internal 3FG diameter commands with force in percent.
class ThreeFingerControlPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  /// @cond INTERNAL
  explicit ThreeFingerControlPanel(QWidget *parent = nullptr);
  ~ThreeFingerControlPanel() override;
  void onInitialize() override;
  void load(const rviz_common::Config &) override;
  void save(rviz_common::Config) const override;

private:
  using Action = onrobot_gripper_msgs::action::ThreeFingerCommand;
  using State = onrobot_gripper_msgs::msg::ThreeFingerState;
  using Clock = std::chrono::steady_clock;
  struct SharedState {
    std::mutex mutex;
    State state;
    std::string publisher, result;
    uint64_t sequence{0}, command_generation{0};
    Clock::time_point received{}, measured{}, result_time{};
    bool has_state{false}, pending{false}, measurement_healthy{false};
    double angle{0};
    Clock::time_point angle_time{};
  };
  void publishDiameter(double diameter, bool grip = false);
  void updateLiveState();
  void readSettings();
  rclcpp::Node::SharedPtr node_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;
  rclcpp::Subscription<State>::SharedPtr state_subscription_;
  rclcpp::Subscription<onrobot_gripper_msgs::msg::GripperState>::SharedPtr
      gripper_state_subscription_;
  std::shared_ptr<SharedState> shared_state_;
  QTimer *state_timer_{nullptr};
  double minimum_diameter_m_{0}, maximum_diameter_m_{0},
      configured_force_percent_{20};
  bool command_ready_{false};
  std::string command_topic_{"diameter_controller/commands"},
      task_resource_{"grip_diameter"};
  std::string limits_topic_{"three_finger_limit_broadcaster/values"};
  std::string gripper_state_topic_{"gripper_state_broadcaster/state"},
      direction_{"external"};
  mutable PanelSettings panel_settings_;
  QComboBox *direction_box_{nullptr};
  QDoubleSpinBox *target_spin_box_{nullptr}, *force_spin_box_{nullptr};
  QPushButton *stop_button_{nullptr}, *grip_button_{nullptr};
  QLabel *measured_label_{nullptr}, *force_label_{nullptr},
      *status_label_{nullptr};
  std::vector<QWidget *> command_widgets_;
  /// @endcond
};
} // namespace onrobot_gripper_rviz_plugins
