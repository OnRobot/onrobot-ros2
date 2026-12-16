#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <onrobot_gripper_msgs/msg/rg2_ft_imu_state.hpp>
#include <onrobot_gripper_msgs/msg/rg2_ft_state.hpp>
#include <onrobot_gripper_msgs/msg/rg2_ft_sensor_settings.hpp>
#include <onrobot_gripper_msgs/srv/set_rg2_ft_proximity_offsets.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <std_srvs/srv/trigger.hpp>
#include "onrobot_gripper_rviz_plugins/panel_settings.hpp"

class QLabel;
class QDoubleSpinBox;
class QPushButton;
class QTimer;

namespace onrobot_gripper_rviz_plugins {

/// RG2-FT sensor readings, fingertip settings and the RViz tilt reference.
class Rg2FtSensorPanel final : public rviz_common::Panel {
  Q_OBJECT
public:
  /// @cond INTERNAL
  explicit Rg2FtSensorPanel(QWidget *parent = nullptr);
  ~Rg2FtSensorPanel() override;
  void onInitialize() override;
  void load(const rviz_common::Config &config) override;
  void save(rviz_common::Config config) const override;
private:
  using State = onrobot_gripper_msgs::msg::Rg2FtState;
  using Settings = onrobot_gripper_msgs::msg::Rg2FtSensorSettings;
  using Offsets = onrobot_gripper_msgs::srv::SetRg2FtProximityOffsets;
  using Imu = onrobot_gripper_msgs::msg::Rg2FtImuState;
  using Trigger = std_srvs::srv::Trigger;
  using Clock = std::chrono::steady_clock;
  struct TriggerCall {
    rclcpp::Client<Trigger>::SharedPtr client;
    std::optional<rclcpp::Client<Trigger>::FutureAndRequestId> request;
    Clock::time_point sent{};
    void clear();
  };
  struct Shared {
    std::mutex mutex;
    State::SharedPtr state;
    Settings::SharedPtr settings;
    Clock::time_point received{}, settings_received{};
    std::array<Clock::time_point, 4> progressed{};
    std::array<uint64_t, 4> counts{};
    std::optional<int64_t> imu_stamp;
    int64_t imu_clock{};
    Clock::time_point imu_deadline{};
  };
  void bindRos();
  void updateView();
  void saveOffsets();
  void sendTrigger(bool tilt);
  void clearRequest();
  void placeInRightDock();
  rclcpp::Node::SharedPtr m_node;
  std::shared_ptr<Shared> m_shared;
  rclcpp::Subscription<State>::SharedPtr m_stateSubscription;
  rclcpp::Subscription<Settings>::SharedPtr m_settingsSubscription;
  rclcpp::Subscription<Imu>::SharedPtr m_imuSubscription;
  TriggerCall m_zero, m_tilt;
  rclcpp::Client<Offsets>::SharedPtr m_client;
  std::optional<rclcpp::Client<Offsets>::FutureAndRequestId> m_request;
  Clock::time_point m_requestedAt{};
  QTimer *m_timer;
  std::array<std::array<QLabel *, 7>, 2> m_values{};
  std::array<QDoubleSpinBox *, 2> m_offsets{};
  QPushButton *m_save;
  QPushButton *m_zeroButton, *m_tiltButton;
  QLabel *m_tiltStatus;
  QLabel *m_readback;
  QLabel *m_status;
  QLabel *m_health;
  bool m_allowWrites{false}, m_initialized{false}, m_edited{false}, m_canSave{false};
  std::string m_capture;
  std::string m_stateTopic{"rg2ft/state"};
  std::string m_settingsTopic{"rg2ft/sensor_settings"};
  std::string m_service{"rg2ft/set_proximity_offsets"};
  std::string m_zeroService{"rg2ft/zero_force_torque"}, m_tiltService{"imu_gripper_pose/reset_reference"};
  std::string m_imuTopic{"rg2ft/imu_state"};
  mutable PanelSettings m_panelSettings;
  /// @endcond
};
}
