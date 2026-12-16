#pragma once

#include <atomic>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <QString>
#include <QWidget>

#include <control_msgs/action/parallel_gripper_command.hpp>
#include <control_msgs/msg/float64_values.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <onrobot_gripper_msgs/msg/gripper_state.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <onrobot_gripper_msgs/msg/contact_spans.hpp>

#include <rviz_common/panel.hpp>

#include "onrobot_gripper_rviz_plugins/grip_observation.hpp"
#include "onrobot_gripper_rviz_plugins/panel_settings.hpp"

class QLabel;
class QDoubleSpinBox;
class QPushButton;
class QGroupBox;
class QTimer;

namespace onrobot_gripper_rviz_plugins {

/// @brief Format measured gripper state without presenting invalid force data.
QString formatMeasuredGripperState(double i_positionM, double i_effortN);

/// @brief RViz controls for the standard gripper action.
///
/// Sends control_msgs/action/ParallelGripperCommand goals and reads gripper
/// joint states. It communicates through ROS interfaces and works with real,
/// fake and supported simulation backends.
class GripperControlPanel final : public rviz_common::Panel {
  Q_OBJECT

public:
  /// @cond INTERNAL
  explicit GripperControlPanel(QWidget *i_parent = nullptr);
  ~GripperControlPanel() override;

  void onInitialize() override;
  void load(const rviz_common::Config &i_config) override;
  void save(rviz_common::Config i_config) const override;

private:
  using GripperAction = control_msgs::action::ParallelGripperCommand;
  using GoalHandle = rclcpp_action::ClientGoalHandle<GripperAction>;
  using GetParameters = rcl_interfaces::srv::GetParameters;
  using GetParametersClient = rclcpp::Client<GetParameters>;
  using StopClient = rclcpp::Client<std_srvs::srv::Trigger>;

  struct StopState {
    StopClient::SharedPtr pending_client;
    std::optional<StopClient::FutureAndRequestId> pending;
    std::int64_t started_ns{0};
    QString status;
  };
  static std::shared_ptr<StopState> stopStateFor(
      const rclcpp::Node::SharedPtr &node, const char *service);

  // ROS callbacks run on RViz's executor thread; widgets belong to the Qt GUI
  // thread. Callbacks store the latest sample here for the GUI to read. This
  // also lets a late callback finish without accessing a QWidget during shutdown.
  struct SharedState {
    std::atomic<double> measured_position{0.0};
    std::atomic<double> measured_effort{
        std::numeric_limits<double>::quiet_NaN()};
    std::atomic<bool> has_measurement{false};
    std::atomic<std::int64_t> last_measurement_ns{0};
    std::atomic<bool> standard_action_ready{false};
    std::atomic<double> minimum_aperture_m{0.0};
    std::atomic<double> maximum_aperture_m{0.0};
    std::atomic<bool> has_limits{false};
    std::atomic<bool> safety_status_valid{false};
    std::atomic<bool> safety_1_pushed{false};
    std::atomic<bool> safety_1_triggered{false};
    std::atomic<bool> safety_2_pushed{false};
    std::atomic<bool> safety_2_triggered{false};
    std::atomic<bool> safety_dc_error{false};
    std::atomic<bool> faulted{false};
    std::mutex grip_mutex;
    detail::GripObservation grip;
    std::atomic<bool> speed_control_available{false};
    std::atomic<bool> speed_read_in_flight{false};
    std::atomic<int> speed_model{0};
    std::atomic<std::uint64_t> speed_request_generation{0};
    std::atomic<std::int64_t> speed_last_read_ns{0};
    std::atomic<std::int64_t> speed_read_started_ns{0};
    std::atomic<std::int64_t> speed_confirmed_ns{0};
    // 0 idle, 1 accepted, 2 feedback/moving, 3 succeeded, 4 canceled,
    // 5 aborted, 6 rejected.  ROS callbacks write this; Qt reads it.
    std::atomic<int> action_status{0};
    std::atomic<std::uint64_t> stop_generation{0};
  };

  void sendGoal(double i_positionM);
  void requestStop();
  void pollStop();
  bool stopPending() const;
  bool hasFreshMeasurement() const;
  void updateMeasuredState(double i_positionM, double i_effortN);
  void setCommandWidgetsEnabled(bool i_enabled);
  void setStatus(const QString &i_text);
  void requestSpeedParameters();
  void updateSpeedPanel(bool i_command_ready);

  rclcpp::Node::SharedPtr m_node;
  rclcpp_action::Client<GripperAction>::SharedPtr m_actionClient;
  StopClient::SharedPtr m_stopClient;
  std::shared_ptr<StopState> m_stopState;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr
      m_controllerListClient;
  GetParametersClient::SharedPtr m_speedGetParametersClient;
  rclcpp::Subscription<onrobot_gripper_msgs::msg::ContactSpans>::SharedPtr
      m_contactSpanSubscription;
  rclcpp::Subscription<control_msgs::msg::Float64Values>::SharedPtr
      m_limitSubscription;
  rclcpp::Subscription<onrobot_gripper_msgs::msg::GripperState>::SharedPtr
      m_gripperStateSubscription;
  std::shared_ptr<SharedState> m_sharedState;
  QTimer *m_stateTimer{nullptr};
  double m_jointLowerM{0.0};
  double m_jointUpperM{0.019};
  double m_minimumEffortN{0.0};
  double m_maximumEffortN{95.0};
  double m_defaultEffortN{10.0};
  std::string m_jointName{"grip_stroke"};
  std::string m_gripDirection{"external"};
  std::string m_contactSpansTopic{"gripper_state_broadcaster/contact_spans"};
  // Relative defaults follow the RViz node namespace.  Absolute names remain
  // available through the panel-local settings for shared RViz processes.
  std::string m_actionName{"gripper_controller/gripper_cmd"};
  // Control observes the gripper broadcaster, not the workcell's aggregated
  // visualization topic, which may contain only another robot's joints.
  std::string m_limitsTopic{"parallel_gripper_limit_broadcaster/values"};
  std::string m_gripperStateTopic{"gripper_state_broadcaster/state"};
  std::string m_controllerManagerService{
      "controller_manager/list_controllers"};
  std::vector<QWidget *> m_commandWidgets;
  bool m_commandWidgetsEnabled{false};
  mutable PanelSettings m_panelSettings;
  double m_savedTargetM{std::numeric_limits<double>::quiet_NaN()};
  double m_savedEffortN{std::numeric_limits<double>::quiet_NaN()};

  QDoubleSpinBox *m_targetSpinBox{nullptr};
  QLabel *m_targetCaption{nullptr};
  QLabel *m_positionCaption{nullptr};
  QPushButton *m_openButton{nullptr};
  QPushButton *m_closeButton{nullptr};
  QPushButton *m_stopButton{nullptr};
  QDoubleSpinBox *m_effortSpinBox{nullptr};
  QLabel *m_measuredLabel{nullptr};
  QLabel *m_measuredPositionValue{nullptr};
  QLabel *m_gripDetectedValue{nullptr};
  QLabel *m_measuredEffortCaption{nullptr};
  QLabel *m_measuredEffortValue{nullptr};
  QLabel *m_measuredEffortUnit{nullptr};
  QLabel *m_statusLabel{nullptr};
  QLabel *m_safetyLabel{nullptr};
  QLabel *m_safetyCaption{nullptr};
  QGroupBox *m_speedGroup{nullptr};
  QDoubleSpinBox *m_speedSpinBox{nullptr};
  QLabel *m_speedStatusLabel{nullptr};
  /// @endcond
};

} // namespace onrobot_gripper_rviz_plugins
