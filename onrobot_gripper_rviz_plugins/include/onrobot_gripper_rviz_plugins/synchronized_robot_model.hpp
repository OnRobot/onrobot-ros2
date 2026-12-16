// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <rviz_default_plugins/displays/robot_model/robot_model_display.hpp>

namespace onrobot_gripper_rviz_plugins {

/// Draw every link at the latest time for which the whole model has transforms.
/// Uses the existing TF data without changing its timestamps or publishers.
class SynchronizedRobotModel : public rviz_default_plugins::displays::RobotModelDisplay {
public:
  void onInitialize() override;
};

}  // namespace onrobot_gripper_rviz_plugins
