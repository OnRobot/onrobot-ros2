// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <onrobot_tool_api/parallel_gripper_session.hpp>
#include <onrobot_gripper_msgs/msg/rg2_ft_imu_state.hpp>

namespace onrobot_gripper_hardware {
class Rg2FtImuFeedback {
public:
  using Clock = std::chrono::steady_clock;
  onrobot_gripper_msgs::msg::Rg2FtImuState observe(
      const onrobot::ParallelGripperState &motion, const onrobot::Rg2FtFeedback &ft,
      Clock::time_point now, std::chrono::milliseconds timeout) {
    onrobot_gripper_msgs::msg::Rg2FtImuState out;
    const bool active = motion.session_state == onrobot::SessionState::Active;
    const double norm = std::sqrt(ft.orientation_wxyz[0]*ft.orientation_wxyz[0] +
        ft.orientation_wxyz[1]*ft.orientation_wxyz[1] + ft.orientation_wxyz[2]*ft.orientation_wxyz[2] +
        ft.orientation_wxyz[3]*ft.orientation_wxyz[3]);
    out.available = active && motion.sample_sequence != 0 && ft.imu_available &&
        std::isfinite(norm) && norm > 0.9 && norm < 1.1 &&
        std::all_of(ft.acceleration_m_s2.begin(), ft.acceleration_m_s2.end(),
                    [](double v) {return std::isfinite(v);});
    out.tilt_wxyz = ft.orientation_wxyz;
    out.acceleration_m_s2 = ft.acceleration_m_s2;
    out.response_age_s = ft.sensors.received_at != Clock::time_point{} ?
        std::chrono::duration<double>(now-ft.sensors.received_at).count() :
        std::numeric_limits<double>::quiet_NaN();
    const auto limit = std::chrono::duration<double>(timeout).count();
    out.usable = out.available && out.response_age_s >= 0 && out.response_age_s < limit;
    return out;
  }
};
}  // namespace onrobot_gripper_hardware
