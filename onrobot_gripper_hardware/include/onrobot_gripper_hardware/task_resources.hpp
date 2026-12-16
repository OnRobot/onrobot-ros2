#pragma once

#include <algorithm>
#include <stdexcept>
#include <string>

#include <hardware_interface/hardware_info.hpp>

namespace onrobot_gripper_hardware {

/// Task opening GPIO and its corresponding physical finger joint.
struct TaskResources {
  const hardware_interface::ComponentInfo &task;
  const hardware_interface::ComponentInfo *physical;
};

/// Resolve the task GPIO and physical joint with the same instance prefix.
/// Throws std::invalid_argument for missing, ambiguous or conflicting resources.
/// Real adapters may opt out of exporting physical-joint state.
inline TaskResources taskResources(const hardware_interface::HardwareInfo &info,
                                   const std::string &task_suffix,
                                   const std::string &physical_suffix,
                                   bool require_physical = true,
                                   bool allow_custom_task_name = false) {
  const hardware_interface::ComponentInfo *task = nullptr;
  for (const auto &gpio : info.gpios) {
    if (gpio.name.size() >= task_suffix.size() &&
        gpio.name.compare(gpio.name.size() - task_suffix.size(),
                          task_suffix.size(), task_suffix) == 0) {
      if (task) throw std::invalid_argument("Duplicate task GPIO resource");
      task = &gpio;
    }
  }
  // The real 2FG adapter also supports older custom descriptions with an
  // arbitrary task name and an optional, unprefixed finger_stroke joint.
  const bool custom_name = !task && allow_custom_task_name && info.gpios.size() == 1 &&
      info.gpios.front().name != physical_suffix;
  if (custom_name) task = &info.gpios.front();
  if (!task) throw std::invalid_argument("Missing task GPIO: " + task_suffix);
  const auto physical_name = custom_name ? physical_suffix :
      task->name.substr(0, task->name.size() - task_suffix.size()) + physical_suffix;
  auto physical = std::find_if(info.joints.begin(), info.joints.end(),
      [&](const auto &joint) { return joint.name == physical_name; });
  if (physical == info.joints.end() && allow_custom_task_name) {
    physical = std::find_if(info.joints.begin(), info.joints.end(),
        [&](const auto &joint) { return joint.name == physical_suffix; });
  }
  if (info.gpios.size() != 1 || info.joints.size() > 1 ||
      (physical == info.joints.end() && (require_physical || !info.joints.empty())))
    throw std::invalid_argument("Expected one task GPIO and physical joint " + physical_name);
  const auto contains = [](const auto &interfaces, const char *name) {
    return std::any_of(interfaces.begin(), interfaces.end(),
        [&](const auto &interface) { return interface.name == name; });
  };
  if (!contains(task->command_interfaces, "position") ||
      !contains(task->state_interfaces, "position") ||
      (physical != info.joints.end() &&
       (!contains(physical->state_interfaces, "position") ||
        !physical->command_interfaces.empty())))
    throw std::invalid_argument(
        "Task GPIO requires position command/state; physical joint must be state-only");
  return {*task, physical == info.joints.end() ? nullptr : &*physical};
}

} // namespace onrobot_gripper_hardware
