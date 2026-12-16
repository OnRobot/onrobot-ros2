// SPDX-License-Identifier: BSD-3-Clause
#include "onrobot_gripper_rviz_plugins/synchronized_robot_model.hpp"
#include "robot_transform_snapshot.hpp"

#include <functional>
#include <utility>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/frame_manager_iface.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_default_plugins/robot/link_updater.hpp>
#include <rviz_default_plugins/robot/robot.hpp>

namespace onrobot_gripper_rviz_plugins {
namespace {
using Status = rviz_common::properties::StatusProperty;
using Robot = rviz_default_plugins::robot::Robot;
using LinkUpdater = rviz_default_plugins::robot::LinkUpdater;

class SnapshotUpdater : public LinkUpdater {
public:
  explicit SnapshotUpdater(const RobotTransformSnapshot &snapshot) : m_snapshot(snapshot) {}

  bool getLinkTransforms(const std::string &name, Ogre::Vector3 &position,
                        Ogre::Quaternion &orientation, Ogre::Vector3 &collision_position,
                        Ogre::Quaternion &collision_orientation) const override {
    const auto found = m_snapshot.links.find(name);
    if (found == m_snapshot.links.end()) return false;
    const auto &tf = found->second;
    position = collision_position = Ogre::Vector3(tf.translation.x, tf.translation.y, tf.translation.z);
    orientation = collision_orientation = Ogre::Quaternion(
        tf.rotation.w, tf.rotation.x, tf.rotation.y, tf.rotation.z);
    return true;
  }

private:
  const RobotTransformSnapshot &m_snapshot;
};

// Keep RViz's URDF loader, properties and drawing code. Only the virtual link
// update changes, including updates requested during description/prefix changes.
class SynchronizedRobot : public Robot {
public:
  using StatusCallback = std::function<void(Status::Level, const std::string &)>;
  SynchronizedRobot(Ogre::SceneNode *root, rviz_common::DisplayContext *context,
                    const std::string &name, rviz_common::properties::Property *parent,
                    std::function<std::string()> prefix, StatusCallback status)
      : Robot(root, context, name, parent), m_context(context),
        m_prefix(std::move(prefix)), m_status(std::move(status)) {}

  void clear() override {
    m_have_pose = false;
    Robot::setVisible(false);
    Robot::clear();
  }

  void setVisible(bool visible) override {
    m_visible = visible;
    Robot::setVisible(visible && m_have_pose);
  }

  void update(const LinkUpdater &) override {
    if (getLinks().empty()) return;
    auto *manager = m_context->getFrameManager();
    const auto fixed = manager->getFixedFrame();
    const auto prefix = m_prefix();
    if (fixed != m_fixed || prefix != m_last_prefix) {
      m_have_pose = false;
      m_fixed = fixed;
      m_last_prefix = prefix;
      Robot::setVisible(false);
    }
    std::vector<std::string> names;
    for (const auto &link : getLinks()) names.push_back(link.first);
    try {
      const auto transformer = manager->getTransformer();
      if (!transformer) throw tf2::LookupException("No TF transformer is available");
      const auto requested = manager->getSyncMode() == rviz_common::FrameManagerIface::SyncOff
          ? tf2::TimePointZero : tf2::TimePoint(tf2::Duration(manager->getTime().nanoseconds()));
      const auto snapshot = lookupRobotSnapshot(*transformer, fixed, names, prefix, requested);
      Robot::update(SnapshotUpdater(snapshot));
      m_have_pose = true;
      Robot::setVisible(m_visible);
      const auto now = m_context->getClock()->now().nanoseconds();
      const auto age = now - snapshot.time.time_since_epoch().count();
      if (snapshot.time != tf2::TimePointZero && age > 500000000) {
        m_status(Status::Warn, "Transforms are older than 0.5 s; showing the last complete pose");
      } else {
        m_status(Status::Ok, "All links shown at one time");
      }
    } catch (const tf2::TransformException &error) {
      m_status(Status::Warn, std::string("Waiting for matching transforms: ") + error.what());
    }
  }

private:
  rviz_common::DisplayContext *m_context;
  std::function<std::string()> m_prefix;
  StatusCallback m_status;
  bool m_have_pose{false};
  bool m_visible{false};
  std::string m_fixed, m_last_prefix;
};
}  // namespace

void SynchronizedRobotModel::onInitialize() {
  RobotModelDisplay::onInitialize();
  auto *literal_prefix = new rviz_common::properties::StringProperty(
      "Literal Frame Prefix", "",
      "Add this prefix directly to every link name. Leave empty to use TF Prefix.", this);
  connect(literal_prefix, &rviz_common::properties::Property::changed, this,
          [this]() { has_new_transforms_ = true; });
  robot_.reset();
  robot_ = std::make_unique<SynchronizedRobot>(
      scene_node_, context_, "Robot: " + getNameStd(), this,
      [this, literal_prefix]() {
        const auto literal = literal_prefix->getStdString();
        if (!literal.empty()) return literal;
        const auto prefix = tf_prefix_property_->getStdString();
        return prefix.empty() ? prefix : prefix + "/";
      },
      [this](Status::Level level, const std::string &message) {
        setStatus(level, "Transforms", QString::fromStdString(message));
      });
  robot_->setVisualVisible(visual_enabled_property_->getValue().toBool());
  robot_->setCollisionVisible(collision_enabled_property_->getValue().toBool());
  robot_->setMassVisible(mass_enabled_property_->getValue().toBool());
  robot_->setInertiaVisible(inertia_enabled_property_->getValue().toBool());
  robot_->setAlpha(alpha_property_->getFloat());
}

}  // namespace onrobot_gripper_rviz_plugins

PLUGINLIB_EXPORT_CLASS(onrobot_gripper_rviz_plugins::SynchronizedRobotModel, rviz_common::Display)
