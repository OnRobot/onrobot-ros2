#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <rclcpp/node_interfaces/node_waitables_interface.hpp>
#include <rclcpp_action/server.hpp>

namespace onrobot_gripper_controllers {
namespace detail {

// Jazzy sends an accepted response before trying to register the goal with rcl.
// Accepting an ID that rcl still retains then throws out of the executor. The
// C++ server has no public retained-ID query. Its protected dispatch hooks do
// expose the shared rcl goal handle, whose ownership includes result retention.
// Observe that lifetime without keeping goals alive or duplicating ROS timeouts.
template <typename Action>
class RetainedGoalActionServer : public rclcpp_action::Server<Action> {
  using Base = rclcpp_action::Server<Action>;

public:
  using Base::Base;

  void execute(const std::shared_ptr<void> &data) override {
    // Cover the entire response -> rcl registration -> accepted callback gap,
    // including when used with a multithreaded executor and a reentrant group.
    std::lock_guard<std::mutex> lock(dispatch_mutex_);
    Base::execute(data);
  }

protected:
  std::pair<rclcpp_action::GoalResponse, std::shared_ptr<void>>
  call_handle_goal_callback(rclcpp_action::GoalUUID &id,
                            std::shared_ptr<void> request) override {
    for (auto it = retained_.begin(); it != retained_.end();) {
      if (it->second.expired())
        it = retained_.erase(it);
      else
        ++it;
    }
    if (retained_.find(id) != retained_.end()) {
      auto response =
          std::make_shared<typename Action::Impl::SendGoalService::Response>();
      response->accepted = false;
      return {rclcpp_action::GoalResponse::REJECT, response};
    }
    return Base::call_handle_goal_callback(id, std::move(request));
  }

  void call_goal_accepted_callback(
      std::shared_ptr<rcl_action_goal_handle_t> handle,
      rclcpp_action::GoalUUID id, std::shared_ptr<void> request) override {
    retained_.emplace(id, handle);
    Base::call_goal_accepted_callback(std::move(handle), id, std::move(request));
  }

private:
  std::mutex dispatch_mutex_;
  // Only weak ownership: prune on each admission, release everything with the
  // server. A controller holding its last terminal handle may extend rejection
  // beyond result expiry, until that handle is also released.
  std::map<rclcpp_action::GoalUUID, std::weak_ptr<rcl_action_goal_handle_t>> retained_;
};

template <typename Action, typename Node>
typename rclcpp_action::Server<Action>::SharedPtr
create_retained_goal_action_server(
    const Node &node, const std::string &name,
    typename rclcpp_action::Server<Action>::GoalCallback goal,
    typename rclcpp_action::Server<Action>::CancelCallback cancel,
    typename rclcpp_action::Server<Action>::AcceptedCallback accepted,
    const rcl_action_server_options_t &options = rcl_action_server_get_default_options(),
    rclcpp::CallbackGroup::SharedPtr group = nullptr) {
  using Server = RetainedGoalActionServer<Action>;
  std::weak_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> waitables =
      node->get_node_waitables_interface();
  std::weak_ptr<rclcpp::CallbackGroup> weak_group = group;
  const bool default_group = !group;
  auto deleter = [waitables, weak_group, default_group](Server *server) {
    if (auto owner = waitables.lock()) {
      auto callback_group = weak_group.lock();
      if (default_group || callback_group) {
        // remove_waitable needs a shared pointer but does not take ownership.
        std::shared_ptr<Server> borrowed(server, [](Server *) {});
        owner->remove_waitable(borrowed, callback_group);
      }
    }
    delete server;
  };
  std::shared_ptr<Server> server(
      new Server(node->get_node_base_interface(), node->get_node_clock_interface(),
                 node->get_node_logging_interface(), name, options,
                 std::move(goal), std::move(cancel), std::move(accepted)),
      deleter);
  node->get_node_waitables_interface()->add_waitable(server, group);
  return server;
}

} // namespace detail
} // namespace onrobot_gripper_controllers
