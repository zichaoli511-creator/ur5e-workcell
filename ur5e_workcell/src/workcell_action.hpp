#pragma once

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include <ur5e_workcell/action/run_workcell.hpp>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace ur5e_workcell
{
class WorkcellAction
{
public:
    explicit WorkcellAction(const rclcpp::Node::SharedPtr& node);
    void serve(const std::function<void()>& run_cycle);
    void begin_stage(const std::string& stage);
    void execute(moveit::planning_interface::MoveGroupInterface& arm,
                 const moveit::planning_interface::MoveGroupInterface::Plan& plan);

private:
    using RunWorkcell = action::RunWorkcell;
    using WorkcellGoal = rclcpp_action::ServerGoalHandle<RunWorkcell>;
    using FollowTrajectory = control_msgs::action::FollowJointTrajectory;
    using ControllerGoal = rclcpp_action::ClientGoalHandle<FollowTrajectory>;

    void check_cancel() const;
    void publish_phase(const std::string& phase) const;

    rclcpp::Logger logger_;
    rclcpp_action::Client<FollowTrajectory>::SharedPtr controller_;
    rclcpp_action::Server<RunWorkcell>::SharedPtr server_;
    std::mutex mutex_;
    std::condition_variable goal_available_;
    std::optional<rclcpp_action::GoalUUID> reserved_goal_;
    std::shared_ptr<WorkcellGoal> queued_goal_;
    std::shared_ptr<WorkcellGoal> current_goal_;
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> controller_unconfirmed_{false};
    std::string stage_;
};
}  // namespace ur5e_workcell
