#include "workcell_action.hpp"

#include <chrono>
#include <cmath>
#include <future>
#include <stdexcept>
#include <thread>
#include <utility>

namespace ur5e_workcell
{
namespace
{
using namespace std::chrono_literals;

struct CycleCanceled {};
}  // namespace

WorkcellAction::WorkcellAction(const rclcpp::Node::SharedPtr& node)
    : logger_(node->get_logger()),
      controller_(rclcpp_action::create_client<FollowTrajectory>(
          node, "/joint_trajectory_controller/follow_joint_trajectory"))
{
    if (!controller_->wait_for_action_server(5s))
    {
        throw std::runtime_error("FollowJointTrajectory action is unavailable");
    }

    server_ = rclcpp_action::create_server<RunWorkcell>(
        node, "run_workcell",
        [this](const rclcpp_action::GoalUUID& id, const std::shared_ptr<const RunWorkcell::Goal>&) {
            std::lock_guard lock(mutex_);
            if (reserved_goal_ || controller_unconfirmed_)
            {
                return rclcpp_action::GoalResponse::REJECT;
            }
            reserved_goal_ = id;
            cancel_requested_ = false;
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](const std::shared_ptr<WorkcellGoal> goal) {
            std::lock_guard lock(mutex_);
            if (!reserved_goal_ || *reserved_goal_ != goal->get_goal_id())
            {
                return rclcpp_action::CancelResponse::REJECT;
            }
            cancel_requested_ = true;
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<WorkcellGoal> goal) {
            {
                std::lock_guard lock(mutex_);
                queued_goal_ = goal;
            }
            goal_available_.notify_one();
        });
    RCLCPP_INFO(logger_, "Workcell action ready (run_workcell)");
}

void WorkcellAction::serve(const std::function<void()>& run_cycle)
{
    while (rclcpp::ok())
    {
        {
            std::unique_lock lock(mutex_);
            if (!goal_available_.wait_for(lock, 100ms, [this] { return queued_goal_ != nullptr; }))
            {
                continue;
            }
            current_goal_ = std::move(queued_goal_);
        }

        stage_ = "starting";
        std::string error;
        try
        {
            check_cancel();
            run_cycle();
        }
        catch (const CycleCanceled&)
        {
            // Cancellation before dispatch or after the controller reaches a terminal state.
        }
        catch (const std::exception& exception)
        {
            error = exception.what();
        }

        std::lock_guard lock(mutex_);
        if (!rclcpp::ok())
        {
            return;
        }
        auto result = std::make_shared<RunWorkcell::Result>();
        result->stage = stage_;
        if (error.empty() && cancel_requested_)
        {
            // The ROS action server marks CANCELING after its cancel callback returns.
            const auto deadline = std::chrono::steady_clock::now() + 1s;
            while (rclcpp::ok() && !current_goal_->is_canceling() &&
                   std::chrono::steady_clock::now() < deadline)
            {
                std::this_thread::sleep_for(1ms);
            }
            if (!current_goal_->is_canceling())
            {
                error = "The task action did not enter the canceling state";
            }
        }

        if (!error.empty())
        {
            result->message = error;
            RCLCPP_ERROR(logger_, "action_cycle=ABORTED stage=%s %s", stage_.c_str(), error.c_str());
            current_goal_->abort(result);
        }
        else if (cancel_requested_)
        {
            result->message = "Workcell cycle canceled";
            RCLCPP_INFO(logger_, "action_cycle=CANCELED stage=%s", stage_.c_str());
            current_goal_->canceled(result);
        }
        else
        {
            result->message = "Workcell cycle completed";
            RCLCPP_INFO(logger_, "action_cycle=SUCCEEDED stage=%s", stage_.c_str());
            current_goal_->succeed(result);
        }
        current_goal_.reset();
        reserved_goal_.reset();
    }
}

void WorkcellAction::check_cancel() const
{
    if (cancel_requested_)
    {
        throw CycleCanceled{};
    }
}

void WorkcellAction::publish_phase(const std::string& phase) const
{
    auto feedback = std::make_shared<RunWorkcell::Feedback>();
    feedback->stage = stage_;
    feedback->phase = phase;
    current_goal_->publish_feedback(feedback);
}

void WorkcellAction::begin_stage(const std::string& stage)
{
    check_cancel();
    stage_ = stage;
    publish_phase("planning");
}

void WorkcellAction::execute(moveit::planning_interface::MoveGroupInterface& arm,
                             const moveit::planning_interface::MoveGroupInterface::Plan& plan)
{
    check_cancel();
    FollowTrajectory::Goal goal;
    goal.trajectory = plan.trajectory_.joint_trajectory;
    const auto& start = goal.trajectory.points.front();
    const auto current = arm.getCurrentState(1.0);
    if (!current)
    {
        throw std::runtime_error("Could not verify the trajectory start state");
    }
    // This is the start-state tolerance used by the MoveIt executor in the mock workcell.
    for (std::size_t index = 0; index < goal.trajectory.joint_names.size(); ++index)
    {
        const auto& joint = goal.trajectory.joint_names[index];
        const double error = std::abs(start.positions.at(index) - current->getVariablePosition(joint));
        if (!std::isfinite(error) || error > 0.01)
        {
            throw std::runtime_error("Trajectory start no longer matches the current state for " + joint);
        }
    }

    std::shared_future<ControllerGoal::SharedPtr> pending;
    {
        std::lock_guard lock(mutex_);
        check_cancel();
        pending = controller_->async_send_goal(goal);
    }
    if (pending.wait_for(5s) != std::future_status::ready)
    {
        controller_unconfirmed_ = true;
        throw std::runtime_error("Controller did not confirm trajectory acceptance");
    }
    const auto handle = pending.get();
    if (!handle)
    {
        throw std::runtime_error("Controller rejected the trajectory");
    }
    const auto result_future = controller_->async_get_result(handle);
    publish_phase("executing");

    const auto expected = rclcpp::Duration(goal.trajectory.points.back().time_from_start);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::nanoseconds(expected.nanoseconds()) * 2 + 5s;
    bool cancel_sent = false;
    bool timed_out = false;
    while (result_future.wait_for(20ms) != std::future_status::ready)
    {
        if (!rclcpp::ok())
        {
            throw std::runtime_error("ROS shut down during trajectory execution");
        }
        const auto now = std::chrono::steady_clock::now();
        if (!cancel_sent && (cancel_requested_ || now >= deadline))
        {
            timed_out = !cancel_requested_;
            try
            {
                controller_->async_cancel_goal(handle);
            }
            catch (const rclcpp_action::exceptions::UnknownGoalHandleError&)
            {
                // A terminal result can win the race with the cancellation request.
            }
            cancel_sent = true;
            deadline = now + 3s;
        }
        else if (cancel_sent && now >= deadline)
        {
            controller_unconfirmed_ = true;
            throw std::runtime_error("Controller did not confirm the trajectory's terminal state");
        }
    }

    const auto outcome = result_future.get();
    if (timed_out)
    {
        throw std::runtime_error("Controller trajectory execution timed out");
    }
    if (outcome.code == rclcpp_action::ResultCode::CANCELED && cancel_requested_)
    {
        RCLCPP_INFO(logger_, "stage=%s controller_result=CANCELED", stage_.c_str());
        throw CycleCanceled{};
    }
    if (outcome.code != rclcpp_action::ResultCode::SUCCEEDED ||
        !outcome.result || outcome.result->error_code != FollowTrajectory::Result::SUCCESSFUL)
    {
        const auto details = outcome.result ? outcome.result->error_string : "no controller result";
        throw std::runtime_error("FollowJointTrajectory failed with action status " +
                                 std::to_string(static_cast<int>(outcome.code)) + " (" + details + ")");
    }
    RCLCPP_INFO(logger_, "stage=%s execute_code=1", stage_.c_str());
    check_cancel();
}
}  // namespace ur5e_workcell
