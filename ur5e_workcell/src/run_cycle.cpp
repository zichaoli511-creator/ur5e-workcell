#include <controller_manager_msgs/srv/list_controllers.hpp>
#include "workcell_action.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/contact_information.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using MoveGroup = moveit::planning_interface::MoveGroupInterface;
using PlanningScene = moveit::planning_interface::PlanningSceneInterface;
using ListControllers = controller_manager_msgs::srv::ListControllers;
using GetStateValidity = moveit_msgs::srv::GetStateValidity;
using StateValidityClient = rclcpp::Client<GetStateValidity>;
using JointTarget = std::map<std::string, double>;
using ur5e_workcell::WorkcellAction;

constexpr double final_tolerance_rad = 0.01;
constexpr double tool_position_tolerance_m = 0.005;
constexpr double tool_orientation_tolerance_rad = 0.02;
constexpr auto planning_group = "ur_manipulator";
constexpr auto base_frame = "base_link";
constexpr auto tool_frame = "tool0";
constexpr auto blocker_id = "workcell_blocker";
constexpr auto path_obstacle_id = "workcell_path_obstacle";
constexpr double table_center_z = 0.32;
constexpr double table_thickness = 0.04;
constexpr double blocker_height = 0.18;
constexpr std::array<double, 3> work_position{0.46, 0.40, 0.42};

const JointTarget ready{
    {"shoulder_pan_joint", 0.25}, {"shoulder_lift_joint", -1.57}, {"elbow_joint", 0.15},
    {"wrist_1_joint", -1.72}, {"wrist_2_joint", 0.0}, {"wrist_3_joint", 0.0},
};
const JointTarget work{
    {"shoulder_pan_joint", 0.50}, {"shoulder_lift_joint", -1.72}, {"elbow_joint", 0.25},
    {"wrist_1_joint", -1.67}, {"wrist_2_joint", 0.10}, {"wrist_3_joint", -0.10},
};
const JointTarget work_ik_seed{
    {"shoulder_pan_joint", 0.50}, {"shoulder_lift_joint", -1.32}, {"elbow_joint", 1.46},
    {"wrist_1_joint", -1.71}, {"wrist_2_joint", -1.57}, {"wrist_3_joint", -1.08},
};

void add_box(PlanningScene& scene, const rclcpp::Logger& logger, const std::string& object_id,
             const std::array<double, 3>& center, const std::array<double, 3>& size)
{
    moveit_msgs::msg::CollisionObject object;
    object.header.frame_id = base_frame;
    object.id = object_id;
    object.pose.position.x = center[0];
    object.pose.position.y = center[1];
    object.pose.position.z = center[2];
    object.pose.orientation.w = 1.0;
    object.operation = moveit_msgs::msg::CollisionObject::ADD;

    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions.assign(size.begin(), size.end());
    geometry_msgs::msg::Pose box_in_object;
    box_in_object.orientation.w = 1.0;
    object.primitives.push_back(box);
    object.primitive_poses.push_back(box_in_object);

    if (!scene.applyCollisionObject(object))
    {
        throw std::runtime_error("MoveIt rejected collision object " + object_id);
    }
    const auto objects = scene.getObjects({object_id});
    const auto found = objects.find(object_id);
    if (found == objects.end() || found->second.primitives.size() != 1 ||
        found->second.primitives.front().type != box.type ||
        found->second.primitives.front().dimensions != box.dimensions)
    {
        throw std::runtime_error("Could not verify collision object " + object_id);
    }
    RCLCPP_INFO(logger,
                "scene=APPLIED object=%s input_frame=%s server_frame=%s center_m=(%.2f,%.2f,%.2f) "
                "size_m=(%.2f,%.2f,%.2f) top_z_m=%.2f",
                object_id.c_str(), base_frame, found->second.header.frame_id.c_str(),
                center[0], center[1], center[2], size[0], size[1], size[2], center[2] + size[2] / 2.0);
}

void load_move_group_model(const rclcpp::Node::SharedPtr& node)
{
    rclcpp::AsyncParametersClient server(node, "/move_group");
    if (!server.wait_for_service(10s))
    {
        throw std::runtime_error("MoveIt parameter service is unavailable");
    }

    auto listed = server.list_parameters({"robot_description_kinematics"}, 0);
    if (listed.wait_for(5s) != std::future_status::ready)
    {
        throw std::runtime_error("Timed out listing MoveIt kinematics parameters");
    }
    auto names = listed.get().names;
    names.push_back("robot_description");
    names.push_back("robot_description_semantic");

    auto values = server.get_parameters(names);
    if (values.wait_for(5s) != std::future_status::ready)
    {
        throw std::runtime_error("Timed out reading the MoveIt robot model");
    }
    // Use the URDF, SRDF and solver configuration from the same planning server.
    for (const auto& parameter : values.get())
    {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET)
        {
            node->declare_parameter(parameter.get_name(), parameter.get_parameter_value());
        }
    }
    for (const auto* name : {"robot_description", "robot_description_semantic"})
    {
        if (!node->has_parameter(name))
        {
            throw std::runtime_error(std::string("Missing MoveIt parameter ") + name);
        }
    }
}

void wait_for_controller(const rclcpp::Node::SharedPtr& node)
{
    auto client = node->create_client<ListControllers>("/controller_manager/list_controllers");
    if (!client->wait_for_service(10s))
    {
        throw std::runtime_error("Controller manager service is unavailable");
    }

    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
        auto future = client->async_send_request(std::make_shared<ListControllers::Request>());
        if (future.wait_until(deadline) != std::future_status::ready)
        {
            client->remove_pending_request(future);
            throw std::runtime_error("Timed out reading controller states");
        }
        const auto response = future.get();
        if (std::any_of(response->controller.begin(), response->controller.end(), [](const auto& c) {
                return c.name == "joint_trajectory_controller" && c.state == "active";
            }))
        {
            return;
        }
        std::this_thread::sleep_for(100ms);
    }
    throw std::runtime_error("joint_trajectory_controller did not become active");
}

MoveGroup::Plan plan_motion(MoveGroup& arm, const rclcpp::Logger& logger, const std::string& stage)
{
    const auto current = arm.getCurrentState(5.0);
    if (!current)
    {
        throw std::runtime_error(stage + ": could not read the start state from /joint_states");
    }
    arm.setStartState(*current);

    MoveGroup::Plan plan;
    const auto plan_result = arm.plan(plan);
    const auto& points = plan.trajectory_.joint_trajectory.points;
    RCLCPP_INFO(logger, "stage=%s plan_code=%d trajectory_points=%zu",
                stage.c_str(), plan_result.val, points.size());
    if (plan_result.val != moveit::core::MoveItErrorCode::SUCCESS || points.size() < 2)
    {
        throw std::runtime_error(stage + ": planning did not produce a motion");
    }
    return plan;
}

moveit::core::RobotStatePtr execute_motion(MoveGroup& arm, const rclcpp::Logger& logger,
                                          const std::string& stage, const MoveGroup::Plan& plan,
                                          WorkcellAction* action)
{
    if (action)
    {
        action->execute(arm, plan);
    }
    else
    {
        const auto execution_result = arm.execute(plan);
        RCLCPP_INFO(logger, "stage=%s execute_code=%d", stage.c_str(), execution_result.val);
        if (execution_result.val != moveit::core::MoveItErrorCode::SUCCESS)
        {
            throw std::runtime_error(stage + ": trajectory execution failed");
        }
    }

    const auto final_state = arm.getCurrentState(5.0);
    if (!final_state)
    {
        throw std::runtime_error(stage + ": no fresh joint state after execution");
    }
    return final_state;
}

void move_joints(MoveGroup& arm, const rclcpp::Logger& logger,
                 const std::string& stage, const JointTarget& target, WorkcellAction* action)
{
    if (action)
    {
        action->begin_stage(stage);
    }
    arm.clearPoseTargets();
    if (!arm.setJointValueTarget(target))
    {
        throw std::runtime_error(stage + ": joint target is out of bounds");
    }
    const auto plan = plan_motion(arm, logger, stage);
    const auto final_state = execute_motion(arm, logger, stage, plan, action);
    double max_error = 0.0;
    for (const auto& [name, goal_rad] : target)
    {
        const double measured_rad = final_state->getVariablePosition(name);
        const double error = std::abs(measured_rad - goal_rad);
        if (!std::isfinite(error))
        {
            throw std::runtime_error(stage + ": invalid measured angle for " + name);
        }
        max_error = std::max(max_error, error);
        RCLCPP_INFO(logger, "stage=%s joint=%s target_rad=%.6f measured_rad=%.6f",
                    stage.c_str(), name.c_str(), goal_rad, measured_rad);
    }
    RCLCPP_INFO(logger, "stage=%s max_abs_target_error_rad=%.6f", stage.c_str(), max_error);
    if (max_error > final_tolerance_rad)
    {
        throw std::runtime_error(stage + ": measured end state is outside tolerance");
    }
}

StateValidityClient::SharedPtr make_validity_client(const rclcpp::Node::SharedPtr& node)
{
    auto client = node->create_client<GetStateValidity>("/check_state_validity");
    if (!client->wait_for_service(5s))
    {
        throw std::runtime_error("move_to_work: state validity service is unavailable");
    }
    return client;
}

GetStateValidity::Response::SharedPtr check_state(const StateValidityClient::SharedPtr& client,
                                                const moveit_msgs::msg::RobotState& state)
{
    auto request = std::make_shared<GetStateValidity::Request>();
    request->robot_state = state;
    request->robot_state.is_diff = true;
    request->group_name = planning_group;
    auto result = client->async_send_request(request);
    if (result.wait_for(5s) != std::future_status::ready)
    {
        client->remove_pending_request(result);
        throw std::runtime_error("move_to_work: timed out checking the candidate state");
    }

    return result.get();
}

const moveit_msgs::msg::ContactInformation* find_contact(const GetStateValidity::Response& response,
                                                         const std::string& object_id)
{
    const auto found = std::find_if(response.contacts.begin(), response.contacts.end(),
                                   [&object_id](const auto& pair) {
                                       return pair.contact_body_1 == object_id || pair.contact_body_2 == object_id;
                                   });
    return found == response.contacts.end() ? nullptr : &*found;
}

void confirm_blocker_collision(const rclcpp::Node::SharedPtr& node,
                               const moveit_msgs::msg::RobotState& state)
{
    const auto response = check_state(make_validity_client(node), state);
    const auto* contact = find_contact(*response, blocker_id);
    if (response->valid || !contact)
    {
        throw std::runtime_error("move_to_work: diagnostic could not confirm contact with the blocker");
    }
    RCLCPP_INFO(node->get_logger(),
                "stage=move_to_work diagnosis=goal_collision state_valid=false contact=%s/%s",
                contact->contact_body_1.c_str(), contact->contact_body_2.c_str());
}

std::vector<double> interpolate(const std::vector<double>& start, const std::vector<double>& goal, double fraction)
{
    std::vector<double> result(start.size());
    std::transform(start.begin(), start.end(), goal.begin(), result.begin(), [fraction](double a, double b) {
        return a + fraction * (b - a);
    });
    return result;
}

void verify_detour(const rclcpp::Node::SharedPtr& node, const MoveGroup::Plan& plan)
{
    constexpr int reference_intervals = 20;
    const auto& trajectory = plan.trajectory_.joint_trajectory;
    const auto& points = trajectory.points;
    if (trajectory.joint_names.size() != ready.size() ||
        std::any_of(points.begin(), points.end(), [&](const auto& point) {
            return point.positions.size() != trajectory.joint_names.size();
        }))
    {
        throw std::runtime_error("move_to_work: cannot check a trajectory with incomplete joint positions");
    }

    const auto client = make_validity_client(node);
    const auto check = [&](const std::vector<double>& positions) {
        moveit_msgs::msg::RobotState state;
        state.joint_state.name = trajectory.joint_names;
        state.joint_state.position = positions;
        return check_state(client, state);
    };

    // Compare the planner's route with a straight joint-space interpolation of its own endpoints.
    const auto& start = points.front().positions;
    const auto& goal = points.back().positions;
    if (!check(start)->valid || !check(goal)->valid)
    {
        throw std::runtime_error("move_to_work: a detour endpoint is invalid");
    }

    std::string first_contact;
    double first_contact_fraction = 0.0;
    int invalid_reference_samples = 0;
    for (int index = 1; index < reference_intervals; ++index)
    {
        const double fraction = static_cast<double>(index) / reference_intervals;
        const auto response = check(interpolate(start, goal, fraction));
        if (!response->valid)
        {
            ++invalid_reference_samples;
            const auto* contact = find_contact(*response, path_obstacle_id);
            if (contact && first_contact.empty())
            {
                first_contact = contact->contact_body_1 + "/" + contact->contact_body_2;
                first_contact_fraction = fraction;
            }
        }
    }
    RCLCPP_INFO(node->get_logger(),
                "stage=move_to_work reference=joint_linear start_valid=true goal_valid=true "
                "samples=%d invalid_samples=%d first_obstacle_contact=%s fraction=%.2f",
                reference_intervals + 1, invalid_reference_samples,
                first_contact.empty() ? "none" : first_contact.c_str(), first_contact_fraction);
    if (first_contact.empty())
    {
        throw std::runtime_error("move_to_work: reference interpolation did not hit the path obstacle");
    }

    // The independent check samples each planned point and the joint midpoint between neighbors.
    std::size_t invalid_planned_samples = 0;
    for (std::size_t index = 1; index < points.size(); ++index)
    {
        const auto& previous = points[index - 1].positions;
        const auto& current = points[index].positions;
        invalid_planned_samples += !check(current)->valid;
        invalid_planned_samples += !check(interpolate(previous, current, 0.5))->valid;
    }
    RCLCPP_INFO(node->get_logger(), "stage=move_to_work planned_samples=%zu invalid_samples=%zu",
                points.size() * 2 - 1, invalid_planned_samples);
    if (invalid_planned_samples != 0)
    {
        throw std::runtime_error("move_to_work: invalid sample on the planned detour");
    }
}

JointTarget solve_work_pose(const rclcpp::Node::SharedPtr& node,
                            const geometry_msgs::msg::PoseStamped& goal, bool blocked)
{
    using GetPositionIK = moveit_msgs::srv::GetPositionIK;
    auto client = node->create_client<GetPositionIK>("/compute_ik");
    if (!client->wait_for_service(5s))
    {
        throw std::runtime_error("move_to_work: MoveIt IK service is unavailable");
    }

    auto request = std::make_shared<GetPositionIK::Request>();
    auto& ik = request->ik_request;
    ik.group_name = planning_group;
    ik.ik_link_name = tool_frame;
    ik.pose_stamped = goal;
    ik.timeout = rclcpp::Duration::from_seconds(0.5);
    ik.robot_state.is_diff = true;
    // Seed a repeatable elbow and wrist configuration near the tabletop.
    for (const auto& [name, angle] : work_ik_seed)
    {
        ik.robot_state.joint_state.name.push_back(name);
        ik.robot_state.joint_state.position.push_back(angle);
    }

    const auto request_solution = [&](bool avoid_collisions) {
        ik.avoid_collisions = avoid_collisions;
        auto result = client->async_send_request(request);
        if (result.wait_for(5s) != std::future_status::ready)
        {
            client->remove_pending_request(result);
            throw std::runtime_error("move_to_work: timed out waiting for the IK result");
        }
        return result.get();
    };
    const auto response = request_solution(true);
    RCLCPP_INFO(node->get_logger(), "stage=move_to_work ik_code=%d avoid_collisions=true",
                response->error_code.val);
    if (blocked && response->error_code.val == moveit::core::MoveItErrorCode::NO_IK_SOLUTION)
    {
        // Diagnose the rejected goal with a state query only.
        const auto candidate = request_solution(false);
        RCLCPP_INFO(node->get_logger(), "stage=move_to_work diagnostic_ik_code=%d avoid_collisions=false",
                    candidate->error_code.val);
        if (candidate->error_code.val != moveit::core::MoveItErrorCode::SUCCESS)
        {
            throw std::runtime_error("move_to_work: diagnostic IK did not produce a candidate");
        }
        confirm_blocker_collision(node, candidate->solution);
        throw std::runtime_error("move_to_work: collision-aware IK rejected the blocked goal");
    }
    if (response->error_code.val != moveit::core::MoveItErrorCode::SUCCESS)
    {
        throw std::runtime_error("move_to_work: collision-aware IK failed");
    }
    if (blocked)
    {
        throw std::runtime_error("move_to_work: blocker test unexpectedly returned a valid IK solution");
    }

    const auto& joints = response->solution.joint_state;
    JointTarget target;
    for (std::size_t i = 0; i < joints.name.size(); ++i)
    {
        if (work_ik_seed.count(joints.name[i]))
        {
            target.emplace(joints.name[i], joints.position.at(i));
        }
    }
    if (target.size() != work_ik_seed.size())
    {
        throw std::runtime_error("move_to_work: IK response is missing arm joints");
    }
    return target;
}

void move_to_work_pose(MoveGroup& arm, const rclcpp::Node::SharedPtr& node,
                       bool blocked, bool detour, WorkcellAction* action)
{
    if (action)
    {
        action->begin_stage("move_to_work");
    }
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = base_frame;
    goal.pose.position.x = work_position[0];
    goal.pose.position.y = work_position[1];
    goal.pose.position.z = work_position[2];
    // A half turn about base_link's X axis points tool0's Z axis down.
    goal.pose.orientation.x = 1.0;
    goal.pose.orientation.w = 0.0;

    const auto logger = node->get_logger();
    RCLCPP_INFO(logger, "stage=move_to_work frame=%s tool=%s target_xyz_m=(%.3f,%.3f,%.3f)",
                base_frame, tool_frame, goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);
    const auto joints = solve_work_pose(node, goal, blocked);
    if (!arm.setJointValueTarget(joints))
    {
        throw std::runtime_error("move_to_work: IK joint target is out of bounds");
    }

    const auto plan = plan_motion(arm, logger, "move_to_work");
    if (detour)
    {
        verify_detour(node, plan);
    }
    const auto final_state = execute_motion(arm, logger, "move_to_work", plan, action);
    // Compute the measured relative pose from the latest joint state using FK.
    const Eigen::Isometry3d measured = final_state->getGlobalLinkTransform(base_frame).inverse() *
                                       final_state->getGlobalLinkTransform(tool_frame);
    const Eigen::Vector3d measured_position = measured.translation();
    const Eigen::Vector3d target_position(goal.pose.position.x, goal.pose.position.y, goal.pose.position.z);
    const Eigen::Quaterniond measured_orientation(measured.rotation());
    const Eigen::Quaterniond target_orientation(goal.pose.orientation.w, goal.pose.orientation.x,
                                                goal.pose.orientation.y, goal.pose.orientation.z);
    const double position_error = (measured_position - target_position).norm();
    const double orientation_error = measured_orientation.angularDistance(target_orientation);
    RCLCPP_INFO(logger, "stage=move_to_work frame=%s tool=%s measured_xyz_m=(%.6f,%.6f,%.6f)",
                base_frame, tool_frame,
                measured_position.x(), measured_position.y(), measured_position.z());
    RCLCPP_INFO(logger, "stage=move_to_work position_error_m=%.6f orientation_error_rad=%.6f",
                position_error, orientation_error);
    if (!std::isfinite(position_error) || !std::isfinite(orientation_error) ||
        position_error > tool_position_tolerance_m || orientation_error > tool_orientation_tolerance_rad)
    {
        throw std::runtime_error("move_to_work: measured tool0 pose is outside tolerance");
    }
}
}  // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("ur5e_run_cycle");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor] { executor.spin(); });

    int exit_code = 0;
    std::unique_ptr<WorkcellAction> action;
    try
    {
        const bool serve_action = node->declare_parameter("serve_action", false);
        const bool use_workcell_scene = node->declare_parameter("use_workcell_scene", false);
        const bool block_work_pose = node->declare_parameter("block_work_pose", false);
        const bool add_path_obstacle = node->declare_parameter("add_path_obstacle", false);
        if ((block_work_pose || add_path_obstacle) && !use_workcell_scene)
        {
            throw std::runtime_error("Obstacle modes require the workcell scene");
        }
        if (block_work_pose && add_path_obstacle)
        {
            throw std::runtime_error("Select one obstacle mode");
        }
        wait_for_controller(node);
        load_move_group_model(node);
        MoveGroup arm(node, planning_group, nullptr, rclcpp::Duration::from_seconds(10.0));
        arm.setPlanningTime(5.0);
        arm.setGoalJointTolerance(0.001);
        arm.setMaxVelocityScalingFactor(0.2);
        arm.setMaxAccelerationScalingFactor(0.2);

        const auto logger = node->get_logger();
        if (use_workcell_scene)
        {
            PlanningScene scene("", false);
            add_box(scene, logger, "workcell_table", {0.48, 0.38, table_center_z}, {0.48, 0.42, table_thickness});
            if (block_work_pose)
            {
                const double blocker_center_z = table_center_z + (table_thickness + blocker_height) / 2.0;
                add_box(scene, logger, blocker_id, {work_position[0], work_position[1], blocker_center_z},
                        {0.16, 0.16, blocker_height});
            }
            if (add_path_obstacle)
            {
                add_box(scene, logger, path_obstacle_id, {0.42, 0.35, 0.84}, {0.16, 0.18, 0.16});
            }
        }
        const auto run_cycle = [&] {
            move_joints(arm, logger, "move_to_ready", ready, action.get());
            if (use_workcell_scene)
            {
                move_to_work_pose(arm, node, block_work_pose, add_path_obstacle, action.get());
            }
            else
            {
                move_joints(arm, logger, "move_to_work", work, action.get());
            }
            move_joints(arm, logger, "return_to_ready", ready, action.get());
        };
        if (serve_action)
        {
            action = std::make_unique<WorkcellAction>(node);
            action->serve(run_cycle);
        }
        else
        {
            run_cycle();
            RCLCPP_INFO(logger, "cycle=SUCCEEDED");
        }
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(node->get_logger(), "cycle=FAILED %s", error.what());
        exit_code = 1;
    }

    executor.cancel();
    spin_thread.join();
    rclcpp::shutdown();
    return exit_code;
}
