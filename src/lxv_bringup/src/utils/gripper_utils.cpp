#include "lxv_bringup/gripper_utils.hpp"
#include <utility>

namespace lxv_bringup
{
    bool gripperHome(rclcpp::Node &node,
                     rclcpp_action::Client<FrankaHomingAction>::SharedPtr homing_client,
                     const FrankaGripperParams &params)
    {
        if (!homing_client) return false;
        if (!homing_client->wait_for_action_server(params.server_wait))
        {
            RCLCPP_ERROR(node.get_logger(), "Franka homing server not available");
            return false;
        }
        auto goal = FrankaHomingAction::Goal();
        auto gh_future = homing_client->async_send_goal(goal);
        if (gh_future.wait_for(params.server_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout sending homing goal");
            return false;
        }
        auto gh = gh_future.get();
        if (!gh) return false;
        auto res_future = homing_client->async_get_result(gh);
        if (res_future.wait_for(params.result_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout waiting for homing result");
            return false;
        }
        auto res = res_future.get();
        bool ok = res.result && res.result->success;
        RCLCPP_INFO(node.get_logger(), "Gripper homing finished (success=%s)", ok ? "true" : "false");
        return ok;
    }

    bool gripperOpenFranka(rclcpp::Node &node,
                           rclcpp_action::Client<FrankaMoveAction>::SharedPtr move_client,
                           double speed,
                           const FrankaGripperParams &params)
    {
        if (!move_client) return false;
        if (!move_client->wait_for_action_server(params.server_wait))
        {
            RCLCPP_ERROR(node.get_logger(), "Franka move server not available");
            return false;
        }
        FrankaMoveAction::Goal goal;
        goal.width = 0.08; // fully open
        goal.speed = speed;
        auto gh_future = move_client->async_send_goal(goal);
        if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) return false;
        auto gh = gh_future.get();
        if (!gh) return false;
        auto res_future = move_client->async_get_result(gh);
        if (res_future.wait_for(params.result_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout waiting for open result");
            return false;
        }
        auto res = res_future.get();
        bool ok = res.result ? res.result->success : true;
        RCLCPP_DEBUG(node.get_logger(), "Gripper opened (success=%s)", ok ? "true" : "false");
        return ok;
    }

    bool gripperCloseFrankaGrasp(rclcpp::Node &node,
                                 rclcpp_action::Client<FrankaGraspAction>::SharedPtr grasp_client,
                                 double object_width,
                                 const FrankaGripperParams &params)
    {
        if (!grasp_client) return false;
        if (!grasp_client->wait_for_action_server(params.server_wait))
        {
            RCLCPP_ERROR(node.get_logger(), "Franka grasp server not available");
            return false;
        }
        FrankaGraspAction::Goal goal;
        goal.width = std::clamp(object_width, 0.0, 0.08);
        goal.speed = params.speed;
        goal.force = params.force;
        goal.epsilon.inner = params.eps_inner;
        goal.epsilon.outer = params.eps_outer;
        auto gh_future = grasp_client->async_send_goal(goal);
        if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) return false;
        auto gh = gh_future.get();
        if (!gh) return false;
        auto res_future = grasp_client->async_get_result(gh);
        if (res_future.wait_for(params.result_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout waiting for grasp result");
            return false;
        }
        auto res = res_future.get();
        bool ok = res.result && res.result->success;
        if (!ok) RCLCPP_WARN(node.get_logger(), "Franka grasp did not report success");
        return ok;
    }

    bool gripperCloseFrankaMove(rclcpp::Node &node,
                                rclcpp_action::Client<FrankaMoveAction>::SharedPtr move_client,
                                double object_width,
                                double speed,
                                const FrankaGripperParams &params)
    {
        if (!move_client) return false;
        if (!move_client->wait_for_action_server(params.server_wait))
        {
            RCLCPP_ERROR(node.get_logger(), "Franka move server not available");
            return false;
        }
        FrankaMoveAction::Goal goal;
        goal.width = std::clamp(object_width, 0.0, 0.08);
        goal.speed = speed;
        auto gh_future = move_client->async_send_goal(goal);
        if (gh_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) return false;
        auto gh = gh_future.get();
        if (!gh) return false;
        auto res_future = move_client->async_get_result(gh);
        if (res_future.wait_for(params.result_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout waiting for move close result");
            return false;
        }
        auto res = res_future.get();
        bool ok = res.result ? res.result->success : true;
        RCLCPP_DEBUG(node.get_logger(), "Gripper moved to width (success=%s)", ok ? "true" : "false");
        return ok;
    }

    bool gripperSetGazebo(rclcpp::Node &node,
                          rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr traj_client,
                          const std::string &finger_joint_name,
                          double finger_position,
                          std::chrono::seconds accept_wait,
                          std::chrono::seconds result_wait)
    {
        if (!traj_client) return false;
        if (!traj_client->wait_for_action_server(std::chrono::seconds(2)))
        {
            RCLCPP_ERROR(node.get_logger(), "Gazebo trajectory server not available");
            return false;
        }
        FollowJointTrajectoryAction::Goal goal;
        goal.trajectory.joint_names = {finger_joint_name};
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        pt.positions = {finger_position};
        pt.time_from_start = rclcpp::Duration::from_seconds(1.0);
        goal.trajectory.points.push_back(pt);
        auto gh_future = traj_client->async_send_goal(goal);
        if (gh_future.wait_for(accept_wait) != std::future_status::ready) return false;
        auto gh = gh_future.get();
        if (!gh) return false;
        auto res_future = traj_client->async_get_result(gh);
        if (res_future.wait_for(result_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout waiting for Gazebo trajectory result");
            return false;
        }
        (void)res_future.get();
        return true;
    }

    bool gripperSetGeneric(rclcpp::Node &node,
                           rclcpp_action::Client<GripperCommandAction>::SharedPtr cmd_client,
                           double position,
                           double max_effort,
                           std::chrono::seconds accept_wait,
                           std::chrono::seconds result_wait)
    {
        if (!cmd_client) return false;
        if (!cmd_client->wait_for_action_server(std::chrono::seconds(2)))
        {
            RCLCPP_ERROR(node.get_logger(), "GripperCommand server not available");
            return false;
        }
        GripperCommandAction::Goal goal;
        goal.command.position = position;
        goal.command.max_effort = max_effort;
        auto gh_future = cmd_client->async_send_goal(goal);
        if (gh_future.wait_for(accept_wait) != std::future_status::ready) return false;
        auto gh = gh_future.get();
        if (!gh) return false;
        auto res_future = cmd_client->async_get_result(gh);
        if (res_future.wait_for(result_wait) != std::future_status::ready)
        {
            RCLCPP_WARN(node.get_logger(), "Timeout waiting for GripperCommand result");
            return false;
        }
        (void)res_future.get();
        return true;
    }

    FrankaGripperInterface::FrankaGripperInterface(
        rclcpp::Node &node,
        rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr gazebo_traj_client,
        rclcpp_action::Client<GripperCommandAction>::SharedPtr generic_cmd_client,
        rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client,
        rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client,
        rclcpp_action::Client<FrankaHomingAction>::SharedPtr franka_homing_client,
        std::string finger_joint_name,
        bool broadcast_all)
        : node_(node),
          gazebo_traj_client_(std::move(gazebo_traj_client)),
          generic_cmd_client_(std::move(generic_cmd_client)),
          franka_grasp_client_(std::move(franka_grasp_client)),
          franka_move_client_(std::move(franka_move_client)),
          franka_homing_client_(std::move(franka_homing_client)),
          finger_joint_name_(std::move(finger_joint_name)),
          broadcast_all_(broadcast_all)
    {
    }

    bool FrankaGripperInterface::home(const FrankaGripperParams &params)
    {
        if (!franka_homing_client_)
        {
            RCLCPP_WARN(node_.get_logger(), "Franka homing client not configured");
            return false;
        }
        return gripperHome(node_, franka_homing_client_, params);
    }

    bool FrankaGripperInterface::open(double full_width,
                                      const FrankaGripperParams &params,
                                      double max_effort)
    {
        return dispatch(DispatchMode::Open, full_width, max_effort, params);
    }

    bool FrankaGripperInterface::close(double full_width,
                                       const FrankaGripperParams &params,
                                       double max_effort)
    {
        return dispatch(DispatchMode::Close, full_width, max_effort, params);
    }

    bool FrankaGripperInterface::hasAnyClient() const
    {
        return static_cast<bool>(gazebo_traj_client_) ||
               static_cast<bool>(generic_cmd_client_) ||
               static_cast<bool>(franka_grasp_client_) ||
               static_cast<bool>(franka_move_client_) ||
               static_cast<bool>(franka_homing_client_);
    }

    bool FrankaGripperInterface::dispatch(DispatchMode mode,
                                          double full_width,
                                          double max_effort,
                                          const FrankaGripperParams &params)
    {
        const double clamped_width = std::clamp(full_width, 0.0, 0.08);
        const auto accept_wait = std::chrono::seconds(5);
        const auto result_wait = params.result_wait;

        auto record = [&](const char *label, bool ok, bool &any_attempted, bool &any_success)
        {
            any_attempted = true;
            any_success = any_success || ok;
            if (!ok)
            {
                RCLCPP_WARN(node_.get_logger(), "Gripper command via %s failed", label);
            }
        };

        if (!broadcast_all_)
        {
            if (mode == DispatchMode::Close && franka_grasp_client_)
            {
                return sendFrankaGrasp(clamped_width, max_effort, params);
            }
            if (franka_move_client_)
            {
                return sendFrankaMove(clamped_width, params);
            }
            if (gazebo_traj_client_ && !finger_joint_name_.empty())
            {
                return sendGazebo(clamped_width, accept_wait, result_wait);
            }
            if (generic_cmd_client_)
            {
                return sendGeneric(clamped_width, max_effort, accept_wait, result_wait);
            }

            RCLCPP_WARN(node_.get_logger(), "No gripper action clients available");
            return false;
        }

        bool any_attempted = false;
        bool any_success = false;

        if (mode == DispatchMode::Close)
        {
            if (franka_grasp_client_)
            {
                record("franka_grasp", sendFrankaGrasp(clamped_width, max_effort, params), any_attempted, any_success);
            }
            else if (franka_move_client_)
            {
                record("franka_move", sendFrankaMove(clamped_width, params), any_attempted, any_success);
            }
        }
        else if (franka_move_client_)
        {
            record("franka_move", sendFrankaMove(clamped_width, params), any_attempted, any_success);
        }

        if (gazebo_traj_client_ && !finger_joint_name_.empty())
        {
            record("gazebo_trajectory", sendGazebo(clamped_width, accept_wait, result_wait), any_attempted, any_success);
        }

        if (generic_cmd_client_)
        {
            record("generic_gripper_cmd", sendGeneric(clamped_width, max_effort, accept_wait, result_wait), any_attempted, any_success);
        }

        if (!any_attempted)
        {
            RCLCPP_WARN(node_.get_logger(), "No gripper action clients available");
            return false;
        }

        return any_success;
    }

    bool FrankaGripperInterface::sendFrankaMove(double full_width, const FrankaGripperParams &params)
    {
        if (!franka_move_client_) return false;
        return gripperCloseFrankaMove(node_, franka_move_client_, full_width, params.speed, params);
    }

    bool FrankaGripperInterface::sendFrankaGrasp(double full_width,
                                                 double max_effort,
                                                 const FrankaGripperParams &params)
    {
        if (!franka_grasp_client_) return false;
        FrankaGripperParams grasp_params = params;
        grasp_params.force = max_effort;
        return gripperCloseFrankaGrasp(node_, franka_grasp_client_, full_width, grasp_params);
    }

    bool FrankaGripperInterface::sendGazebo(double full_width,
                                            std::chrono::seconds accept_wait,
                                            std::chrono::seconds result_wait)
    {
        if (!gazebo_traj_client_ || finger_joint_name_.empty()) return false;
        const double finger_pos = std::clamp(full_width / 2.0, 0.0, 0.04);
        return gripperSetGazebo(node_, gazebo_traj_client_, finger_joint_name_, finger_pos, accept_wait, result_wait);
    }

    bool FrankaGripperInterface::sendGeneric(double full_width,
                                             double max_effort,
                                             std::chrono::seconds accept_wait,
                                             std::chrono::seconds result_wait)
    {
        if (!generic_cmd_client_) return false;
        const double finger_pos = std::clamp(full_width / 2.0, 0.0, 0.04);
        return gripperSetGeneric(node_, generic_cmd_client_, finger_pos, max_effort, accept_wait, result_wait);
    }
}
