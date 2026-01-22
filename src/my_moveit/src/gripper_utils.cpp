#include "my_moveit/gripper_utils.hpp"

namespace my_moveit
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
        if (gh_future.wait_for(std::chrono::seconds(10)) != std::future_status::ready)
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
}
