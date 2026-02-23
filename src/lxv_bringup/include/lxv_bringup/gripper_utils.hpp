#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <franka_msgs/action/homing.hpp>
#include <string>
#include <algorithm>
#include <chrono>

namespace lxv_bringup
{
    using GripperCommandAction = control_msgs::action::GripperCommand;
    using FollowJointTrajectoryAction = control_msgs::action::FollowJointTrajectory;
    using FrankaGraspAction = franka_msgs::action::Grasp;
    using FrankaMoveAction  = franka_msgs::action::Move;
    using FrankaHomingAction = franka_msgs::action::Homing;

    struct FrankaGripperParams {
        double speed{0.1};
        double force{20.0};
        double eps_inner{0.002};
        double eps_outer{0.002};
        std::chrono::seconds server_wait{15};
        std::chrono::seconds result_wait{20};
    };

    // Homing the gripper (Franka hardware)
    bool gripperHome(rclcpp::Node &node,
                     rclcpp_action::Client<FrankaHomingAction>::SharedPtr homing_client,
                     const FrankaGripperParams &params);

    // Open gripper fully via Franka Move
    bool gripperOpenFranka(rclcpp::Node &node,
                           rclcpp_action::Client<FrankaMoveAction>::SharedPtr move_client,
                           double speed,
                           const FrankaGripperParams &params);

    // Close to object width via Franka Grasp (preferred)
    bool gripperCloseFrankaGrasp(rclcpp::Node &node,
                                 rclcpp_action::Client<FrankaGraspAction>::SharedPtr grasp_client,
                                 double object_width,
                                 const FrankaGripperParams &params);

    // Fallback: close to width via Franka Move
    bool gripperCloseFrankaMove(rclcpp::Node &node,
                                rclcpp_action::Client<FrankaMoveAction>::SharedPtr move_client,
                                double object_width,
                                double speed,
                                const FrankaGripperParams &params);

    // Gazebo: FollowJointTrajectory for single finger joint
    bool gripperSetGazebo(rclcpp::Node &node,
                          rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr traj_client,
                          const std::string &finger_joint_name,
                          double finger_position,
                          std::chrono::seconds accept_wait = std::chrono::seconds(5),
                          std::chrono::seconds result_wait = std::chrono::seconds(20));

    // Generic GripperCommand action
    bool gripperSetGeneric(rclcpp::Node &node,
                           rclcpp_action::Client<GripperCommandAction>::SharedPtr cmd_client,
                           double position,
                           double max_effort,
                           std::chrono::seconds accept_wait = std::chrono::seconds(5),
                           std::chrono::seconds result_wait = std::chrono::seconds(20));

    class FrankaGripperInterface
    {
    public:
        FrankaGripperInterface(
            rclcpp::Node &node,
            rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr gazebo_traj_client,
            rclcpp_action::Client<GripperCommandAction>::SharedPtr generic_cmd_client,
            rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client,
            rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client,
            rclcpp_action::Client<FrankaHomingAction>::SharedPtr franka_homing_client,
            std::string finger_joint_name = std::string(),
            bool broadcast_all = true);

        bool home(const FrankaGripperParams &params);
        bool open(double full_width, const FrankaGripperParams &params, double max_effort = 5.0);
        bool close(double full_width, const FrankaGripperParams &params, double max_effort);
        bool hasAnyClient() const;

    private:
        enum class DispatchMode
        {
            Open,
            Close
        };

        bool dispatch(DispatchMode mode, double full_width, double max_effort, const FrankaGripperParams &params);
        bool sendFrankaMove(double full_width, const FrankaGripperParams &params);
        bool sendFrankaGrasp(double full_width, double max_effort, const FrankaGripperParams &params);
        bool sendGazebo(double full_width,
                        std::chrono::seconds accept_wait,
                        std::chrono::seconds result_wait);
        bool sendGeneric(double full_width,
                         double max_effort,
                         std::chrono::seconds accept_wait,
                         std::chrono::seconds result_wait);

        rclcpp::Node &node_;
        rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr gazebo_traj_client_;
        rclcpp_action::Client<GripperCommandAction>::SharedPtr generic_cmd_client_;
        rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client_;
        rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client_;
        rclcpp_action::Client<FrankaHomingAction>::SharedPtr franka_homing_client_;
        std::string finger_joint_name_;
        bool broadcast_all_{true};
    };
}
