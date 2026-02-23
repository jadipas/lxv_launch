#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include "lxv_bringup/experiment_types.hpp"

namespace lxv_bringup
{
    class FrankaGripperInterface;
}

namespace pick_and_place
{
    using GripperCommandAction = control_msgs::action::GripperCommand;
    using GripperGoalHandle = rclcpp_action::ClientGoalHandle<GripperCommandAction>;
    using FrankaGraspAction = franka_msgs::action::Grasp;
    using FrankaMoveAction = franka_msgs::action::Move;

    class PickAndPlaceFSM
    {
    public:
        PickAndPlaceFSM(moveit::planning_interface::MoveGroupInterface &arm_mgi,
                       std::unique_ptr<moveit::planning_interface::MoveGroupInterface> &hand_mgi,
                       geometry_msgs::msg::PoseStamped start_pose,
                       geometry_msgs::msg::PoseStamped end_pose,
                       rclcpp::Node::SharedPtr node,
                       int experiment_num,
                       ExperimentSettings settings,
                       bool use_action_gripper,
                       rclcpp_action::Client<GripperCommandAction>::SharedPtr gripper_action_client = nullptr,
                       rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client = nullptr,
                       rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client = nullptr);

        bool step();
        bool run();
        Phase currentPhase() const { return current_phase_; }
        bool isError() const { return current_phase_ == Phase::ERROR; }
        bool isDone() const { return current_phase_ == Phase::DONE; }

    private:
        void logStateEntry(Phase next_phase) const;
        std::pair<double, double> sampleArmScaling() const;
        std::pair<double, double> sampleHandScaling() const;
        double computeClosePosition() const;
        double openPosition() const;
        bool commandGripperClose();
        bool commandGripperOpen();
        bool commandGripperViaAction(double position, double max_effort = 20.0);
        void applyPerturbationIfRequested();
        static double clampGripperPosition(double value);

        moveit::planning_interface::MoveGroupInterface &arm_mgi_;
        std::unique_ptr<moveit::planning_interface::MoveGroupInterface> &hand_mgi_;
        geometry_msgs::msg::PoseStamped start_pose_;
        geometry_msgs::msg::PoseStamped end_pose_;
        geometry_msgs::msg::PoseStamped lift_pose_;
        geometry_msgs::msg::PoseStamped intermediate_pose_;
        rclcpp::Node::SharedPtr node_;
        Phase current_phase_;
        int experiment_num_;
        bool intermediate_attempted_;
        ExperimentSettings settings_;
        bool use_action_gripper_;
        rclcpp_action::Client<GripperCommandAction>::SharedPtr gripper_action_client_;
        rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client_;
        rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client_;
        std::unique_ptr<lxv_bringup::FrankaGripperInterface> gripper_interface_;

        // Optional delay to ensure gripper fully closes before arm moves
        double post_gripper_close_delay_sec_ {1.0};
    };
}
