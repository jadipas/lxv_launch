#include "my_moveit/pick_and_place_fsm.hpp"
#include "my_moveit/moveit_helpers.hpp"
#include "my_moveit/pose_utils.hpp"
#include "my_moveit/string_utils.hpp"
#include <map>
#include <algorithm>

namespace pick_and_place
{
    PickAndPlaceFSM::PickAndPlaceFSM(moveit::planning_interface::MoveGroupInterface &arm_mgi,
                                     std::unique_ptr<moveit::planning_interface::MoveGroupInterface> &hand_mgi,
                                     geometry_msgs::msg::PoseStamped start_pose,
                                     geometry_msgs::msg::PoseStamped end_pose,
                                     rclcpp::Node::SharedPtr node,
                                     int experiment_num,
                                     ExperimentSettings settings,
                                     bool use_action_gripper,
                                     rclcpp_action::Client<GripperCommandAction>::SharedPtr gripper_action_client,
                                     rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client,
                                     rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client)
        : arm_mgi_(arm_mgi),
          hand_mgi_(hand_mgi),
          start_pose_(std::move(start_pose)),
          end_pose_(std::move(end_pose)),
          node_(std::move(node)),
          current_phase_(Phase::MOVE_TO_START),
          experiment_num_(experiment_num),
          intermediate_attempted_(false),
          settings_(std::move(settings)),
          use_action_gripper_(use_action_gripper),
          gripper_action_client_(std::move(gripper_action_client)),
          franka_grasp_client_(std::move(franka_grasp_client)),
          franka_move_client_(std::move(franka_move_client))
    {
        lift_pose_ = start_pose_;
        lift_pose_.pose.position.z += 0.1;
        lift_pose_.header.stamp = node_->now();

        intermediate_pose_.header.frame_id = start_pose_.header.frame_id;
        intermediate_pose_.pose.position.x =
            (start_pose_.pose.position.x + end_pose_.pose.position.x) / 2.0;
        intermediate_pose_.pose.position.y =
            (start_pose_.pose.position.y + end_pose_.pose.position.y) / 2.0;
        intermediate_pose_.pose.position.z =
            std::max(start_pose_.pose.position.z, end_pose_.pose.position.z) + 0.05;
        intermediate_pose_.pose.orientation = start_pose_.pose.orientation;
        intermediate_pose_.header.stamp = node_->now();

        // Load optional delay parameter so gripper closes before arm moves
        post_gripper_close_delay_sec_ = getOrDeclareParameter<double>(node_,
            "post_gripper_close_delay_sec", 1.0);
    }

    void PickAndPlaceFSM::logStateEntry(Phase next_phase) const
    {
        const char *state_str = "";
        switch (next_phase)
        {
        case Phase::MOVE_TO_START:
            state_str = "MOVE_TO_START";
            break;
        case Phase::CLOSE_GRIPPER:
            state_str = "CLOSE_GRIPPER";
            break;
        case Phase::LIFT:
            state_str = "LIFT";
            break;
        case Phase::MOVE_INTERMEDIATE:
            state_str = "MOVE_INTERMEDIATE";
            break;
        case Phase::MOVE_TO_END:
            state_str = "MOVE_TO_END";
            break;
        case Phase::OPEN_GRIPPER:
            state_str = "OPEN_GRIPPER";
            break;
        case Phase::DONE:
            state_str = "DONE";
            break;
        case Phase::ERROR:
            state_str = "ERROR";
            break;
        }

        RCLCPP_INFO(node_->get_logger(), "Experiment %d: transitioning to %s phase",
                    experiment_num_, state_str);
    }

    std::pair<double, double> PickAndPlaceFSM::sampleArmScaling() const
    {
        std::pair<double, double> base{0.3, 0.3};
        switch (settings_.motion_profile)
        {
        case MotionProfile::GENTLE:
            base = {0.15, 0.15};
            break;
        case MotionProfile::MODERATE_ACCELERATION:
            base = {0.30, 0.45};
            break;
        case MotionProfile::LATERAL_JERK:
            base = {0.35, 0.65};
            break;
        }
        return getRandomSpeedFactors(base.first, base.second, settings_.randomize_timing);
    }

    std::pair<double, double> PickAndPlaceFSM::sampleHandScaling() const
    {
        std::pair<double, double> base{0.2, 0.2};
        switch (settings_.motion_profile)
        {
        case MotionProfile::GENTLE:
            base = {0.10, 0.10};
            break;
        case MotionProfile::MODERATE_ACCELERATION:
            base = {0.20, 0.25};
            break;
        case MotionProfile::LATERAL_JERK:
            base = {0.25, 0.40};
            break;
        }
        return getRandomSpeedFactors(base.first, base.second, settings_.randomize_timing);
    }

    double PickAndPlaceFSM::computeClosePosition() const
    {
        switch (settings_.grip_force)
        {
        case GripForceLevel::LOW:
            return 0.018;
        case GripForceLevel::NOMINAL:
            return 0.012;
        case GripForceLevel::HIGH:
            return 0.006;
        }
        return 0.012;
    }

    double PickAndPlaceFSM::openPosition() const
    {
        return 0.035;
    }

    double PickAndPlaceFSM::clampGripperPosition(double value)
    {
        return std::clamp(value, 0.0, 0.04);
    }

    bool PickAndPlaceFSM::commandGripperViaAction(double position, double max_effort)
    {
        // Try Franka-specific actions first (real hardware)
        if (franka_move_client_)
        {
            if (!franka_move_client_->wait_for_action_server(std::chrono::seconds(2)))
            {
                RCLCPP_WARN(node_->get_logger(), "Franka gripper action server not available");
                return false;
            }

            auto goal_msg = FrankaMoveAction::Goal();
            goal_msg.width = position;
            goal_msg.speed = 0.1;

            RCLCPP_INFO(node_->get_logger(), "Sending Franka move command: width=%.3f m", position);

            auto send_goal_options = rclcpp_action::Client<FrankaMoveAction>::SendGoalOptions();
            auto goal_handle_future = franka_move_client_->async_send_goal(goal_msg, send_goal_options);

            // Wait for goal acceptance (executor is already spinning)
            if (goal_handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
            {
                RCLCPP_ERROR(node_->get_logger(), "Failed to send Franka move goal");
                return false;
            }

            auto goal_handle = goal_handle_future.get();
            if (!goal_handle)
            {
                RCLCPP_ERROR(node_->get_logger(), "Goal was rejected by Franka gripper");
                return false;
            }

            auto result_future = franka_move_client_->async_get_result(goal_handle);
            result_future.wait();

            auto result = result_future.get();
            bool success = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
            RCLCPP_DEBUG(node_->get_logger(), "Franka move action %s", success ? "succeeded" : "failed");
            return success;
        }
        
        // Fallback to standard GripperCommand (fake hardware with action server)
        if (!gripper_action_client_)
        {
            RCLCPP_WARN(node_->get_logger(), "No gripper action client available");
            return false;
        }

        if (!gripper_action_client_->wait_for_action_server(std::chrono::seconds(2)))
        {
            RCLCPP_ERROR(node_->get_logger(), "Gripper action server not available");
            return false;
        }

        auto goal_msg = GripperCommandAction::Goal();
        goal_msg.command.position = position;
        goal_msg.command.max_effort = max_effort;

        RCLCPP_INFO(node_->get_logger(), "Sending gripper command: position=%.3f, effort=%.1f", 
                    position, max_effort);

        auto send_goal_options = rclcpp_action::Client<GripperCommandAction>::SendGoalOptions();
        
        auto goal_handle_future = gripper_action_client_->async_send_goal(goal_msg, send_goal_options);
        
        // Wait for goal acceptance (executor is already spinning)
        if (goal_handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
        {
            RCLCPP_ERROR(node_->get_logger(), "Failed to send gripper goal");
            return false;
        }

        auto goal_handle = goal_handle_future.get();
        if (!goal_handle)
        {
            RCLCPP_ERROR(node_->get_logger(), "Goal was rejected by gripper action server");
            return false;
        }

        auto result_future = gripper_action_client_->async_get_result(goal_handle);
        result_future.wait();

        auto result = result_future.get();
        bool success = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
        
        RCLCPP_DEBUG(node_->get_logger(), "Gripper action %s", success ? "succeeded" : "failed");
        return success;
    }

    bool PickAndPlaceFSM::commandGripperClose()
    {
        if (use_action_gripper_)
        {
            // Use action interface (real hardware or fake with franka_gripper)
            double target_width = computeClosePosition();
            double max_effort;
            
            switch (settings_.grip_force)
            {
            case GripForceLevel::LOW:
                max_effort = 10.0;
                break;
            case GripForceLevel::HIGH:
                max_effort = 40.0;
                break;
            case GripForceLevel::NOMINAL:
            default:
                max_effort = 20.0;
                break;
            }
            
            // Try Franka grasp action first (real hardware with force control)
            if (franka_grasp_client_)
            {
                if (!franka_grasp_client_->wait_for_action_server(std::chrono::seconds(2)))
                {
                    RCLCPP_WARN(node_->get_logger(), "Franka grasp action server not available");
                    return false;
                }

                auto goal_msg = FrankaGraspAction::Goal();
                goal_msg.width = target_width;
                goal_msg.speed = 0.1;
                goal_msg.force = max_effort;
                goal_msg.epsilon.inner = 0.005;
                goal_msg.epsilon.outer = 0.005;

                RCLCPP_INFO(node_->get_logger(),
                            "Grasping with Franka: %s grip force (width=%.3f m, force=%.1f N)",
                            to_string(settings_.grip_force).c_str(),
                            target_width,
                            max_effort);

                auto send_goal_options = rclcpp_action::Client<FrankaGraspAction>::SendGoalOptions();
                auto goal_handle_future = franka_grasp_client_->async_send_goal(goal_msg, send_goal_options);

                // Wait for goal acceptance (executor is already spinning)
                if (goal_handle_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
                {
                    RCLCPP_ERROR(node_->get_logger(), "Failed to send Franka grasp goal");
                    return false;
                }

                auto goal_handle = goal_handle_future.get();
                if (!goal_handle)
                {
                    RCLCPP_ERROR(node_->get_logger(), "Goal was rejected by Franka gripper");
                    return false;
                }

                auto result_future = franka_grasp_client_->async_get_result(goal_handle);
                result_future.wait();

                auto result = result_future.get();
                bool success = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
                RCLCPP_DEBUG(node_->get_logger(), "Franka grasp action %s", success ? "succeeded" : "failed");
                return success;
            }
            
            // Fallback to generic gripper command
            RCLCPP_INFO(node_->get_logger(),
                        "Closing gripper via action: %s grip force (position=%.3f, effort=%.1f N)",
                        to_string(settings_.grip_force).c_str(),
                        target_width,
                        max_effort);
            
            return commandGripperViaAction(target_width, max_effort);
        }
        else
        {
            // Use MoveIt joint control (Gazebo simulation)
            if (!hand_mgi_)
            {
                return true;
            }

            try
            {
                const auto joint_names = hand_mgi_->getJointNames();
                if (joint_names.empty())
                {
                    RCLCPP_WARN(node_->get_logger(), "Hand group has no joints; skipping close command");
                    return false;
                }

                const double target_position = clampGripperPosition(computeClosePosition());
                std::map<std::string, double> targets;
                for (const auto &joint : joint_names)
                {
                    targets[joint] = target_position;
                }

                hand_mgi_->setJointValueTarget(targets);
                auto [vel, acc] = sampleHandScaling();
                RCLCPP_INFO(node_->get_logger(),
                            "Applying %s grip force (target %.3f m)",
                            to_string(settings_.grip_force).c_str(),
                            target_position);
                if (!planAndExecute(*hand_mgi_, node_, vel, acc))
                {
                    return false;
                }
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node_->get_logger(), "Gripper close threw exception: %s", e.what());
                return false;
            }
            catch (...)
            {
                RCLCPP_WARN(node_->get_logger(), "Gripper close encountered unknown error");
                return false;
            }

            return true;
        }
    }

    bool PickAndPlaceFSM::commandGripperOpen()
    {
        if (use_action_gripper_)
        {
            // Use action interface
            double target_position = openPosition();
            
            RCLCPP_INFO(node_->get_logger(),
                        "Opening gripper via action (position=%.3f)",
                        target_position);
            
            return commandGripperViaAction(target_position, 5.0);  // Low effort for opening
        }
        else
        {
            // Use MoveIt joint control (Gazebo simulation)
            if (!hand_mgi_)
            {
                return true;
            }

            try
            {
                const auto joint_names = hand_mgi_->getJointNames();
                if (joint_names.empty())
                {
                    RCLCPP_WARN(node_->get_logger(), "Hand group has no joints; skipping open command");
                    return false;
                }

                const double target_position = clampGripperPosition(openPosition());
                std::map<std::string, double> targets;
                for (const auto &joint : joint_names)
                {
                    targets[joint] = target_position;
                }

                hand_mgi_->setJointValueTarget(targets);
                auto [vel, acc] = sampleHandScaling();
                RCLCPP_INFO(node_->get_logger(),
                            "Releasing grip to %.3f m",
                            target_position);
                if (!planAndExecute(*hand_mgi_, node_, vel, acc))
                {
                    return false;
                }
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node_->get_logger(), "Gripper open threw exception: %s", e.what());
                return false;
            }
            catch (...)
            {
                RCLCPP_WARN(node_->get_logger(), "Gripper open encountered unknown error");
                return false;
            }

            return true;
        }
    }

    void PickAndPlaceFSM::applyPerturbationIfRequested()
    {
        if (settings_.perturbation != PerturbationMode::LATERAL_NUDGE)
        {
            return;
        }

        try
        {
            const double clamped_force = std::clamp(settings_.perturbation_force_newtons, 2.0, 5.0);
            const double offset = 0.005 + ((clamped_force - 2.0) / 3.0) * 0.010;

            const std::string eef_link = arm_mgi_.getEndEffectorLink();
            geometry_msgs::msg::PoseStamped original_pose = arm_mgi_.getCurrentPose(eef_link);
            geometry_msgs::msg::PoseStamped nudged_pose = original_pose;
            original_pose.header.stamp = node_->now();
            nudged_pose.header.stamp = node_->now();

            nudged_pose.pose.position.y += offset;

            auto [base_vel, base_acc] = sampleArmScaling();
            double push_vel = std::min(base_vel + 0.1, 0.8);
            double push_acc = std::min(base_acc + 0.2, 0.9);

            arm_mgi_.setPoseTarget(nudged_pose);
            if (!planAndExecute(arm_mgi_, node_, push_vel, push_acc))
            {
                RCLCPP_WARN(node_->get_logger(),
                            "Failed to execute lateral nudge (push phase)");
                return;
            }

            arm_mgi_.setPoseTarget(original_pose);
            if (!planAndExecute(arm_mgi_, node_, base_vel, base_acc))
            {
                RCLCPP_WARN(node_->get_logger(),
                            "Failed to retract after lateral nudge");
            }
            else
            {
                RCLCPP_INFO(node_->get_logger(),
                            "Applied lateral nudge of %.1f N (~%.1f mm)",
                            clamped_force,
                            offset * 1000.0);
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Lateral nudge skipped due to error: %s",
                        e.what());
        }
        catch (...)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Lateral nudge skipped due to unknown error");
        }
    }

    bool PickAndPlaceFSM::run()
    {
        RCLCPP_INFO(node_->get_logger(), "=== EXPERIMENT %d ===", experiment_num_);
        std::string perturbation_desc = to_string(settings_.perturbation);
        if (settings_.perturbation == PerturbationMode::LATERAL_NUDGE)
        {
            perturbation_desc += " (" +
                                 std::to_string(std::clamp(settings_.perturbation_force_newtons, 2.0, 5.0)) +
                                 " N)";
        }

        RCLCPP_INFO(node_->get_logger(),
                    "Configuration: grip=%s, motion=%s, perturbation=%s",
                    to_string(settings_.grip_force).c_str(),
                    to_string(settings_.motion_profile).c_str(),
                    perturbation_desc.c_str());
        logStateEntry(current_phase_);
        while (true)
        {
            if (step())
            {
                return current_phase_ == Phase::DONE;
            }
        }
    }

    bool PickAndPlaceFSM::step()
    {
        switch (current_phase_)
        {
        case Phase::MOVE_TO_START:
        {
            RCLCPP_INFO(node_->get_logger(),
                        "Experiment %d: moving to start pose (%.3f, %.3f, %.3f)",
                        experiment_num_,
                        start_pose_.pose.position.x,
                        start_pose_.pose.position.y,
                        start_pose_.pose.position.z);
            start_pose_.header.stamp = node_->now();
            auto [vel, acc] = sampleArmScaling();
            arm_mgi_.setPoseTarget(start_pose_);
            if (planAndExecute(arm_mgi_, node_, vel, acc))
            {
                current_phase_ = Phase::CLOSE_GRIPPER;
                logStateEntry(current_phase_);
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Experiment %d: failed to reach start pose",
                             experiment_num_);
                current_phase_ = Phase::ERROR;
                logStateEntry(current_phase_);
            }
            break;
        }
        case Phase::CLOSE_GRIPPER:
        {
            if (hand_mgi_)
            {
                if (!commandGripperClose())
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Experiment %d: gripper close failed, continuing",
                                experiment_num_);
                }
                else
                {
                    // Ensure gripper motion settles before starting the lift
                    if (post_gripper_close_delay_sec_ > 0.0)
                    {
                        RCLCPP_INFO(node_->get_logger(),
                                    "Waiting %.2f s after gripper close",
                                    post_gripper_close_delay_sec_);
                        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::duration<double>(post_gripper_close_delay_sec_)));
                    }
                }
            }
            else
            {
                RCLCPP_INFO(node_->get_logger(),
                            "Experiment %d: no gripper group configured; skipping close",
                            experiment_num_);
            }

            applyPerturbationIfRequested();

            current_phase_ = Phase::LIFT;
            logStateEntry(current_phase_);
            break;
        }
        case Phase::LIFT:
        {
            RCLCPP_INFO(node_->get_logger(), "Experiment %d: lifting", experiment_num_);
            lift_pose_.header.stamp = node_->now();
            auto [vel, acc] = sampleArmScaling();
            arm_mgi_.setPoseTarget(lift_pose_);
            if (planAndExecute(arm_mgi_, node_, vel, acc))
            {
                current_phase_ = Phase::MOVE_INTERMEDIATE;
                logStateEntry(current_phase_);
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Experiment %d: failed to lift object",
                             experiment_num_);
                current_phase_ = Phase::ERROR;
                logStateEntry(current_phase_);
            }
            break;
        }
        case Phase::MOVE_INTERMEDIATE:
        {
            if (!intermediate_attempted_)
            {
                intermediate_attempted_ = true;
                RCLCPP_INFO(node_->get_logger(),
                            "Experiment %d: moving to intermediate pose", experiment_num_);
                intermediate_pose_.header.stamp = node_->now();
                auto [vel, acc] = sampleArmScaling();
                arm_mgi_.setPoseTarget(intermediate_pose_);
                if (!planAndExecute(arm_mgi_, node_, vel, acc))
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Experiment %d: intermediate pose failed, attempting direct move",
                                experiment_num_);
                }
            }

            current_phase_ = Phase::MOVE_TO_END;
            logStateEntry(current_phase_);
            break;
        }
        case Phase::MOVE_TO_END:
        {
            RCLCPP_INFO(node_->get_logger(),
                        "Experiment %d: moving to end pose (%.3f, %.3f, %.3f)",
                        experiment_num_,
                        end_pose_.pose.position.x,
                        end_pose_.pose.position.y,
                        end_pose_.pose.position.z);
            end_pose_.header.stamp = node_->now();
            auto [vel, acc] = sampleArmScaling();
            arm_mgi_.setPoseTarget(end_pose_);
            if (planAndExecute(arm_mgi_, node_, vel, acc))
            {
                current_phase_ = Phase::OPEN_GRIPPER;
                logStateEntry(current_phase_);
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Experiment %d: failed to reach end pose",
                             experiment_num_);
                current_phase_ = Phase::ERROR;
                logStateEntry(current_phase_);
            }
            break;
        }
        case Phase::OPEN_GRIPPER:
        {
            if (hand_mgi_)
            {
                if (!commandGripperOpen())
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "Experiment %d: gripper open failed, continuing",
                                experiment_num_);
                }
            }
            else
            {
                RCLCPP_INFO(node_->get_logger(),
                            "Experiment %d: no gripper group configured; skipping open",
                            experiment_num_);
            }

            RCLCPP_INFO(node_->get_logger(), "Experiment %d completed", experiment_num_);
            current_phase_ = Phase::DONE;
            logStateEntry(current_phase_);
            break;
        }
        case Phase::DONE:
        case Phase::ERROR:
            return true;
        }

        return current_phase_ == Phase::DONE || current_phase_ == Phase::ERROR;
    }
}
