 #include "lxv_bringup/moveit_helpers.hpp"
#include <vector>

namespace pick_and_place
{
    bool planAndExecute(moveit::planning_interface::MoveGroupInterface &mgi,
                       rclcpp::Node::SharedPtr node,
                       double vel_factor,
                       double acc_factor)
    {
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        RCLCPP_INFO(node->get_logger(), "Starting motion planning (vel=%.2f, acc=%.2f)...", 
                    vel_factor, acc_factor);

        // Set variable speed and acceleration
        mgi.setMaxVelocityScalingFactor(vel_factor);
        mgi.setMaxAccelerationScalingFactor(acc_factor);

        // Set planning attempts and time
        mgi.setPlanningTime(10.0);
        mgi.setNumPlanningAttempts(5);

        bool planned = (mgi.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

        if (!planned)
        {
            RCLCPP_ERROR(node->get_logger(), "Planning failed.");
            return false;
        }

        RCLCPP_INFO(node->get_logger(), "Planning succeeded. Executing motion...");
        bool executed = (mgi.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        if (!executed)
        {
            RCLCPP_ERROR(node->get_logger(), "Execution failed.");
            return false;
        }

        RCLCPP_INFO(node->get_logger(), "Motion complete.");
        return true;
    }

    bool moveToSafePosition(moveit::planning_interface::MoveGroupInterface &mgi, 
                           rclcpp::Node::SharedPtr node)
    {
        RCLCPP_INFO(node->get_logger(), "Moving to safe home position");

        // First, try to use current state as start and allow replanning
        mgi.setStartStateToCurrentState();
        
        // Increase planning attempts and time for difficult scenarios
        mgi.setPlanningTime(15.0);
        mgi.setNumPlanningAttempts(10);

        // Try to use a predefined named target first
        try
        {
            mgi.setNamedTarget("ready"); // or "home" - common named targets
            if (planAndExecute(mgi, node, 0.3, 0.3))
            {
                return true;
            }
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN(node->get_logger(), "Named target 'ready' not available: %s", e.what());
        }

        // If named target fails, try joint space target
        std::vector<double> safe_joint_values = {0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785};
        mgi.setJointValueTarget(safe_joint_values);

        // Try normal planning first
        if (planAndExecute(mgi, node, 0.3, 0.3))
        {
            return true;
        }

        // If that fails, the robot might be at joint limits
        // Try with more relaxed constraints
        RCLCPP_WARN(node->get_logger(), "Initial planning failed, trying with relaxed constraints...");
        
        // Allow more planning time and attempts
        mgi.setPlanningTime(20.0);
        mgi.setNumPlanningAttempts(20);
        
        // Set a slightly different intermediate target to help escape limits
        std::vector<double> intermediate_joint_values = {0.0, -0.5, 0.0, -2.0, 0.0, 1.3, 0.5};
        mgi.setJointValueTarget(intermediate_joint_values);
        
        if (planAndExecute(mgi, node, 0.2, 0.2))
        {
            // Now try reaching the final safe position
            mgi.setJointValueTarget(safe_joint_values);
            return planAndExecute(mgi, node, 0.3, 0.3);
        }

        RCLCPP_ERROR(node->get_logger(), "Could not plan to safe position even with relaxed constraints");
        return false;
    }
}
