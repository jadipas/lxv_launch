#pragma once

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

namespace pick_and_place
{
    // Utility to fetch a parameter that may have been injected from the launch file.
    // If the parameter already exists (e.g., provided via `ros2 launch` overrides),
    // the existing value is returned. Otherwise the parameter is declared with the
    // supplied default and that default is returned.
    template <typename T>
    T getOrDeclareParameter(const rclcpp::Node::SharedPtr &node, 
                           const std::string &name, 
                           const T &default_value)
    {
        T value = default_value;
        if (node->has_parameter(name))
        {
            node->get_parameter(name, value);
        }
        else
        {
            value = node->declare_parameter<T>(name, default_value);
        }
        return value;
    }

    // Plan and execute a motion with variable speed/acceleration
    bool planAndExecute(moveit::planning_interface::MoveGroupInterface &mgi,
                       rclcpp::Node::SharedPtr node,
                       double vel_factor,
                       double acc_factor);

    // Move robot to a safe home position
    bool moveToSafePosition(moveit::planning_interface::MoveGroupInterface &mgi, 
                           rclcpp::Node::SharedPtr node);
}
