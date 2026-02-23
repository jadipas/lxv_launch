#pragma once

#include <string>
#include <rclcpp/rclcpp.hpp>
#include "lxv_bringup/experiment_types.hpp"

namespace pick_and_place
{
    // Convert enum values to strings
    std::string to_string(GripForceLevel level);
    std::string to_string(MotionProfile profile);
    std::string to_string(PerturbationMode mode);

    // Normalize string input (lowercase, replace spaces/underscores with hyphens)
    std::string normalize(const std::string &input);

    // Parse string values into enum types
    GripForceLevel parseGripForce(const std::string &value, const rclcpp::Logger &logger);
    MotionProfile parseMotionProfile(const std::string &value, const rclcpp::Logger &logger);
    PerturbationMode parsePerturbationMode(const std::string &value, const rclcpp::Logger &logger);
}
