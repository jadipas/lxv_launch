#include "lxv_bringup/string_utils.hpp"
#include <algorithm>
#include <cctype>

namespace pick_and_place
{
    std::string to_string(GripForceLevel level)
    {
        switch (level)
        {
        case GripForceLevel::LOW:
            return "low";
        case GripForceLevel::NOMINAL:
            return "nominal";
        case GripForceLevel::HIGH:
            return "high";
        }
        return "unknown";
    }

    std::string to_string(MotionProfile profile)
    {
        switch (profile)
        {
        case MotionProfile::GENTLE:
            return "gentle";
        case MotionProfile::MODERATE_ACCELERATION:
            return "moderate-acceleration";
        case MotionProfile::LATERAL_JERK:
            return "lateral-jerk";
        }
        return "unknown";
    }

    std::string to_string(PerturbationMode mode)
    {
        switch (mode)
        {
        case PerturbationMode::NONE:
            return "none";
        case PerturbationMode::LATERAL_NUDGE:
            return "lateral-nudge";
        }
        return "unknown";
    }

    std::string normalize(const std::string &input)
    {
        std::string output = input;
        std::transform(output.begin(), output.end(), output.begin(),
                       [](unsigned char c)
                       { return static_cast<char>(std::tolower(c)); });
        std::replace(output.begin(), output.end(), ' ', '-');
        std::replace(output.begin(), output.end(), '_', '-');
        return output;
    }

    GripForceLevel parseGripForce(const std::string &value, const rclcpp::Logger &logger)
    {
        const std::string normalized = normalize(value);
        if (normalized == "low" || normalized == "soft")
        {
            return GripForceLevel::LOW;
        }
        if (normalized == "high" || normalized == "strong")
        {
            return GripForceLevel::HIGH;
        }
        if (normalized == "nominal" || normalized == "medium" || normalized == "default")
        {
            return GripForceLevel::NOMINAL;
        }

        RCLCPP_WARN(logger, "Unknown grip force '%s'; defaulting to nominal", value.c_str());
        return GripForceLevel::NOMINAL;
    }

    MotionProfile parseMotionProfile(const std::string &value, const rclcpp::Logger &logger)
    {
        const std::string normalized = normalize(value);
        if (normalized == "gentle" || normalized == "slow")
        {
            return MotionProfile::GENTLE;
        }
        if (normalized == "moderate" || normalized == "moderate-acceleration" || normalized == "moderate_acceleration")
        {
            return MotionProfile::MODERATE_ACCELERATION;
        }
        if (normalized == "lateral-jerk" || normalized == "lateral_jerk" || normalized == "jerk")
        {
            return MotionProfile::LATERAL_JERK;
        }

        RCLCPP_WARN(logger, "Unknown motion profile '%s'; defaulting to moderate acceleration", value.c_str());
        return MotionProfile::MODERATE_ACCELERATION;
    }

    PerturbationMode parsePerturbationMode(const std::string &value, const rclcpp::Logger &logger)
    {
        const std::string normalized = normalize(value);
        if (normalized == "none" || normalized == "off" || normalized == "false")
        {
            return PerturbationMode::NONE;
        }
        if (normalized == "nudge" || normalized == "lateral" || normalized == "lateral-nudge" || normalized == "lateral_nudge")
        {
            return PerturbationMode::LATERAL_NUDGE;
        }

        RCLCPP_WARN(logger, "Unknown perturbation mode '%s'; defaulting to none", value.c_str());
        return PerturbationMode::NONE;
    }
}
