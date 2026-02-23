#include "lxv_bringup/pose_utils.hpp"
#include <random>
#include <cmath>

namespace pick_and_place
{
    // Enable/disable random perturbations (global flag)
    const bool RANDOM_PERTURB = false;

    // Random number generator
    static std::random_device rd;
    static std::mt19937 gen(rd());

    std::vector<double> perturbOrientation(const std::vector<double> &base_orientation, 
                                          double max_perturbation)
    {
        if (!RANDOM_PERTURB)
        {
            return base_orientation;
        }
        // Only perturb yaw for top-down grasp
        std::uniform_real_distribution<> dis(-max_perturbation, max_perturbation);
        double delta_yaw = dis(gen);
        // For [1,0,0,0] (180deg about X), yaw perturbation is:
        // q = [cos(yaw/2), 0, 0, sin(yaw/2)] * [1,0,0,0] = [cos(yaw/2), 0, 0, -sin(yaw/2)]
        double half_yaw = delta_yaw / 2.0;
        std::vector<double> perturbed = {cos(half_yaw), 0.0, 0.0, -sin(half_yaw)};
        return perturbed;
    }

    std::pair<double, double> getRandomSpeedFactors(double base_vel, 
                                                    double base_acc, 
                                                    bool randomize)
    {
        if (!randomize)
        {
            return {base_vel, base_acc};
        }

        std::uniform_real_distribution<> vel_dis(base_vel * 0.7, base_vel * 1.3); // ±30% variation
        std::uniform_real_distribution<> acc_dis(base_acc * 0.7, base_acc * 1.3); // ±30% variation

        return {vel_dis(gen), acc_dis(gen)};
    }

    geometry_msgs::msg::PoseStamped createPose(const std::vector<double> &position,
                                               const std::vector<double> &orientation,
                                               const std::string &frame_id,
                                               rclcpp::Node::SharedPtr node)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = node->now();
        pose.header.frame_id = frame_id;
        pose.pose.position.x = position[0];
        pose.pose.position.y = position[1];
        pose.pose.position.z = position[2];

        auto perturbed_orientation = perturbOrientation(orientation);
        pose.pose.orientation.x = perturbed_orientation[0];
        pose.pose.orientation.y = perturbed_orientation[1];
        pose.pose.orientation.z = perturbed_orientation[2];
        pose.pose.orientation.w = perturbed_orientation[3];

        return pose;
    }
}
