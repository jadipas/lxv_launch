#pragma once

#include <vector>
#include <utility>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

namespace pick_and_place
{
    // Generate random perturbations for orientation (top-down: only yaw)
    std::vector<double> perturbOrientation(const std::vector<double> &base_orientation, 
                                          double max_perturbation = 0.1);

    // Generate random speed/acceleration scaling factors
    std::pair<double, double> getRandomSpeedFactors(double base_vel, 
                                                    double base_acc, 
                                                    bool randomize);

    // Create a pose with optional random orientation perturbation
    geometry_msgs::msg::PoseStamped createPose(const std::vector<double> &position,
                                               const std::vector<double> &orientation,
                                               const std::string &frame_id,
                                               rclcpp::Node::SharedPtr node);
}
