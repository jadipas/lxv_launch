#pragma once

#include <vector>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

namespace pick_and_place
{
    struct CsvTrajectory
    {
        std::string id;
        std::vector<geometry_msgs::msg::Pose> poses; // Only pose (position + quaternion)
    };

    /**
     * Load trajectories from a CSV file whose header is expected to contain at least:
     *   trajectory,sample_idx,t,x,y,z,roll,pitch,yaw,qw,qx,qy,qz
     * Each unique value in column `trajectory` defines a trajectory; samples are assumed
     * to be ordered already. Orientation columns qw,qx,qy,qz are used (quaternion).
     * A stride > 1 will subsample the trajectory (keep every `stride`-th pose, always keep first and last).
     */
    std::vector<CsvTrajectory> loadCsvTrajectories(const std::string &csv_path,
                                                   const std::string &frame_id,
                                                   rclcpp::Node::SharedPtr node,
                                                   int stride = 1);

    /** 
     * Execute a trajectory by iterating through its poses and planning each pose target individually. 
     * NOTE: This is SLOW and JERKY for dense trajectories. Use executeCartesianTrajectory() instead. 
     */
    bool executePoseSequence(moveit::planning_interface::MoveGroupInterface &mgi,
                            rclcpp::Node::SharedPtr node,
                            const std::vector<geometry_msgs::msg::Pose> &poses,
                            double vel_scale,
                            double acc_scale);

    /** 
     * Execute a trajectory using cartesian path planning for smooth, continuous motion.
     * This is MUCH better for dense trajectories - plans the entire path as one smooth trajectory. 
     */
    bool executeCartesianTrajectory(moveit::planning_interface::MoveGroupInterface &mgi,
                                   rclcpp::Node::SharedPtr node,
                                   const std::vector<geometry_msgs::msg::Pose> &poses,
                                   double vel_scale,
                                   double acc_scale,
                                   double eef_step = 0.01,
                                   bool fallback_to_individual = true);
}
