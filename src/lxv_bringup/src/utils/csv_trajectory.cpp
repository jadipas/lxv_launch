#include "lxv_bringup/csv_trajectory.hpp"
#include "lxv_bringup/moveit_helpers.hpp"
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

namespace pick_and_place
{
    std::vector<CsvTrajectory> loadCsvTrajectories(const std::string &csv_path,
                                                   const std::string &frame_id,
                                                   rclcpp::Node::SharedPtr node,
                                                   int stride)
    {
        std::vector<CsvTrajectory> result;
        std::ifstream ifs(csv_path);
        if (!ifs.is_open())
        {
            RCLCPP_ERROR(node->get_logger(), "Failed to open CSV trajectory file: %s", csv_path.c_str());
            return result;
        }

        std::string header;
        if (!std::getline(ifs, header))
        {
            RCLCPP_ERROR(node->get_logger(), "CSV file empty: %s", csv_path.c_str());
            return result;
        }

        // First pass: load ALL data
        std::unordered_map<std::string, std::vector<geometry_msgs::msg::Pose>> all_poses;
        std::vector<std::string> trajectory_order; // To preserve order
        
        std::string line;
        size_t line_no = 1;
        while (std::getline(ifs, line))
        {
            ++line_no;
            if (line.empty())
                continue;

            std::stringstream ss(line);
            std::string token;
            std::vector<std::string> tokens;
            while (std::getline(ss, token, ','))
                tokens.push_back(token);

            // Expect at least 13 columns
            if (tokens.size() < 13)
            {
                RCLCPP_WARN(node->get_logger(), 
                           "Line %zu malformed (expected >=13 columns, got %zu); skipping", 
                           line_no, tokens.size());
                continue;
            }

            const std::string &traj_id = tokens[0];
            try
            {
                double x = std::stod(tokens[3]);
                double y = std::stod(tokens[4]);
                double z = std::stod(tokens[5]);
                double qw = std::stod(tokens[9]);
                double qx = std::stod(tokens[10]);
                double qy = std::stod(tokens[11]);
                double qz = std::stod(tokens[12]);

                geometry_msgs::msg::Pose pose;
                pose.position.x = x;
                pose.position.y = y;
                pose.position.z = z;
                pose.orientation.x = qx;
                pose.orientation.y = qy;
                pose.orientation.z = qz;
                pose.orientation.w = qw;

                if (all_poses.find(traj_id) == all_poses.end())
                {
                    trajectory_order.push_back(traj_id);
                }
                all_poses[traj_id].push_back(pose);
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node->get_logger(), "Line %zu parse error: %s", line_no, e.what());
                continue;
            }
        }

        // Second pass: apply stride and create result
        for (const auto &traj_id : trajectory_order)
        {
            const auto &poses = all_poses[traj_id];
            CsvTrajectory ct;
            ct.id = traj_id;
            
            if (stride <= 1)
            {
                // No subsampling
                ct.poses = poses;
            }
            else
            {
                // Subsample: keep first, every stride-th, and last
                if (!poses.empty())
                {
                    ct.poses.push_back(poses[0]); // Always keep first
                    
                    // Keep every stride-th pose (but skip first since we already added it)
                    for (size_t i = stride; i < poses.size() - 1; i += stride)
                    {
                        ct.poses.push_back(poses[i]);
                    }
                    
                    // Always keep last (if different from first)
                    if (poses.size() > 1)
                    {
                        ct.poses.push_back(poses.back());
                    }
                }
            }
            
            result.push_back(ct);
        }
        
        RCLCPP_INFO(node->get_logger(), "Loaded %zu trajectories from %s (stride=%d)", 
                    result.size(), csv_path.c_str(), stride);
        for (const auto &t : result)
        {
            RCLCPP_INFO(node->get_logger(), "  Trajectory %s: %zu poses (after subsampling)", 
                       t.id.c_str(), t.poses.size());
        }
        return result;
    }

    bool executePoseSequence(moveit::planning_interface::MoveGroupInterface &mgi,
                            rclcpp::Node::SharedPtr node,
                            const std::vector<geometry_msgs::msg::Pose> &poses,
                            double vel_scale,
                            double acc_scale)
    {
        if (poses.empty())
        {
            RCLCPP_WARN(node->get_logger(), "executePoseSequence received empty pose list");
            return true;
        }
        
        RCLCPP_WARN(node->get_logger(), 
                   "Using point-by-point execution for %zu waypoints. This will be slow and jerky. "
                   "Consider using executeCartesianTrajectory() for smoother motion.", 
                   poses.size());
        
        size_t count = 0;
        for (const auto &p : poses)
        {
            ++count;
            geometry_msgs::msg::PoseStamped ps;
            ps.header.stamp = node->now();
            ps.header.frame_id = mgi.getPoseReferenceFrame();
            ps.pose = p;
            mgi.setPoseTarget(ps);
            if (!planAndExecute(mgi, node, vel_scale, acc_scale))
            {
                RCLCPP_ERROR(node->get_logger(), "Failed at pose %zu/%zu in trajectory", 
                            count, poses.size());
                return false;
            }
            
            // Log progress periodically
            if (count % 10 == 0 || count == poses.size())
            {
                RCLCPP_INFO(node->get_logger(), "Progress: %zu/%zu waypoints completed", 
                           count, poses.size());
            }
        }
        return true;
    }

    bool executeCartesianTrajectory(moveit::planning_interface::MoveGroupInterface &mgi,
                                   rclcpp::Node::SharedPtr node,
                                   const std::vector<geometry_msgs::msg::Pose> &poses,
                                   double vel_scale,
                                   double acc_scale,
                                   double eef_step,
                                   bool fallback_to_individual)
    {
        if (poses.empty())
        {
            RCLCPP_WARN(node->get_logger(), "executeCartesianTrajectory received empty pose list");
            return true;
        }

        RCLCPP_INFO(node->get_logger(), 
                   "Planning cartesian trajectory with %zu waypoints (eef_step=%.3fm)...",
                   poses.size(), eef_step);
        
        // Log first and last poses for verification
        RCLCPP_INFO(node->get_logger(), 
                   "  First pose: (%.3f, %.3f, %.3f)",
                   poses.front().position.x, poses.front().position.y, poses.front().position.z);
        RCLCPP_INFO(node->get_logger(), 
                   "  Last pose:  (%.3f, %.3f, %.3f)",
                   poses.back().position.x, poses.back().position.y, poses.back().position.z);

        // Compute cartesian path (single planning operation for entire trajectory)
        moveit_msgs::msg::RobotTrajectory trajectory;
        
        // Note: In ROS 2 Jazzy, jump_threshold parameter is deprecated
        double fraction = mgi.computeCartesianPath(
            poses,
            eef_step,
            trajectory
        );

        RCLCPP_INFO(node->get_logger(), 
                   "Cartesian path planning achieved %.1f%% of the trajectory", 
                   fraction * 100.0);
        
        RCLCPP_INFO(node->get_logger(),
                   "  Trajectory has %zu joint points",
                   trajectory.joint_trajectory.points.size());

        // Check if we achieved a good enough fraction of the path
        if (fraction < 0.90)  // Less than 90% planned
        {
            RCLCPP_WARN(node->get_logger(), 
                       "Cartesian planning only achieved %.1f%% - some poses may be unreachable", 
                       fraction * 100.0);
            
            if (fallback_to_individual && fraction < 0.5)
            {
                RCLCPP_ERROR(node->get_logger(), 
                           "Cartesian planning failed (<50%%). Falling back to individual pose planning...");
                return executePoseSequence(mgi, node, poses, vel_scale, acc_scale);
            }
        }

        if (trajectory.joint_trajectory.points.empty())
        {
            RCLCPP_ERROR(node->get_logger(), "Cartesian path resulted in empty trajectory");
            if (fallback_to_individual)
            {
                RCLCPP_WARN(node->get_logger(), "Falling back to individual pose planning...");
                return executePoseSequence(mgi, node, poses, vel_scale, acc_scale);
            }
            return false;
        }

        // Apply time parameterization for velocity/acceleration limits
        RCLCPP_INFO(node->get_logger(), "Applying time parameterization...");
        
        // Create plan with the trajectory
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        plan.trajectory = trajectory;
        
        // Apply velocity and acceleration scaling
        mgi.setMaxVelocityScalingFactor(vel_scale);
        mgi.setMaxAccelerationScalingFactor(acc_scale);
        
        // Execute the smooth trajectory
        RCLCPP_INFO(node->get_logger(), "Executing cartesian trajectory with %zu joint points...",
                   trajectory.joint_trajectory.points.size());
        bool success = (mgi.execute(plan) == moveit::core::MoveItErrorCode::SUCCESS);
        
        if (success)
        {
            RCLCPP_INFO(node->get_logger(), 
                       "✓ Successfully executed cartesian trajectory with %zu waypoints (%zu joint points)", 
                       poses.size(), trajectory.joint_trajectory.points.size());
        }
        else
        {
            RCLCPP_ERROR(node->get_logger(), "Failed to execute cartesian trajectory");
            if (fallback_to_individual)
            {
                RCLCPP_WARN(node->get_logger(), "Falling back to individual pose planning...");
                return executePoseSequence(mgi, node, poses, vel_scale, acc_scale);
            }
        }
        
        return success;
    }
}
