#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <chrono>
#include <string>
#include <thread>
#include <vector>

namespace pick_and_place
{
    class TrajectoryPlannerNode : public rclcpp::Node
    {
    public:
        explicit TrajectoryPlannerNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("trajectory_planner", options)
        {
            arm_id_ = getOrDeclareParam("arm_id", std::string("fr3"));
            const std::string default_arm_group = arm_id_.empty() ? std::string("fer_arm") : arm_id_ + "_arm";
            arm_group_ = getOrDeclareParam("arm_group", default_arm_group);
            const std::string default_eef_link = arm_id_.empty() ? std::string("fer_link8") : arm_id_ + "_link8";
            eef_link_ = getOrDeclareParam("eef_link", default_eef_link);
            world_frame_ = getOrDeclareParam("world_frame", std::string("world"));

            pick_position_ = getOrDeclareParam("pick_position", std::vector<double>{0.4, -0.2, 0.45});
            place_position_ = getOrDeclareParam("place_position", std::vector<double>{0.4, 0.2, 0.45});
            pose_orientation_ = getOrDeclareParam("pose_orientation", std::vector<double>{1.0, 0.0, 0.0, 0.0});
            approach_offset_ = getOrDeclareParam("approach_offset", 0.12);
            lift_offset_ = getOrDeclareParam("lift_offset", 0.12);
            eef_step_ = getOrDeclareParam("eef_step", 0.01);
            jump_threshold_ = getOrDeclareParam("jump_threshold", 0.0);
            min_cartesian_fraction_ = getOrDeclareParam("min_cartesian_fraction", 0.7);

            trajectory_topic_ = getOrDeclareParam("trajectory_topic", std::string("/command_estimator/trajectory"));

            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            trajectory_pub_ = create_publisher<moveit_msgs::msg::RobotTrajectory>(trajectory_topic_, latched_qos);
        }

        bool initialize()
        {
            RCLCPP_INFO(get_logger(), "Waiting for MoveIt to initialize...");
            rclcpp::sleep_for(std::chrono::seconds(3));

            move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), arm_group_);
            if (!eef_link_.empty())
            {
                move_group_->setEndEffectorLink(eef_link_);
            }
            move_group_->setPoseReferenceFrame(world_frame_);
            move_group_->setPlanningTime(5.0);

            if (!planPickAndPlace())
            {
                RCLCPP_ERROR(get_logger(), "Failed to plan pick-and-place trajectory");
                return false;
            }

            return true;
        }

    private:
        template <typename T>
        T getOrDeclareParam(const std::string &name, const T &default_value)
        {
            T value = default_value;
            if (has_parameter(name))
            {
                get_parameter(name, value);
            }
            else
            {
                value = declare_parameter<T>(name, default_value);
            }
            return value;
        }

        geometry_msgs::msg::Pose makePose(const std::vector<double> &position,
                                          const std::vector<double> &orientation) const
        {
            geometry_msgs::msg::Pose pose;
            pose.position.x = position[0];
            pose.position.y = position[1];
            pose.position.z = position[2];
            pose.orientation.x = orientation[0];
            pose.orientation.y = orientation[1];
            pose.orientation.z = orientation[2];
            pose.orientation.w = orientation[3];
            return pose;
        }

        bool planPickAndPlace()
        {
            if (pick_position_.size() != 3 || place_position_.size() != 3 || pose_orientation_.size() != 4)
            {
                RCLCPP_ERROR(get_logger(), "Pick/place position or orientation parameters have invalid size");
                return false;
            }

            std::vector<geometry_msgs::msg::Pose> waypoints;
            geometry_msgs::msg::Pose pre_pick = makePose(pick_position_, pose_orientation_);
            pre_pick.position.z += approach_offset_;
            geometry_msgs::msg::Pose pick_pose = makePose(pick_position_, pose_orientation_);
            geometry_msgs::msg::Pose lift_pose = makePose(pick_position_, pose_orientation_);
            lift_pose.position.z += lift_offset_;

            geometry_msgs::msg::Pose pre_place = makePose(place_position_, pose_orientation_);
            pre_place.position.z += approach_offset_;
            geometry_msgs::msg::Pose place_pose = makePose(place_position_, pose_orientation_);
            geometry_msgs::msg::Pose retreat_pose = makePose(place_position_, pose_orientation_);
            retreat_pose.position.z += lift_offset_;

            waypoints.push_back(pre_pick);
            waypoints.push_back(pick_pose);
            waypoints.push_back(lift_pose);
            waypoints.push_back(pre_place);
            waypoints.push_back(place_pose);
            waypoints.push_back(retreat_pose);

            move_group_->setStartStateToCurrentState();

            moveit_msgs::msg::RobotTrajectory trajectory;
            const double fraction = move_group_->computeCartesianPath(
                waypoints, eef_step_, trajectory, true);

            RCLCPP_INFO(get_logger(), "Cartesian path fraction: %.3f", fraction);
            if (fraction < min_cartesian_fraction_)
            {
                RCLCPP_WARN(get_logger(), "Cartesian path fraction below threshold (%.2f)", min_cartesian_fraction_);
            }

            if (trajectory.joint_trajectory.points.empty())
            {
                RCLCPP_ERROR(get_logger(), "Cartesian path resulted in empty trajectory");
                return false;
            }

            trajectory_pub_->publish(trajectory);
            RCLCPP_INFO(get_logger(), "Published trajectory with %zu points",
                        trajectory.joint_trajectory.points.size());
            return true;
        }

        std::string arm_id_;
        std::string arm_group_;
        std::string eef_link_;
        std::string world_frame_;

        std::vector<double> pick_position_;
        std::vector<double> place_position_;
        std::vector<double> pose_orientation_;
        double approach_offset_ = 0.12;
        double lift_offset_ = 0.12;
        double eef_step_ = 0.01;
        double jump_threshold_ = 0.0;
        double min_cartesian_fraction_ = 0.7;

        std::string trajectory_topic_;

        std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
        rclcpp::Publisher<moveit_msgs::msg::RobotTrajectory>::SharedPtr trajectory_pub_;
    };
}  // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions opts;
    opts.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<pick_and_place::TrajectoryPlannerNode>(opts);

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    std::thread spinner([executor]() { executor->spin(); });

    const bool initialized = node->initialize();
    if (!initialized)
    {
        RCLCPP_ERROR(node->get_logger(), "Trajectory planner node failed to initialize");
        rclcpp::shutdown();
    }

    spinner.join();
    return 0;
}
