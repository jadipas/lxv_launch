#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

// MoveIt
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

class RobotStateModelPublisher : public rclcpp::Node
{
public:
  RobotStateModelPublisher()
    : Node("robot_state_model_publisher")
  {
    RCLCPP_INFO(get_logger(), "RobotStateModelPublisher Constructor");
  }

  std::shared_ptr<rclcpp::Node> init() {

    RCLCPP_INFO(get_logger(), "Initializing RobotModelLoader");

    robot_model_loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(
        shared_from_this());
    kinematic_model_ = robot_model_loader_->getModel();

    if (!kinematic_model_)
    {
      RCLCPP_ERROR(get_logger(), "Failed to load robot model");
      rclcpp::shutdown();
      return nullptr;
    }

    kinematic_state_ = std::make_shared<moveit::core::RobotState>(kinematic_model_);
    kinematic_state_->setToDefaultValues();
    // joint_model_group_ = kinematic_model_->getJointModelGroup("fer_arm");
    // joint_model_group_ = kinematic_model_->getJointModelGroup("fr3_manipulator");
    joint_model_group_ = kinematic_model_->getJointModelGroup("fer_manipulator");

    if (!joint_model_group_)
    {
      RCLCPP_ERROR(get_logger(), "Failed to get joint model group");
      rclcpp::shutdown();
      return nullptr;
    }

    joint_names_ = joint_model_group_->getVariableNames();

    // Publishers
    ee_pose_pub_ = create_publisher<geometry_msgs::msg::Pose>("ee_pose", 10);
    jacobian_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("jacobian", 10);

    // Subscriber
    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      std::bind(&RobotStateModelPublisher::jointStateCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "RobotModelLoader initialized");
    return shared_from_this();
  }

private:
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // // Update joint positions
    // if (msg->name.size() != joint_names_.size())
    // {

    // RCLCPP_INFO(get_logger(), "Joint names:");
    // for (const auto& joint_name : joint_names_)
    // {
    //   RCLCPP_INFO(get_logger(), "  %s", joint_name.c_str());
    // }

    // RCLCPP_INFO(get_logger(), "Received joint names:");
    // for (const auto& joint_name : msg->name)
    // {
    //   RCLCPP_INFO(get_logger(), "  %s", joint_name.c_str());
    // }
    //   RCLCPP_WARN(get_logger(), "JointState message does not match the expected number of joints");
    //   return;
    // }

    std::vector<double> joint_values(joint_names_.size(), 0.0);
    for (size_t i = 0; i < joint_names_.size(); ++i)
    {
      auto it = std::find(msg->name.begin(), msg->name.end(), joint_names_[i]);
      if (it != msg->name.end())
      {
        size_t index = std::distance(msg->name.begin(), it);
        joint_values[i] = msg->position[index];
      }
    }

    kinematic_state_->setJointGroupPositions(joint_model_group_, joint_values);

    // Forward Kinematics
    const Eigen::Isometry3d& end_effector_state = kinematic_state_->getGlobalLinkTransform(joint_model_group_->getLinkModelNames().back());
    publishEndEffectorPose(end_effector_state);

    // Jacobian
    Eigen::Vector3d reference_point_position(0.0, 0.0, 0.0);
    Eigen::MatrixXd jacobian;
    kinematic_state_->getJacobian(joint_model_group_,
                                   kinematic_state_->getLinkModel(joint_model_group_->getLinkModelNames().back()),
                                   reference_point_position, jacobian);
    publishJacobian(jacobian);
  }

  void publishEndEffectorPose(const Eigen::Isometry3d& pose)
  {
    auto msg = geometry_msgs::msg::Pose();
    msg.position.x = pose.translation().x();
    msg.position.y = pose.translation().y();
    msg.position.z = pose.translation().z();

    Eigen::Quaterniond quat(pose.rotation());
    msg.orientation.x = quat.x();
    msg.orientation.y = quat.y();
    msg.orientation.z = quat.z();
    msg.orientation.w = quat.w();

    ee_pose_pub_->publish(msg);
  }

  void publishJacobian(const Eigen::MatrixXd& jacobian)
  {
    auto msg = std_msgs::msg::Float64MultiArray();
    msg.layout.dim.resize(2);
    msg.layout.dim[0].label = "rows";
    msg.layout.dim[0].size = jacobian.rows();
    msg.layout.dim[0].stride = jacobian.rows() * jacobian.cols();
    msg.layout.dim[1].label = "cols";
    msg.layout.dim[1].size = jacobian.cols();
    msg.layout.dim[1].stride = jacobian.cols();

    msg.data.resize(jacobian.size());
    for (int i = 0; i < jacobian.rows(); ++i)
    {
      for (int j = 0; j < jacobian.cols(); ++j)
      {
        msg.data[i * jacobian.cols() + j] = jacobian(i, j);
      }
    }

    jacobian_pub_->publish(msg);
  }

  // Members
  std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
  moveit::core::RobotModelPtr kinematic_model_;
  moveit::core::RobotStatePtr kinematic_state_;
  const moveit::core::JointModelGroup* joint_model_group_;
  std::vector<std::string> joint_names_;

  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr ee_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr jacobian_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RobotStateModelPublisher>()->init();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
