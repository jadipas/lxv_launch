#include <rclcpp/rclcpp.hpp>

#include <franka_msgs/msg/franka_robot_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Dense>
#include <franka/model.h>  // For computing Jacobian

#include <franka/robot.h>

class JacobianPublisherNode : public rclcpp::Node
{
public:
    JacobianPublisherNode() : Node("jacobian_publisher_node") , robot("192.168.1.123") {
  
        jacobian_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("jacobian", 10);
        jacobian_null_space_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("jacobian_null_space", 10);
        
        robot_state_sub_ = this->create_subscription<franka_msgs::msg::FrankaRobotState>(
            "/franka_robot_state_broadcaster/robot_state", 10,
            std::bind(&JacobianPublisherNode::robotStateCallback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "Jacobian Publisher Node initialized");

       /* // Initialize the Franka model handle
        try
        {            model_handle_ = std::make_unique<franka_hardware::Model>();
            RCLCPP_INFO(this->get_logger(), "Successfully initialized Franka model handle");
        }
        catch (const std::exception &e)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize Franka model handle: %s", e.what());
        }
        catch (...)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize Franka model handle: unknown error");
        }  
*/

        model = new franka::Model(robot.loadModel());

        //robot.getCurrentState();
    }   
    void robotStateCallback(const franka_msgs::msg::FrankaRobotState::SharedPtr msg)
    {
        this->i++;
        if (this->i%100==0) return;
        
        //std::vector<double> q = msg->measured_joint_state.position;
        //for (int i=0;i<7;i++){
        //    RCLCPP_INFO_STREAM(this->get_logger(), "Joint " << i << ": " << msg->measured_joint_state.position[i]);
        //}
       /*Eigen::MatrixXf q_eig = Eigen::Map< Eigen::Matrix<double, 7, 1> >(msg->measured_joint_state.position.data());

                         Jee_ = Eigen::Map<Eigen::Matrix<double, 6, 7>>(endeffector_jacobian_wrt_base.data());


        RCLCPP_INFO_STREAM(this->get_logger(), "Received robot state message with " << q_eig.transpose() << " joints");
        */
        
        std::array< double, 7 >  	q;
		std::array< double, 16 >  	F_T_EE;
		std::array< double, 16 >  	EE_T_K;
        std::array<double, 42> Jacobian;

        for (int i=0;i<7;i++){
            q[i] = msg->measured_joint_state.position[i];
        }
        /*
        std::ostringstream ss;
        ss << "Joint positions: [";
        for (int i=0;i<7;i++){
            ss << q[i] << ",";
        }
        ss << "]";
        RCLCPP_INFO_STREAM(this->get_logger(), ss.str());
        */

        Jacobian = model->zeroJacobian(franka::Frame::kEndEffector, q, F_T_EE, EE_T_K);
        
        
        Eigen::MatrixXd jacobianT(7, 6);
        for (int i = 0; i < 7; ++i) {
            for (int j = 0; j < 6; ++j) {
                jacobianT(i, j) = Jacobian[i * 6 + j];  // Flattened to 6x7 matrix
            }
        }

        Eigen::MatrixXd jacobian(6, 7);
        for (int i = 0; i < 6; ++i) {
            for (int j = 0; j < 7; ++j) {
                jacobian(i, j) = jacobianT(j, i);  // Flattened to 6x7 matrix
            }
        }   
     
        //Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
        //Eigen::MatrixXd null_space = svd.matrixV().rightCols(jacobian.cols() - svd.rank());

        Eigen::FullPivLU<Eigen::MatrixXd> lu(jacobian);
        Eigen::MatrixXd null_space = lu.kernel();

        // Print the null space
        //RCLCPP_INFO_STREAM(this->get_logger(), "Null space: [" << null_space.transpose() << "]");

        std_msgs::msg::Float64MultiArray jacobian_msg;
        jacobian_msg.data.resize(42);  // 6 rows * 7 columns
        for (int i = 0; i < 42; ++i) {
            jacobian_msg.data[i] = Jacobian[i];
        }
        jacobian_pub_->publish(jacobian_msg);
        std_msgs::msg::Float64MultiArray null_space_msg;

        null_space_msg.data.resize(null_space.size());
        double sign=1.0;
        if (null_space(0) < 0.0) {
            sign = -1.0;
        }
        for (int i = 0; i < null_space.size(); ++i) {
            null_space_msg.data[i] = null_space(i)*sign; 
        }
        jacobian_null_space_pub_->publish(null_space_msg);

        //RCLCPP_INFO_STREAM(this->get_logger(), "Computed Jacobian: \n" << jacobian);


        /*
        ss.str("");
        ss << "Computed Jacobian: [";
        for (int i=0;i<7;i++){
            for (int j=0;j<6;j++){
                int index = i*6 + j;
                ss << Jacobian[index] << ",";
            }
            ss << "\n";
        }
        ss << "]";

        RCLCPP_INFO_STREAM(this->get_logger(), ss.str());
        ss.str("");
        ss << " EE_pos:\n [";
        for (int i=0;i<4;i++){
            for (int j=0;j<4;j++){
                int index = i*4 + j;
                ss << F_T_EE[index] << ",";
            }
            ss << "\n";
        }
        ss << "]";
        RCLCPP_INFO_STREAM(this->get_logger(), ss.str());

        */


        //franka::Frame::k
        //RCLCPP_INFO_STREAM(this->get_logger(), "End-effector position: [" << robot.getZeroJacobian(franka::Frame::kEndEffector) << ", " << msg->O_T_EE[13] << ", " << msg->O_T_EE[14] << "]");
    }
protected:
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr jacobian_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr jacobian_null_space_pub_;
    rclcpp::Subscription<franka_msgs::msg::FrankaRobotState>::SharedPtr robot_state_sub_;
    //std::unique_ptr<franka_hardware::Model> model_handle_;
    franka::Robot robot;
    franka::Model *model;
    int i = 0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<JacobianPublisherNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
