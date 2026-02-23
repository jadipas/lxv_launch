#include <rclcpp/rclcpp.hpp>

#include <control_msgs/msg/joint_jog.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int8.hpp>

#include <moveit_msgs/srv/servo_command_type.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "lxv_bringup/command_estimator.hpp"

namespace pick_and_place
{
    namespace
    {
        double vectorNorm(const std::vector<double> &values)
        {
            double sum = 0.0;
            for (double v : values)
            {
                sum += v * v;
            }
            return std::sqrt(sum);
        }
    }  // namespace

    class CommandEstimatorNode : public rclcpp::Node
    {
    public:
        explicit CommandEstimatorNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("command_estimator", options)
        {
            arm_id_ = getOrDeclareParam("arm_id", std::string("fr3"));
            world_frame_ = getOrDeclareParam("world_frame", std::string("world"));

            resample_points_ = static_cast<std::size_t>(
                getOrDeclareParam("resample_points", 1000));

            joint_state_topic_ = getOrDeclareParam("joint_state_topic", std::string("/joint_states"));
            servo_joint_cmd_topic_ = getOrDeclareParam("servo_joint_cmd_topic",
                                                       std::string("/servo_node/delta_joint_cmds"));
            servo_command_service_ = getOrDeclareParam("servo_command_service",
                                                       std::string("/servo_node/switch_command_type"));
            trajectory_topic_ = getOrDeclareParam("trajectory_topic", std::string("/command_estimator/trajectory"));
            set_servo_command_type_ = getOrDeclareParam("set_servo_command_type", true);

            ready_topic_ = getOrDeclareParam("ready_topic", std::string("/command_estimator/ready"));
            done_topic_ = getOrDeclareParam("done_topic", std::string("/command_estimator/done"));
            exit_topic_ = getOrDeclareParam("exit_topic", std::string("/command_estimator/exit"));
            play_topic_ = getOrDeclareParam("play_topic", std::string("/command_estimator/play"));
            dir_topic_ = getOrDeclareParam("dir_topic", std::string("/command_estimator/dir"));
            speed_topic_ = getOrDeclareParam("speed_topic", std::string("/command_estimator/speed_scale"));

            estimator_params_.dt_est = getOrDeclareParam("dt_est", 0.01);
            estimator_params_.state_timeout = getOrDeclareParam("state_timeout", 0.5);
            estimator_params_.v_nominal = getOrDeclareParam("v_nominal", 0.35);
            estimator_params_.speed_scale_max = getOrDeclareParam("speed_scale_max", 1.2);
            estimator_params_.k_track = getOrDeclareParam("k_track", 0.4);
            estimator_params_.max_track = getOrDeclareParam("max_track", 0.07);
            estimator_params_.a_cmd_max = getOrDeclareParam("a_cmd_max", 0.6);
            estimator_params_.filter_alpha = getOrDeclareParam("filter_alpha", 0.92);
            estimator_params_.track_filter_alpha = getOrDeclareParam("track_filter_alpha", 0.96);
            estimator_params_.max_track_norm_ratio = getOrDeclareParam("max_track_norm_ratio", 0.4);
            estimator_params_.tangent_lookahead = static_cast<std::size_t>(
                getOrDeclareParam("tangent_lookahead", 5));
            estimator_params_.filter_along_only = getOrDeclareParam("filter_along_only", true);
            estimator_params_.search_window_back = static_cast<std::size_t>(
                getOrDeclareParam("search_window_back", 15));
            estimator_params_.search_window_fwd = static_cast<std::size_t>(
                getOrDeclareParam("search_window_fwd", 30));
            estimator_params_.stop_at_ends = getOrDeclareParam("stop_at_ends", true);
            estimator_params_.halt_on_servo_fault = getOrDeclareParam("halt_on_servo_fault", false);
            estimator_params_.v_max = getOrDeclareParam("v_max", std::vector<double>{});
            const double v_max_scalar = getOrDeclareParam("v_max_scalar", 0.8);
            if (estimator_params_.v_max.empty() && v_max_scalar > 0.0)
            {
                estimator_params_.v_max = {v_max_scalar};
            }

            state_filter_alpha_ = getOrDeclareParam("state_filter_alpha", 0.85);
            state_filter_alpha_ = std::clamp(state_filter_alpha_, 0.0, 0.99);
            joint_state_qos_depth_ = static_cast<std::size_t>(
                getOrDeclareParam("joint_state_qos_depth", 10));
            if (joint_state_qos_depth_ == 0)
            {
                joint_state_qos_depth_ = 1;
            }
            joint_state_qos_reliable_ = getOrDeclareParam("joint_state_qos_reliable", true);

            use_joint_state_header_stamp_ = getOrDeclareParam("use_joint_state_header_stamp", false);
            done_error_tolerance_ = getOrDeclareParam("done_error_tolerance", 0.08);
            done_velocity_tolerance_ = getOrDeclareParam("done_velocity_tolerance", 0.05);
            done_error_tolerance_ = std::max(0.0, done_error_tolerance_);
            done_velocity_tolerance_ = std::max(0.0, done_velocity_tolerance_);
            done_settle_cycles_ = static_cast<std::size_t>(
                getOrDeclareParam("done_settle_cycles", 5));
            if (done_settle_cycles_ == 0)
            {
                done_settle_cycles_ = 1;
            }

            speed_scale_cmd_ = getOrDeclareParam("initial_speed_scale", 0.5);

            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            auto jog_qos = rclcpp::QoS(1).reliable();
            auto joint_state_qos = rclcpp::QoS(rclcpp::KeepLast(joint_state_qos_depth_));
            if (joint_state_qos_reliable_)
            {
                joint_state_qos.reliable();
            }
            else
            {
                joint_state_qos.best_effort();
            }

            ready_pub_ = create_publisher<std_msgs::msg::Empty>(ready_topic_, latched_qos);
            done_pub_ = create_publisher<std_msgs::msg::Empty>(done_topic_, latched_qos);
            joint_jog_pub_ = create_publisher<control_msgs::msg::JointJog>(
                servo_joint_cmd_topic_, jog_qos);
            servo_command_client_ = create_client<moveit_msgs::srv::ServoCommandType>(servo_command_service_);

            trajectory_sub_ = create_subscription<moveit_msgs::msg::RobotTrajectory>(
                trajectory_topic_, latched_qos,
                std::bind(&CommandEstimatorNode::onTrajectory, this, std::placeholders::_1));
            joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
                joint_state_topic_, joint_state_qos,
                std::bind(&CommandEstimatorNode::onJointState, this, std::placeholders::_1));
            play_sub_ = create_subscription<std_msgs::msg::Bool>(
                play_topic_, rclcpp::QoS(10),
                std::bind(&CommandEstimatorNode::onPlay, this, std::placeholders::_1));
            dir_sub_ = create_subscription<std_msgs::msg::Int8>(
                dir_topic_, rclcpp::QoS(10),
                std::bind(&CommandEstimatorNode::onDir, this, std::placeholders::_1));
            speed_sub_ = create_subscription<std_msgs::msg::Float32>(
                speed_topic_, rclcpp::QoS(10),
                std::bind(&CommandEstimatorNode::onSpeed, this, std::placeholders::_1));
            exit_sub_ = create_subscription<std_msgs::msg::Empty>(
                exit_topic_, rclcpp::QoS(10),
                std::bind(&CommandEstimatorNode::onExit, this, std::placeholders::_1));
        }

        bool initialize()
        {
            RCLCPP_INFO(get_logger(), "Waiting for MoveIt to initialize...");
            rclcpp::sleep_for(std::chrono::seconds(3));

            estimator_.setParams(estimator_params_);

            if (set_servo_command_type_)
            {
                if (!setServoCommandType())
                {
                    RCLCPP_ERROR(get_logger(), "Failed to set Servo command type");
                    return false;
                }
                servo_command_type_ready_.store(true);
            }
            else
            {
                servo_command_type_ready_.store(true);
            }

            timer_ = create_wall_timer(
                std::chrono::duration<double>(estimator_params_.dt_est),
                std::bind(&CommandEstimatorNode::onTimer, this));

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

        void onTrajectory(const moveit_msgs::msg::RobotTrajectory::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(estimator_mutex_);
            estimator_.clearReference();
            joint_names_.clear();
            joint_state_indices_.clear();
            joint_state_map_valid_ = false;
            missing_joint_logged_ = false;
            if (!estimator_.loadReference(*msg, resample_points_))
            {
                RCLCPP_ERROR(get_logger(), "Failed to load trajectory into command estimator");
                reference_loaded_ = false;
                return;
            }

            joint_names_ = estimator_.jointNames();
            reference_loaded_ = true;
            done_published_.store(false);
            done_settle_counter_ = 0;
            filtered_state_positions_.clear();
            state_filter_initialized_ = false;
            ready_pub_->publish(std_msgs::msg::Empty());
        }

        void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_joint_state_ = *msg;
            last_joint_state_receive_time_ = get_clock()->now();
            has_joint_state_ = true;
        }

        void onPlay(const std_msgs::msg::Bool::SharedPtr msg)
        {
            bool should_set_type = false;
            {
                std::lock_guard<std::mutex> lock(intent_mutex_);
                should_set_type = msg->data && !play_cmd_;
                play_cmd_ = msg->data;
            }

            if (should_set_type && set_servo_command_type_)
            {
                // Request command type switch off the subscription callback thread.
                // Blocking in this callback can deadlock with the service future callback.
                servo_command_type_ready_.store(false);
                requestServoCommandTypeOnPlayAsync();
            }
        }

        void onDir(const std_msgs::msg::Int8::SharedPtr msg)
        {
            int dir = msg->data;
            if (dir == 0)
            {
                return;
            }
            std::lock_guard<std::mutex> lock(intent_mutex_);
            dir_cmd_ = (dir >= 0) ? 1 : -1;
        }

        void onSpeed(const std_msgs::msg::Float32::SharedPtr msg)
        {
            std::lock_guard<std::mutex> lock(intent_mutex_);
            speed_scale_cmd_ = std::max(0.0, static_cast<double>(msg->data));
        }

        void onExit(const std_msgs::msg::Empty::SharedPtr /*msg*/)
        {
            exit_requested_.store(true);
        }

        bool updateJointIndexMap(const sensor_msgs::msg::JointState &msg)
        {
            if (joint_names_.empty())
            {
                return false;
            }

            joint_state_indices_.assign(joint_names_.size(), -1);
            for (std::size_t i = 0; i < joint_names_.size(); ++i)
            {
                auto it = std::find(msg.name.begin(), msg.name.end(), joint_names_[i]);
                if (it == msg.name.end())
                {
                    if (!missing_joint_logged_)
                    {
                        RCLCPP_ERROR(get_logger(), "Joint '%s' not found in joint_states", joint_names_[i].c_str());
                        missing_joint_logged_ = true;
                    }
                    return false;
                }
                joint_state_indices_[i] = static_cast<int>(std::distance(msg.name.begin(), it));
            }

            joint_state_map_valid_ = true;
            return true;
        }

        void onTimer()
        {
            if (exit_requested_.load())
            {
                RCLCPP_INFO(get_logger(), "Exit signal received. Shutting down.");
                rclcpp::shutdown();
                return;
            }

            sensor_msgs::msg::JointState js;
            rclcpp::Time joint_state_receive_time;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (!has_joint_state_)
                {
                    return;
                }
                js = last_joint_state_;
                joint_state_receive_time = last_joint_state_receive_time_;
            }

            CommandEstimator::UserIntent intent;
            {
                std::lock_guard<std::mutex> lock(intent_mutex_);
                intent.mode = play_cmd_ ? CommandEstimator::Mode::Play : CommandEstimator::Mode::Pause;
                intent.dir = dir_cmd_;
                intent.speed_scale = speed_scale_cmd_;
            }

            if (intent.mode == CommandEstimator::Mode::Play &&
                set_servo_command_type_ &&
                !servo_command_type_ready_.load())
            {
                return;
            }

            std::vector<double> qdot_cmd;
            CommandEstimator::ServoFeedback servo_feedback;
            const rclcpp::Time now = get_clock()->now();
            std::vector<std::string> joint_names_local;
            const bool should_publish = (intent.mode == CommandEstimator::Mode::Play);

            bool at_end = false;
            bool publish_done = false;
            {
                std::lock_guard<std::mutex> lock(estimator_mutex_);
                if (!reference_loaded_)
                {
                    return;
                }

                if (!joint_state_map_valid_)
                {
                    if (!updateJointIndexMap(js))
                    {
                        return;
                    }
                }

                CommandEstimator::JointState est_state;
                est_state.positions.assign(joint_names_.size(), 0.0);
                est_state.velocities.assign(joint_names_.size(), 0.0);

                bool ok = true;
                for (std::size_t i = 0; i < joint_names_.size(); ++i)
                {
                    const int idx = joint_state_indices_[i];
                    if (idx < 0 || static_cast<std::size_t>(idx) >= js.position.size())
                    {
                        ok = false;
                        break;
                    }
                    est_state.positions[i] = js.position[idx];
                    if (js.velocity.size() == js.name.size())
                    {
                        est_state.velocities[i] = js.velocity[idx];
                    }
                }

                if (ok && !est_state.positions.empty())
                {
                    if (!state_filter_initialized_ ||
                        filtered_state_positions_.size() != est_state.positions.size())
                    {
                        filtered_state_positions_ = est_state.positions;
                        state_filter_initialized_ = true;
                    }
                    else if (state_filter_alpha_ > 0.0)
                    {
                        const double blend = 1.0 - state_filter_alpha_;
                        for (std::size_t i = 0; i < est_state.positions.size(); ++i)
                        {
                            filtered_state_positions_[i] =
                                state_filter_alpha_ * filtered_state_positions_[i] +
                                blend * est_state.positions[i];
                        }
                    }
                    else
                    {
                        filtered_state_positions_ = est_state.positions;
                    }
                    est_state.positions = filtered_state_positions_;
                }

                est_state.valid = ok;
                if (js.velocity.size() == js.name.size())
                {
                    est_state.has_velocity = true;
                }

                if (use_joint_state_header_stamp_ &&
                    (js.header.stamp.sec != 0 || js.header.stamp.nanosec != 0))
                {
                    est_state.stamp = rclcpp::Time(js.header.stamp);
                    est_state.has_stamp = true;
                }
                else if (joint_state_receive_time.nanoseconds() != 0)
                {
                    est_state.stamp = joint_state_receive_time;
                    est_state.has_stamp = true;
                }

                estimator_.tick(est_state, intent, servo_feedback, now, qdot_cmd);
                at_end = estimator_.referenceSize() > 0 &&
                         estimator_.index() >= estimator_.referenceSize() - 1;

                const double terminal_error = estimator_.terminalErrorNorm(est_state.positions);
                const double command_speed_norm = vectorNorm(qdot_cmd);
                const bool terminal_settled = should_publish &&
                                              at_end &&
                                              terminal_error <= done_error_tolerance_ &&
                                              command_speed_norm <= done_velocity_tolerance_;
                if (terminal_settled)
                {
                    ++done_settle_counter_;
                }
                else
                {
                    done_settle_counter_ = 0;
                }

                publish_done = terminal_settled &&
                               done_settle_counter_ >= done_settle_cycles_ &&
                               !done_published_.load();
                joint_names_local = joint_names_;
            }

            if (!should_publish)
            {
                return;
            }

            control_msgs::msg::JointJog jog;
            jog.header.stamp = now;
            jog.header.frame_id = world_frame_;
            jog.joint_names = joint_names_local;
            jog.velocities = qdot_cmd;
            jog.duration = estimator_params_.dt_est;
            joint_jog_pub_->publish(jog);

            if (publish_done)
            {
                done_pub_->publish(std_msgs::msg::Empty());
                done_published_.store(true);
                std::lock_guard<std::mutex> lock(intent_mutex_);
                play_cmd_ = false;
            }
            if (!at_end)
            {
                done_published_.store(false);
            }
        }

        bool setServoCommandType()
        {
            if (!servo_command_client_)
            {
                return false;
            }

            if (!servo_command_client_->wait_for_service(std::chrono::seconds(5)))
            {
                RCLCPP_ERROR(get_logger(), "Servo command type service not available: %s",
                             servo_command_service_.c_str());
                return false;
            }

            auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
            request->command_type = moveit_msgs::srv::ServoCommandType::Request::JOINT_JOG;
            auto future = servo_command_client_->async_send_request(request);

            if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
            {
                RCLCPP_ERROR(get_logger(), "Timed out waiting for Servo command type response");
                return false;
            }

            const auto response = future.get();
            if (!response || !response->success)
            {
                RCLCPP_ERROR(get_logger(), "Servo command type request failed");
                return false;
            }

            RCLCPP_INFO(get_logger(), "Servo command type set to JOINT_JOG");
            return true;
        }

        void requestServoCommandTypeOnPlayAsync()
        {
            if (servo_command_type_switch_in_progress_.exchange(true))
            {
                return;
            }

            std::thread([this]() {
                const bool ok = setServoCommandType();
                if (!ok)
                {
                    RCLCPP_ERROR(get_logger(), "Failed to set Servo command type on play; pausing execution");
                    std::lock_guard<std::mutex> lock(intent_mutex_);
                    play_cmd_ = false;
                    servo_command_type_ready_.store(false);
                }
                else
                {
                    servo_command_type_ready_.store(true);
                }
                servo_command_type_switch_in_progress_.store(false);
            }).detach();
        }

        std::string arm_id_;
        std::string world_frame_;
        std::size_t resample_points_ = 1000;

        std::string joint_state_topic_;
        std::string servo_joint_cmd_topic_;
        std::string servo_command_service_;
        std::string trajectory_topic_;
        bool set_servo_command_type_{true};

        std::string ready_topic_;
        std::string done_topic_;
        std::string exit_topic_;
        std::string play_topic_;
        std::string dir_topic_;
        std::string speed_topic_;

        CommandEstimator estimator_;
        CommandEstimator::Params estimator_params_;

        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr ready_pub_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr done_pub_;
        rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_jog_pub_;
        rclcpp::Client<moveit_msgs::srv::ServoCommandType>::SharedPtr servo_command_client_;
        rclcpp::Subscription<moveit_msgs::msg::RobotTrajectory>::SharedPtr trajectory_sub_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr play_sub_;
        rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr dir_sub_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr speed_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr exit_sub_;

        rclcpp::TimerBase::SharedPtr timer_;

        std::mutex estimator_mutex_;
        std::mutex state_mutex_;
        sensor_msgs::msg::JointState last_joint_state_;
        rclcpp::Time last_joint_state_receive_time_{0, 0, RCL_ROS_TIME};
        bool has_joint_state_ = false;

        std::vector<std::string> joint_names_;
        std::vector<int> joint_state_indices_;
        bool joint_state_map_valid_ = false;
        bool missing_joint_logged_ = false;

        std::mutex intent_mutex_;
        bool play_cmd_ = false;
        int dir_cmd_ = 1;
        double speed_scale_cmd_ = 1.0;
        double state_filter_alpha_{0.85};
        std::size_t joint_state_qos_depth_{10};
        bool joint_state_qos_reliable_{true};
        std::vector<double> filtered_state_positions_;
        bool state_filter_initialized_{false};
        bool use_joint_state_header_stamp_{false};
        double done_error_tolerance_{0.08};
        double done_velocity_tolerance_{0.05};
        std::size_t done_settle_cycles_{5};
        std::size_t done_settle_counter_{0};
        std::atomic<bool> servo_command_type_ready_{false};
        std::atomic<bool> servo_command_type_switch_in_progress_{false};

        std::atomic<bool> exit_requested_{false};
        bool reference_loaded_ = false;
        std::atomic<bool> done_published_{false};
    };
}  // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions opts;
    opts.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<pick_and_place::CommandEstimatorNode>(opts);

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    std::thread spinner([executor]() { executor->spin(); });

    const bool initialized = node->initialize();
    if (!initialized)
    {
        RCLCPP_ERROR(node->get_logger(), "Command estimator node failed to initialize");
        rclcpp::shutdown();
    }

    spinner.join();
    return 0;
}
