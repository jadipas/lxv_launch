#include <rclcpp/rclcpp.hpp>

#include <control_msgs/msg/joint_jog.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "lxv_bringup/gripper_utils.hpp"
#include "lxv_bringup/string_utils.hpp"

namespace pick_and_place
{
    class RobotCommandNode : public rclcpp::Node
    {
    public:
        explicit RobotCommandNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("robot_command_node", options)
        {
            command_topic_ = getOrDeclareParam("command_topic", std::string("/robot_command"));
            twist_topic_ = getOrDeclareParam("twist_topic", std::string("/servo_node/delta_twist_cmds"));
            command_frame_ = getOrDeclareParam("command_frame", std::string("fr3_hand"));
            publish_rate_ = getOrDeclareParam("publish_rate", 50.0);

            linear_speed_ = getOrDeclareParam("linear_speed", 0.1);
            vertical_speed_ = getOrDeclareParam("vertical_speed", 0.1);
            angular_speed_ = getOrDeclareParam("angular_speed", 0.5);
            command_timeout_ = getOrDeclareParam("command_timeout", 0.5);
            require_manual_mode_ = getOrDeclareParam("require_manual_mode", true);
            mode_topic_ = getOrDeclareParam("mode_topic", std::string("/task_state/mode"));

            gripper_enabled_ = getOrDeclareParam("enable_gripper_commands", true);
            gripper_ns_ = getOrDeclareParam("gripper_ns", std::string("franka_gripper"));
            gripper_speed_ = getOrDeclareParam("gripper_speed", 0.1);
            gripper_close_width_ = getOrDeclareParam("gripper_close_width", 0.0);

            servo_joint_cmd_topic_ = getOrDeclareParam("servo_joint_cmd_topic",
                                                       std::string("/servo_node/delta_joint_cmds"));
            nullspace_basis_topic_ = getOrDeclareParam("nullspace_basis_topic",
                                                       std::string("/jacobian_null_space"));
            nullspace_frame_id_ = getOrDeclareParam("nullspace_frame_id", std::string(""));
            nullspace_speed_ = getOrDeclareParam("nullspace_speed", 0.2);
            nullspace_basis_timeout_ = getOrDeclareParam("nullspace_basis_timeout", 0.5);
            nullspace_joint_names_ = getOrDeclareParam<std::vector<std::string>>(
                "nullspace_joint_names",
                std::vector<std::string>{"fr3_joint1", "fr3_joint2", "fr3_joint3",
                                         "fr3_joint4", "fr3_joint5", "fr3_joint6", "fr3_joint7"});

            set_servo_command_type_ = getOrDeclareParam("set_servo_command_type", true);
            auto_start_servo_ = getOrDeclareParam("auto_start_servo", false);
            require_start_servo_ = getOrDeclareParam("require_start_servo", false);
            servo_command_service_ = getOrDeclareParam("servo_command_service",
                                                       std::string("/servo_node/switch_command_type"));
            start_servo_service_ = getOrDeclareParam("start_servo_service",
                                                     std::string("/servo_node/start_servo"));
            pause_servo_service_ = getOrDeclareParam("pause_servo_service",
                                                     std::string("/servo_node/pause_servo"));
            exit_topic_ = getOrDeclareParam("exit_topic", std::string("/robot_command/exit"));

            twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
                twist_topic_, rclcpp::QoS(10));
            joint_jog_pub_ = create_publisher<control_msgs::msg::JointJog>(
                servo_joint_cmd_topic_, rclcpp::QoS(10));
            command_sub_ = create_subscription<std_msgs::msg::String>(
                command_topic_, rclcpp::QoS(10),
                std::bind(&RobotCommandNode::onCommand, this, std::placeholders::_1));
            exit_sub_ = create_subscription<std_msgs::msg::Empty>(
                exit_topic_, rclcpp::QoS(10),
                std::bind(&RobotCommandNode::onExit, this, std::placeholders::_1));
            nullspace_basis_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
                nullspace_basis_topic_, rclcpp::QoS(10),
                std::bind(&RobotCommandNode::onNullspaceBasis, this, std::placeholders::_1));
            if (require_manual_mode_)
            {
                auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
                mode_sub_ = create_subscription<std_msgs::msg::String>(
                    mode_topic_, latched_qos,
                    std::bind(&RobotCommandNode::onMode, this, std::placeholders::_1));
                manual_enabled_.store(false);
            }

            if (set_servo_command_type_)
            {
                servo_command_client_ = create_client<moveit_msgs::srv::ServoCommandType>(
                    servo_command_service_);
            }
            if (auto_start_servo_)
            {
                start_servo_client_ = create_client<std_srvs::srv::Trigger>(
                    start_servo_service_);
                pause_servo_client_ = create_client<std_srvs::srv::SetBool>(
                    pause_servo_service_);
            }
        }

        bool initialize()
        {
            RCLCPP_INFO(get_logger(), "Waiting for MoveIt to initialize...");
            rclcpp::sleep_for(std::chrono::seconds(3));

            setupGripper();

            if (publish_rate_ <= 0.0)
            {
                publish_rate_ = 50.0;
            }

            if (set_servo_command_type_)
            {
                // Avoid clobbering auto-mode JOINT_JOG at startup when commands are manual-gated.
                // TWIST is requested on demand when manual commands actually arrive.
                if (!require_manual_mode_ || manual_enabled_.load())
                {
                    requestServoCommandTypeAsync(moveit_msgs::srv::ServoCommandType::Request::TWIST);
                }
            }

            if (auto_start_servo_ && !startServo())
            {
                if (require_start_servo_)
                {
                    RCLCPP_ERROR(get_logger(), "Failed to start or unpause Servo");
                    return false;
                }
                RCLCPP_WARN(get_logger(),
                            "Failed to start or unpause Servo; continuing without auto start (set require_start_servo=true to abort)");
            }

            const auto period = std::chrono::duration<double>(1.0 / publish_rate_);
            timer_ = create_wall_timer(period, std::bind(&RobotCommandNode::onTimer, this));
            return true;
        }

    private:
        enum class Command
        {
            Stop,
            MoveForward,
            MoveBackward,
            MoveLeft,
            MoveRight,
            MoveUp,
            MoveDown,
            TurnLeft,
            TurnRight,
            NullspaceMinus,
            NullspacePlus,
            Unknown
        };

        enum class GripperCommand
        {
            Open,
            Close
        };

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

        void onCommand(const std_msgs::msg::String::SharedPtr msg)
        {
            if (require_manual_mode_ && !manual_enabled_.load())
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Ignoring robot command while not in manual mode");
                return;
            }
            const std::string normalized = normalize(msg->data);
            if (handleGripperCommand(normalized))
            {
                return;
            }
            const Command cmd = parseCommand(normalized);
            if (cmd == Command::Unknown)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Unknown robot command: '%s'", msg->data.c_str());
                return;
            }

            const rclcpp::Time now = get_clock()->now();
            std::lock_guard<std::mutex> lock(command_mutex_);
            last_command_time_ = now;
            current_command_ = cmd;
            has_command_ = true;
        }

        void onExit(const std_msgs::msg::Empty::SharedPtr /*msg*/)
        {
            exit_requested_.store(true);
        }

        void onMode(const std_msgs::msg::String::SharedPtr msg)
        {
            const bool manual = (msg->data == "manual");
            const bool was_manual = manual_enabled_.load();
            manual_enabled_.store(manual);
            if (!manual)
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                has_command_ = false;
                current_command_ = Command::Stop;
                servo_command_type_set_.store(false);
                active_servo_command_type_.store(0);
            }
            else if (!was_manual)
            {
                servo_command_type_set_.store(false);
                active_servo_command_type_.store(0);
            }
        }

        void onNullspaceBasis(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
        {
            if (msg->data.empty())
            {
                return;
            }
            std::lock_guard<std::mutex> lock(nullspace_mutex_);
            nullspace_basis_ = msg->data;
            nullspace_basis_time_ = get_clock()->now();
            has_nullspace_basis_ = true;
        }

        bool handleGripperCommand(const std::string &normalized)
        {
            if (normalized == "open" || normalized == "gripper-open" || normalized == "open-gripper")
            {
                triggerGripper(GripperCommand::Open);
                return true;
            }
            if (normalized == "close" || normalized == "gripper-close" || normalized == "close-gripper")
            {
                triggerGripper(GripperCommand::Close);
                return true;
            }
            return false;
        }

        void triggerGripper(GripperCommand cmd)
        {
            if (!gripper_enabled_)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Gripper commands are disabled (enable_gripper_commands=false)");
                return;
            }
            if (!franka_move_client_)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Franka move gripper client not configured");
                return;
            }
            if (gripper_in_flight_.exchange(true))
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Gripper command already in progress");
                return;
            }

            const bool open = (cmd == GripperCommand::Open);
            const double target_width = open ? kFrankaFullOpenWidth : gripper_close_width_;
            const char *label = open ? "open" : "close";

            std::thread([this, open, target_width, label]() {
                bool ok = false;
                if (open)
                {
                    RCLCPP_INFO(get_logger(), "Gripper open requested");
                    ok = lxv_bringup::gripperOpenFranka(*this, franka_move_client_, gripper_speed_, gripper_params_);
                }
                else
                {
                    RCLCPP_INFO(get_logger(), "Gripper close requested (width=%.3f)", target_width);
                    ok = lxv_bringup::gripperCloseFrankaMove(*this, franka_move_client_, target_width,
                                                           gripper_speed_, gripper_params_);
                }

                if (!ok)
                {
                    RCLCPP_WARN(get_logger(), "Gripper %s command failed", label);
                }
                gripper_in_flight_.store(false);
            }).detach();
        }

        Command parseCommand(const std::string &value) const
        {
            if (value == "stop" || value == "halt" || value == "idle")
            {
                return Command::Stop;
            }
            if (value == "move-forward" || value == "forward" || value == "fwd")
            {
                return Command::MoveForward;
            }
            if (value == "move-backward" || value == "move-back" || value == "backward" || value == "back" || value == "rev")
            {
                return Command::MoveBackward;
            }
            if (value == "move-left" || value == "left")
            {
                return Command::MoveLeft;
            }
            if (value == "move-right" || value == "right")
            {
                return Command::MoveRight;
            }
            if (value == "move-up" || value == "up")
            {
                return Command::MoveUp;
            }
            if (value == "move-down" || value == "down")
            {
                return Command::MoveDown;
            }
            if (value == "turn-left" || value == "yaw-left")
            {
                return Command::TurnLeft;
            }
            if (value == "turn-right" || value == "yaw-right")
            {
                return Command::TurnRight;
            }
            if (value == "nullspace-minus" || value == "null-space-minus" || value == "null-minus")
            {
                return Command::NullspaceMinus;
            }
            if (value == "nullspace-plus" || value == "null-space-plus" || value == "null-plus")
            {
                return Command::NullspacePlus;
            }
            return Command::Unknown;
        }

        bool isNullspaceCommand(Command cmd) const
        {
            return cmd == Command::NullspaceMinus || cmd == Command::NullspacePlus;
        }

        uint8_t desiredServoCommandType(Command cmd) const
        {
            if (isNullspaceCommand(cmd))
            {
                return moveit_msgs::srv::ServoCommandType::Request::JOINT_JOG;
            }
            return moveit_msgs::srv::ServoCommandType::Request::TWIST;
        }

        bool isNullspaceBasisStale(const rclcpp::Time &now,
                                   const rclcpp::Time &stamp) const
        {
            if (nullspace_basis_timeout_ <= 0.0)
            {
                return false;
            }
            return (now - stamp).seconds() > nullspace_basis_timeout_;
        }

        void setupGripper()
        {
            if (!gripper_enabled_)
            {
                return;
            }
            if (gripper_ns_.empty())
            {
                RCLCPP_WARN(get_logger(), "Gripper namespace is empty; gripper commands disabled");
                gripper_enabled_ = false;
                return;
            }

            gripper_params_.speed = gripper_speed_;
            const std::string move_name = gripper_ns_ + "/move";
            franka_move_client_ = rclcpp_action::create_client<lxv_bringup::FrankaMoveAction>(
                shared_from_this(), move_name);
            RCLCPP_INFO(get_logger(), "Created Franka gripper move client: %s", move_name.c_str());
        }

        bool isTimedOut(const rclcpp::Time &now,
                        bool has_command,
                        const rclcpp::Time &last_command_time) const
        {
            if (command_timeout_ <= 0.0 || !has_command)
            {
                return false;
            }
            return (now - last_command_time).seconds() > command_timeout_;
        }

        geometry_msgs::msg::Twist commandToTwist(Command cmd) const
        {
            geometry_msgs::msg::Twist twist;
            switch (cmd)
            {
            case Command::MoveForward:
                twist.linear.x = linear_speed_;
                break;
            case Command::MoveBackward:
                twist.linear.x = -linear_speed_;
                break;
            case Command::MoveLeft:
                twist.linear.y = linear_speed_;
                break;
            case Command::MoveRight:
                twist.linear.y = -linear_speed_;
                break;
            case Command::MoveUp:
                twist.linear.z = -vertical_speed_;
                break;
            case Command::MoveDown:
                twist.linear.z = vertical_speed_;
                break;
            case Command::TurnLeft:
                twist.angular.z = angular_speed_;
                break;
            case Command::TurnRight:
                twist.angular.z = -angular_speed_;
                break;
            case Command::Stop:
            case Command::Unknown:
                break;
            }
            return twist;
        }

        void onTimer()
        {
            if (exit_requested_.load())
            {
                RCLCPP_INFO(get_logger(), "Exit signal received. Shutting down.");
                rclcpp::shutdown();
                return;
            }

            const rclcpp::Time now = get_clock()->now();

            if (require_manual_mode_ && !manual_enabled_.load())
            {
                return;
            }

            Command command = Command::Stop;
            bool has_command = false;
            rclcpp::Time last_command_time;
            {
                std::lock_guard<std::mutex> lock(command_mutex_);
                command = current_command_;
                has_command = has_command_;
                last_command_time = last_command_time_;
            }

            if (isTimedOut(now, has_command, last_command_time))
            {
                command = Command::Stop;
                std::lock_guard<std::mutex> lock(command_mutex_);
                current_command_ = Command::Stop;
            }

            if (!has_command || command == Command::Stop)
            {
                return;
            }

            if (set_servo_command_type_)
            {
                const uint8_t desired_type = desiredServoCommandType(command);
                const bool type_ready = servo_command_type_set_.load() &&
                                        active_servo_command_type_.load() == desired_type;
                if (!type_ready)
                {
                    const auto now_steady = std::chrono::steady_clock::now();
                    if (now_steady - last_servo_set_attempt_ >= std::chrono::seconds(2))
                    {
                        last_servo_set_attempt_ = now_steady;
                        requestServoCommandTypeAsync(desired_type);
                    }
                    const bool now_ready = servo_command_type_set_.load() &&
                                           active_servo_command_type_.load() == desired_type;
                    if (!now_ready)
                    {
                        return;
                    }
                }
            }

            if (isNullspaceCommand(command))
            {
                std::vector<double> basis;
                rclcpp::Time basis_stamp;
                {
                    std::lock_guard<std::mutex> lock(nullspace_mutex_);
                    if (!has_nullspace_basis_)
                    {
                        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                             "No nullspace basis received on %s",
                                             nullspace_basis_topic_.c_str());
                        return;
                    }
                    basis = nullspace_basis_;
                    basis_stamp = nullspace_basis_time_;
                }

                if (isNullspaceBasisStale(now, basis_stamp))
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Nullspace basis is stale (age %.3fs)",
                                         (now - basis_stamp).seconds());
                    return;
                }

                if (nullspace_joint_names_.empty() ||
                    nullspace_joint_names_.size() != basis.size())
                {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                         "Nullspace basis size (%zu) does not match joint list (%zu)",
                                         basis.size(), nullspace_joint_names_.size());
                    return;
                }

                control_msgs::msg::JointJog jog;
                jog.header.stamp = now;
                jog.header.frame_id = nullspace_frame_id_;
                jog.joint_names = nullspace_joint_names_;
                jog.velocities.resize(basis.size(), 0.0);
                const double sign = (command == Command::NullspacePlus) ? 1.0 : -1.0;
                for (std::size_t i = 0; i < basis.size(); ++i)
                {
                    jog.velocities[i] = sign * nullspace_speed_ * basis[i];
                }
                if (publish_rate_ > 0.0)
                {
                    jog.duration = 10.0 / publish_rate_;
                }
                joint_jog_pub_->publish(jog);
                return;
            }

            geometry_msgs::msg::TwistStamped msg;
            msg.header.stamp = now;
            msg.header.frame_id = command_frame_;
            msg.twist = commandToTwist(command);
            twist_pub_->publish(msg);
        }

        void requestServoCommandTypeAsync(uint8_t command_type)
        {
            if (!servo_command_client_)
            {
                return;
            }

            if (servo_command_request_in_flight_.exchange(true))
            {
                return;
            }

            if (!servo_command_client_->wait_for_service(std::chrono::seconds(1)))
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Servo command type service not available: %s",
                                     servo_command_service_.c_str());
                servo_command_request_in_flight_.store(false);
                return;
            }

            auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
            request->command_type = command_type;
            auto future = servo_command_client_->async_send_request(
                request,
                [this, command_type](rclcpp::Client<moveit_msgs::srv::ServoCommandType>::SharedFuture future_response) {
                    servo_command_request_in_flight_.store(false);
                    const auto response = future_response.get();
                    if (!response || !response->success)
                    {
                        servo_command_type_set_.store(false);
                        active_servo_command_type_.store(0);
                        RCLCPP_ERROR(get_logger(), "Servo command type request failed");
                        return;
                    }
                    servo_command_type_set_.store(true);
                    active_servo_command_type_.store(command_type);
                    const char *label =
                        (command_type == moveit_msgs::srv::ServoCommandType::Request::JOINT_JOG)
                            ? "JOINT_JOG"
                            : "TWIST";
                    RCLCPP_INFO(get_logger(), "Servo command type set to %s", label);
                });
            (void)future;
        }

        bool startServo()
        {
            if (start_servo_client_)
            {
                if (!start_servo_client_->wait_for_service(std::chrono::seconds(2)))
                {
                    RCLCPP_WARN(get_logger(),
                                "Start servo service not available: %s (will try pause_servo fallback)",
                                start_servo_service_.c_str());
                }
                else
                {
                    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
                    auto future = start_servo_client_->async_send_request(request);

                    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
                    {
                        RCLCPP_WARN(get_logger(),
                                    "Timed out waiting for start_servo response from %s",
                                    start_servo_service_.c_str());
                    }
                    else
                    {
                        const auto response = future.get();
                        if (response && response->success)
                        {
                            RCLCPP_INFO(get_logger(), "Servo started via %s", start_servo_service_.c_str());
                            return true;
                        }
                        RCLCPP_WARN(get_logger(),
                                    "Start servo request to %s failed; trying pause_servo fallback",
                                    start_servo_service_.c_str());
                    }
                }
            }

            if (!pause_servo_client_)
            {
                return false;
            }

            if (!pause_servo_client_->wait_for_service(std::chrono::seconds(5)))
            {
                RCLCPP_ERROR(get_logger(), "Pause servo service not available: %s",
                             pause_servo_service_.c_str());
                return false;
            }

            auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
            request->data = false; // Unpause Servo
            auto future = pause_servo_client_->async_send_request(request);

            if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
            {
                RCLCPP_ERROR(get_logger(), "Timed out waiting for pause_servo response");
                return false;
            }

            const auto response = future.get();
            if (!response || !response->success)
            {
                RCLCPP_ERROR(get_logger(), "Pause servo request failed");
                return false;
            }

            RCLCPP_INFO(get_logger(), "Servo unpaused via %s", pause_servo_service_.c_str());
            return true;
        }

        std::string command_topic_;
        std::string twist_topic_;
        std::string command_frame_;
        double publish_rate_ = 50.0;

        double linear_speed_ = 0.1;
        double vertical_speed_ = 0.1;
        double angular_speed_ = 0.25;
        double command_timeout_ = 0.25;
        bool require_manual_mode_ = true;
        std::string mode_topic_;

        bool gripper_enabled_ = true;
        std::string gripper_ns_;
        double gripper_speed_ = 0.1;
        double gripper_close_width_ = 0.0;
        lxv_bringup::FrankaGripperParams gripper_params_;
        rclcpp_action::Client<lxv_bringup::FrankaMoveAction>::SharedPtr franka_move_client_;
        std::atomic<bool> gripper_in_flight_{false};

        std::string servo_joint_cmd_topic_;
        std::string nullspace_basis_topic_;
        std::string nullspace_frame_id_;
        double nullspace_speed_ = 0.2;
        double nullspace_basis_timeout_ = 0.5;
        std::vector<std::string> nullspace_joint_names_;

        bool set_servo_command_type_ = true;
        bool auto_start_servo_ = false;
        bool require_start_servo_ = false;
        std::string servo_command_service_;
        std::string start_servo_service_;
        std::string pause_servo_service_;
        std::string exit_topic_;

        rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
        rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_jog_pub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr exit_sub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr nullspace_basis_sub_;
        rclcpp::Client<moveit_msgs::srv::ServoCommandType>::SharedPtr servo_command_client_;
        rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_servo_client_;
        rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr pause_servo_client_;
        rclcpp::TimerBase::SharedPtr timer_;

        std::mutex command_mutex_;
        bool has_command_ = false;
        Command current_command_ = Command::Stop;
        rclcpp::Time last_command_time_;
        std::atomic<bool> exit_requested_{false};
        std::atomic<bool> manual_enabled_{true};
        std::atomic<bool> servo_command_type_set_{false};
        std::atomic<uint8_t> active_servo_command_type_{0};
        std::atomic<bool> servo_command_request_in_flight_{false};
        std::chrono::steady_clock::time_point last_servo_set_attempt_{std::chrono::steady_clock::now()};

        std::mutex nullspace_mutex_;
        std::vector<double> nullspace_basis_;
        rclcpp::Time nullspace_basis_time_;
        bool has_nullspace_basis_{false};

        static constexpr double kFrankaFullOpenWidth = 0.08;
    };
}  // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<pick_and_place::RobotCommandNode>(options);

    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    std::thread spinner([executor]() { executor->spin(); });

    const bool initialized = node->initialize();
    if (!initialized)
    {
        RCLCPP_ERROR(node->get_logger(), "Robot command node failed to initialize");
        rclcpp::shutdown();
    }

    spinner.join();
    return 0;
}
