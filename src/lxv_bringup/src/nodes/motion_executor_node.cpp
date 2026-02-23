#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "lxv_bringup/action/execute_trajectory_playback.hpp"
#include "lxv_bringup/msg/operation_status.hpp"
#include "lxv_bringup/msg/phase_target.hpp"

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <franka_msgs/action/homing.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <future>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "lxv_bringup/gripper_utils.hpp"

namespace pick_and_place
{
    using FollowJointTrajectoryAction = control_msgs::action::FollowJointTrajectory;
    using GripperCommandAction = control_msgs::action::GripperCommand;
    using FrankaGraspAction = franka_msgs::action::Grasp;
    using FrankaMoveAction = franka_msgs::action::Move;
    using FrankaHomingAction = franka_msgs::action::Homing;
    using ExecuteTrajectoryPlaybackAction = lxv_bringup::action::ExecuteTrajectoryPlayback;
    using ExecuteTrajectoryPlaybackGoalHandle = rclcpp_action::ClientGoalHandle<ExecuteTrajectoryPlaybackAction>;

    namespace
    {
        std::string normalizeMode(std::string value)
        {
            std::transform(value.begin(), value.end(), value.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return value;
        }
    }  // namespace

    class MotionExecutorNode : public rclcpp::Node
    {
    public:
        explicit MotionExecutorNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("motion_executor", options)
        {
            arm_id_ = getOrDeclareParam("arm_id", std::string("fr3"));
            const std::string default_arm_group = arm_id_.empty() ? std::string("fer_arm") : arm_id_ + "_arm";
            arm_group_ = getOrDeclareParam("arm_group", default_arm_group);
            const std::string default_eef_link = arm_id_.empty() ? std::string("fr3_hand") : arm_id_ + "_hand";
            eef_link_ = getOrDeclareParam("eef_link", default_eef_link);
            reference_frame_ = getOrDeclareParam("reference_frame", std::string("world"));

            planning_time_ = getOrDeclareParam("planning_time", 5.0);
            num_planning_attempts_ = getOrDeclareParam("num_planning_attempts", 2);
            velocity_scaling_ = getOrDeclareParam("velocity_scaling", 0.3);
            acceleration_scaling_ = getOrDeclareParam("acceleration_scaling", 0.3);
            allow_replanning_ = getOrDeclareParam("allow_replanning", true);
            planning_pipeline_id_ = getOrDeclareParam("planning_pipeline_id", std::string("ompl"));
            planner_id_ = getOrDeclareParam("planner_id", std::string("RRTConnectkConfigDefault"));
            use_approximate_joint_target_ = getOrDeclareParam("use_approximate_joint_target", true);
            use_named_target_for_homing_ = getOrDeclareParam("use_named_target_for_homing", true);
            homing_phase_name_ = getOrDeclareParam("homing_phase_name", std::string("HOMING"));
            homing_named_target_ = getOrDeclareParam("homing_named_target", std::string("ready"));
            goal_joint_tolerance_ = getOrDeclareParam("goal_joint_tolerance", 0.01);
            goal_position_tolerance_ = getOrDeclareParam("goal_position_tolerance", 0.01);
            goal_orientation_tolerance_ = getOrDeclareParam("goal_orientation_tolerance", 0.2);
            cartesian_default_max_step_ = getOrDeclareParam("cartesian_default_max_step", 0.01);
            cartesian_default_jump_threshold_ = getOrDeclareParam("cartesian_default_jump_threshold", 0.0);
            cartesian_default_min_fraction_ = getOrDeclareParam("cartesian_default_min_fraction", 0.95);

            apply_workspace_limits_ = getOrDeclareParam("apply_workspace_limits", true);
            workspace_x_min_ = getOrDeclareParam("workspace_x_min", -0.6);
            workspace_x_max_ = getOrDeclareParam("workspace_x_max", 0.6);
            workspace_y_min_ = getOrDeclareParam("workspace_y_min", -2.0);
            workspace_y_max_ = getOrDeclareParam("workspace_y_max", 2.0);
            workspace_z_min_ = getOrDeclareParam("workspace_z_min", 0.04);
            workspace_z_max_ = getOrDeclareParam("workspace_z_max", 2.0);

            apply_joint_limit_avoidance_ = getOrDeclareParam("apply_joint_limit_avoidance", true);
            joint_limit_margin_ = getOrDeclareParam("joint_limit_margin", 0.15);
            joint_limit_weight_ = getOrDeclareParam("joint_limit_weight", 1.0);

            motion_goal_topic_ = getOrDeclareParam("motion_goal_topic",
                                                   std::string("/task_state/motion_goal"));
            motion_result_topic_ = getOrDeclareParam("motion_result_topic",
                                                     std::string("/task_state/motion_result"));
            operations_status_topic_ =
                getOrDeclareParam("operations_status_topic", std::string("/operations_master/status"));

            playback_mode_name_ = getOrDeclareParam("playback_mode", std::string("action"));
            playback_action_name_ = getOrDeclareParam("playback_action_name",
                                                      std::string("/trajectory_playback/execute"));
            playback_server_timeout_ = getOrDeclareParam("playback_server_timeout", 2.0);
            playback_initial_speed_scale_ = getOrDeclareParam("playback_initial_speed_scale", 1.0);

            const std::string normalized_mode = normalizeMode(playback_mode_name_);
            if (normalized_mode == "legacy" || normalized_mode == "command_estimator")
            {
                playback_mode_ = PlaybackMode::Legacy;
            }
            else
            {
                playback_mode_ = PlaybackMode::Action;
                playback_mode_name_ = "action";
            }

            servo_trajectory_topic_ = getOrDeclareParam("servo_trajectory_topic",
                                                        std::string("/command_estimator/trajectory"));
            servo_play_topic_ = getOrDeclareParam("servo_play_topic", std::string("/command_estimator/play"));
            servo_ready_topic_ = getOrDeclareParam("servo_ready_topic", std::string("/command_estimator/ready"));
            servo_done_topic_ = getOrDeclareParam("servo_done_topic", std::string("/command_estimator/done"));
            servo_ready_timeout_ = getOrDeclareParam("servo_ready_timeout", 2.0);
            servo_execute_timeout_ = getOrDeclareParam("servo_execute_timeout", 15.0);

            use_sim_time_ = getOrDeclareParam("use_sim_time", false);
            load_gripper_ = getOrDeclareParam("load_gripper", true);
            use_action_gripper_ = getOrDeclareParam("use_action_gripper", false);
            use_fake_hardware_ = getOrDeclareParam("use_fake_hardware", false);
            gripper_ns_ = getOrDeclareParam("gripper_ns", std::string("franka_gripper"));
            gripper_speed_ = getOrDeclareParam("gripper_speed", 0.1);
            gripper_close_effort_ = getOrDeclareParam("gripper_force", 20.0);
            gripper_open_effort_ = getOrDeclareParam("gripper_open_effort", 5.0);
            gripper_eps_inner_ = getOrDeclareParam("gripper_eps_inner", 0.002);
            gripper_eps_outer_ = getOrDeclareParam("gripper_eps_outer", 0.002);
            gripper_open_width_ = getOrDeclareParam("gripper_open_width", 0.08);
            gripper_close_width_ = getOrDeclareParam("gripper_close_width", 0.02);
            gripper_home_on_start_ = getOrDeclareParam("gripper_home_on_start", true);
            gripper_broadcast_all_ = getOrDeclareParam("gripper_broadcast_all", true);

            mode_topic_ = getOrDeclareParam("mode_topic", std::string("/task_state/mode"));

            goal_sub_ = create_subscription<lxv_bringup::msg::PhaseTarget>(
                motion_goal_topic_, rclcpp::QoS(10),
                std::bind(&MotionExecutorNode::onGoal, this, std::placeholders::_1));
            operations_status_sub_ = create_subscription<lxv_bringup::msg::OperationStatus>(
                operations_status_topic_, rclcpp::QoS(10),
                std::bind(&MotionExecutorNode::onOperationStatus, this, std::placeholders::_1));

            result_pub_ = create_publisher<std_msgs::msg::String>(motion_result_topic_, rclcpp::QoS(10));

            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            if (playback_mode_ == PlaybackMode::Legacy)
            {
                auto handshake_qos = rclcpp::QoS(1).reliable();
                trajectory_pub_ = create_publisher<moveit_msgs::msg::RobotTrajectory>(
                    servo_trajectory_topic_, latched_qos);
                play_pub_ = create_publisher<std_msgs::msg::Bool>(
                    servo_play_topic_, rclcpp::QoS(10));
                ready_sub_ = create_subscription<std_msgs::msg::Empty>(
                    servo_ready_topic_, handshake_qos,
                    std::bind(&MotionExecutorNode::onServoReady, this, std::placeholders::_1));
                done_sub_ = create_subscription<std_msgs::msg::Empty>(
                    servo_done_topic_, handshake_qos,
                    std::bind(&MotionExecutorNode::onServoDone, this, std::placeholders::_1));
            }

            mode_sub_ = create_subscription<std_msgs::msg::String>(
                mode_topic_, latched_qos,
                std::bind(&MotionExecutorNode::onMode, this, std::placeholders::_1));
        }

        bool initialize()
        {
            RCLCPP_INFO(get_logger(), "Waiting for MoveIt to initialize...");
            rclcpp::sleep_for(std::chrono::seconds(3));

            move_group_ = std::make_unique<moveit::planning_interface::MoveGroupInterface>(shared_from_this(),
                                                                                          arm_group_);
            if (!eef_link_.empty())
            {
                move_group_->setEndEffectorLink(eef_link_);
            }
            if (!reference_frame_.empty())
            {
                move_group_->setPoseReferenceFrame(reference_frame_);
            }
            move_group_->setPlanningTime(planning_time_);
            move_group_->setNumPlanningAttempts(num_planning_attempts_);
            move_group_->allowReplanning(allow_replanning_);
            if (!planning_pipeline_id_.empty())
            {
                move_group_->setPlanningPipelineId(planning_pipeline_id_);
            }
            if (!planner_id_.empty())
            {
                move_group_->setPlannerId(planner_id_);
            }

            configureWorkspace();
            configureJointLimitAvoidance();

            RCLCPP_INFO(get_logger(),
                        "MoveIt planning setup: pipeline='%s', planner='%s', approximate_joint_target=%s",
                        planning_pipeline_id_.c_str(),
                        planner_id_.c_str(),
                        use_approximate_joint_target_ ? "true" : "false");

            if (playback_mode_ == PlaybackMode::Action)
            {
                playback_action_client_ =
                    rclcpp_action::create_client<ExecuteTrajectoryPlaybackAction>(shared_from_this(),
                                                                                  playback_action_name_);
                RCLCPP_INFO(get_logger(), "Playback mode: action (%s)",
                            playback_action_name_.c_str());
            }
            else
            {
                RCLCPP_INFO(get_logger(), "Playback mode: legacy command_estimator topics");
            }

            setupGripper();
            return true;
        }

    private:
        enum class PlaybackMode
        {
            Legacy,
            Action
        };

        struct MotionProfile
        {
            std::string mode;
            double cartesian_max_step{0.0};
            double cartesian_jump_threshold{0.0};
            double cartesian_min_fraction{0.0};
            double velocity_scaling{0.0};
            double acceleration_scaling{0.0};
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

        void configureWorkspace()
        {
            if (!apply_workspace_limits_)
            {
                return;
            }
            if (!(workspace_x_min_ < workspace_x_max_ && workspace_y_min_ < workspace_y_max_ &&
                  workspace_z_min_ < workspace_z_max_))
            {
                RCLCPP_WARN(get_logger(),
                            "Workspace limits invalid (xmin<xmax, ymin<ymax, zmin<zmax required). "
                            "Skipping workspace constraints.");
                return;
            }
            move_group_->setWorkspace(workspace_x_min_, workspace_y_min_, workspace_z_min_,
                                      workspace_x_max_, workspace_y_max_, workspace_z_max_);
        }

        void configureJointLimitAvoidance()
        {
            if (!apply_joint_limit_avoidance_)
            {
                return;
            }
            const auto robot_model = move_group_->getRobotModel();
            if (!robot_model)
            {
                RCLCPP_WARN(get_logger(), "No robot model available to configure joint limit avoidance.");
                return;
            }
            const auto *jmg = robot_model->getJointModelGroup(arm_group_);
            if (!jmg)
            {
                RCLCPP_WARN(get_logger(), "No joint model group '%s' for joint limit avoidance.", arm_group_.c_str());
                return;
            }

            moveit_msgs::msg::Constraints constraints;
            constraints.name = "joint_limit_avoidance";
            for (const auto &var_name : jmg->getVariableNames())
            {
                const auto &bounds = robot_model->getVariableBounds(var_name);
                if (!bounds.position_bounded_)
                {
                    continue;
                }

                const double min_pos = bounds.min_position_;
                const double max_pos = bounds.max_position_;
                const double range = max_pos - min_pos;
                if (range <= 0.0)
                {
                    continue;
                }
                if (joint_limit_margin_ * 2.0 >= range)
                {
                    RCLCPP_WARN(get_logger(),
                                "Joint '%s' range %.3f rad too small for margin %.3f rad. Skipping constraint.",
                                var_name.c_str(), range, joint_limit_margin_);
                    continue;
                }

                const double mid = 0.5 * (min_pos + max_pos);
                moveit_msgs::msg::JointConstraint joint_constraint;
                joint_constraint.joint_name = var_name;
                joint_constraint.position = mid;
                joint_constraint.tolerance_below = mid - (min_pos + joint_limit_margin_);
                joint_constraint.tolerance_above = (max_pos - joint_limit_margin_) - mid;
                joint_constraint.weight = joint_limit_weight_;
                constraints.joint_constraints.push_back(joint_constraint);
            }

            if (constraints.joint_constraints.empty())
            {
                RCLCPP_WARN(get_logger(), "No joint constraints created for joint limit avoidance.");
                return;
            }

            move_group_->setPathConstraints(constraints);
        }

        void onGoal(const lxv_bringup::msg::PhaseTarget::SharedPtr msg)
        {
            if (!move_group_)
            {
                publishResult(msg->phase, "failed");
                return;
            }
            if (manual_mode_.load())
            {
                RCLCPP_WARN(get_logger(),
                            "Ignoring motion goal '%s' while in manual mode",
                            msg->phase.c_str());
                publishResult(msg->phase, "aborted_manual");
                return;
            }
            if (msg->phase == "PRE_GRASP")
            {
                pending_grasp_retry_.store(false);
                skip_grasp_motion_once_.store(false);
            }
            if (skip_grasp_motion_once_.load() && msg->phase != "GRASP")
            {
                pending_grasp_retry_.store(false);
                skip_grasp_motion_once_.store(false);
            }
            if (busy_.exchange(true))
            {
                publishResult(msg->phase, "busy");
                return;
            }
            abort_requested_.store(false);

            startExecution(msg->phase,
                           msg->target,
                           profileFromGoal(*msg),
                           msg->joint_names,
                           msg->joint_positions);
        }

        void onOperationStatus(const lxv_bringup::msg::OperationStatus::SharedPtr msg)
        {
            if (!msg->active)
            {
                return;
            }
            if (!(msg->abort_motion || msg->requires_manual))
            {
                return;
            }
            if (abort_requested_.exchange(true))
            {
                return;
            }
            RCLCPP_WARN(get_logger(),
                        "Aborting active motion from operations status "
                        "(source='%s', category='%s', code='%s')",
                        msg->source.c_str(), msg->category.c_str(), msg->code.c_str());
            if (move_group_)
            {
                move_group_->stop();
                move_group_->clearPoseTargets();
            }
            stopActivePlayback();
            exec_cv_.notify_all();
        }

        void onMode(const std_msgs::msg::String::SharedPtr msg)
        {
            const bool manual = (msg->data == "manual");
            const bool was_manual = manual_mode_.exchange(manual);
            if (manual == was_manual)
            {
                return;
            }
            if (manual)
            {
                abort_requested_.store(true);
                if (move_group_)
                {
                    move_group_->stop();
                    move_group_->clearPoseTargets();
                }
                stopActivePlayback();
                exec_cv_.notify_all();
            }
            else
            {
                abort_requested_.store(false);
                if (was_manual)
                {
                    if (msg->data == "auto")
                    {
                        if (pending_grasp_retry_.load())
                        {
                            skip_grasp_motion_once_.store(true);
                        }
                    }
                    else
                    {
                        pending_grasp_retry_.store(false);
                        skip_grasp_motion_once_.store(false);
                    }
                }
            }
        }

        void onServoReady(const std_msgs::msg::Empty::SharedPtr /*msg*/)
        {
            std::lock_guard<std::mutex> lock(exec_mutex_);
            ready_received_ = true;
            exec_cv_.notify_all();
        }

        void onServoDone(const std_msgs::msg::Empty::SharedPtr /*msg*/)
        {
            std::lock_guard<std::mutex> lock(exec_mutex_);
            done_received_ = true;
            exec_cv_.notify_all();
        }

        void stopActivePlayback()
        {
            if (playback_mode_ == PlaybackMode::Legacy)
            {
                publishLegacyPlay(false);
                return;
            }
            requestPlaybackCancel();
        }

        void publishLegacyPlay(bool play)
        {
            if (!play_pub_)
            {
                return;
            }
            std_msgs::msg::Bool play_msg;
            play_msg.data = play;
            play_pub_->publish(play_msg);
        }

        void requestPlaybackCancel()
        {
            if (!playback_action_client_)
            {
                return;
            }
            std::shared_ptr<ExecuteTrajectoryPlaybackGoalHandle> goal_handle;
            {
                std::lock_guard<std::mutex> lock(playback_goal_mutex_);
                goal_handle = active_playback_goal_handle_;
            }
            if (!goal_handle)
            {
                return;
            }
            (void)playback_action_client_->async_cancel_goal(goal_handle);
        }

        void clearPlaybackGoalHandle()
        {
            std::lock_guard<std::mutex> lock(playback_goal_mutex_);
            active_playback_goal_handle_.reset();
        }

        MotionProfile profileFromGoal(const lxv_bringup::msg::PhaseTarget &msg) const
        {
            MotionProfile profile;
            profile.mode = normalizeMode(msg.motion_mode);
            profile.cartesian_max_step = msg.cartesian_max_step;
            profile.cartesian_jump_threshold = msg.cartesian_jump_threshold;
            profile.cartesian_min_fraction = msg.cartesian_min_fraction;
            profile.velocity_scaling = msg.velocity_scaling;
            profile.acceleration_scaling = msg.acceleration_scaling;
            return profile;
        }

        bool isCartesianMode(const std::string &mode) const
        {
            return mode == "cartesian" || mode == "cartesian_pose" || mode == "linear";
        }

        double resolveScaling(double override_value, double default_value) const
        {
            if (override_value > 0.0 && override_value <= 1.0)
            {
                return override_value;
            }
            return default_value;
        }

        double resolvePositive(double override_value, double default_value) const
        {
            if (override_value > 0.0)
            {
                return override_value;
            }
            return default_value;
        }

        bool executeTrajectory(const moveit_msgs::msg::RobotTrajectory &trajectory)
        {
            double planned_duration_sec = 0.0;
            if (!trajectory.joint_trajectory.points.empty())
            {
                const auto &last_point = trajectory.joint_trajectory.points.back();
                planned_duration_sec =
                    static_cast<double>(last_point.time_from_start.sec) +
                    static_cast<double>(last_point.time_from_start.nanosec) * 1e-9;
            }

            double execute_timeout_sec = servo_execute_timeout_;
            if (planned_duration_sec > 0.0)
            {
                const double min_timeout = planned_duration_sec + 2.0;
                if (execute_timeout_sec < min_timeout)
                {
                    execute_timeout_sec = min_timeout;
                }
            }

            if (playback_mode_ == PlaybackMode::Legacy)
            {
                return executeTrajectoryLegacy(trajectory, execute_timeout_sec, planned_duration_sec);
            }
            return executeTrajectoryAction(trajectory, execute_timeout_sec, planned_duration_sec);
        }

        bool executeCartesianTarget(const std::string &phase,
                                    const geometry_msgs::msg::PoseStamped &target,
                                    const MotionProfile &profile)
        {
            if (!target.header.frame_id.empty())
            {
                move_group_->setPoseReferenceFrame(target.header.frame_id);
            }
            else if (!reference_frame_.empty())
            {
                move_group_->setPoseReferenceFrame(reference_frame_);
            }

            std::vector<geometry_msgs::msg::Pose> waypoints;
            waypoints.push_back(target.pose);

            moveit_msgs::msg::RobotTrajectory trajectory;
            const double eef_step =
                resolvePositive(profile.cartesian_max_step, cartesian_default_max_step_);
            const double min_fraction =
                resolvePositive(profile.cartesian_min_fraction, cartesian_default_min_fraction_);

            if (profile.cartesian_jump_threshold > 0.0 || cartesian_default_jump_threshold_ > 0.0)
            {
                RCLCPP_WARN(get_logger(),
                            "Cartesian jump threshold is configured but ignored by current MoveIt API.");
            }
            const double fraction = move_group_->computeCartesianPath(
                waypoints, eef_step, trajectory, true);
            if (fraction < min_fraction || trajectory.joint_trajectory.points.empty())
            {
                RCLCPP_WARN(get_logger(),
                            "Cartesian planning for phase '%s' failed (fraction=%.3f < %.3f)",
                            phase.c_str(), fraction, min_fraction);
                return false;
            }

            return executeTrajectory(trajectory);
        }

        void startExecution(const std::string &phase,
                            const geometry_msgs::msg::PoseStamped &target,
                            const MotionProfile &profile,
                            const std::vector<std::string> &joint_names,
                            const std::vector<double> &joint_positions)
        {
            busy_.store(true);
            std::thread([this, target, phase, profile, joint_names, joint_positions]() {
                bool motion_ok = true;
                if (phase == "GRASP" && skip_grasp_motion_once_.exchange(false))
                {
                    RCLCPP_INFO(get_logger(),
                                "Skipping motion for GRASP after manual resume; executing gripper close only");
                }
                else
                {
                    motion_ok = executeTarget(phase, target, profile, joint_names, joint_positions);
                }

                std::string status = "failed";
                if (!motion_ok)
                {
                    status = "motion_failed";
                }
                else
                {
                    const bool gripper_ok = executeGripperForPhase(phase);
                    if (gripper_ok)
                    {
                        status = "success";
                    }
                    else if (phase == "GRASP")
                    {
                        status = "grasp_failed";
                    }
                    else
                    {
                        status = "gripper_failed";
                    }
                }

                publishResult(phase, status);
                abort_requested_.store(manual_mode_.load());
                busy_.store(false);
            }).detach();
        }

        bool executeTarget(const std::string &phase,
                           const geometry_msgs::msg::PoseStamped &target,
                           const MotionProfile &profile,
                           const std::vector<std::string> &joint_names,
                           const std::vector<double> &joint_positions)
        {
            const double phase_velocity_scaling = resolveScaling(profile.velocity_scaling, velocity_scaling_);
            const double phase_acceleration_scaling =
                resolveScaling(profile.acceleration_scaling, acceleration_scaling_);
            move_group_->setMaxVelocityScalingFactor(phase_velocity_scaling);
            move_group_->setMaxAccelerationScalingFactor(phase_acceleration_scaling);
            move_group_->setGoalJointTolerance(goal_joint_tolerance_);
            move_group_->setGoalPositionTolerance(goal_position_tolerance_);
            move_group_->setGoalOrientationTolerance(goal_orientation_tolerance_);

            move_group_->setStartStateToCurrentState();

            bool target_set = false;
            if (use_named_target_for_homing_ && !homing_named_target_.empty() && phase == homing_phase_name_)
            {
                target_set = move_group_->setNamedTarget(homing_named_target_);
                if (!target_set)
                {
                    RCLCPP_WARN(get_logger(),
                                "Named homing target '%s' was not found; falling back to pose target",
                                homing_named_target_.c_str());
                }
            }

            const bool has_joint_target = !joint_positions.empty();
            if (!target_set && has_joint_target)
            {
                if (!joint_names.empty() && joint_names.size() != joint_positions.size())
                {
                    RCLCPP_WARN(get_logger(),
                                "Phase '%s' joint target ignored because joint_names (%zu) "
                                "and joint_positions (%zu) sizes differ",
                                phase.c_str(),
                                joint_names.size(),
                                joint_positions.size());
                    return false;
                }

                if (!joint_names.empty())
                {
                    std::map<std::string, double> joint_target_map;
                    for (size_t i = 0; i < joint_names.size(); ++i)
                    {
                        joint_target_map[joint_names[i]] = joint_positions[i];
                    }
                    target_set = move_group_->setJointValueTarget(joint_target_map);
                }
                else
                {
                    target_set = move_group_->setJointValueTarget(joint_positions);
                }

                if (!target_set)
                {
                    RCLCPP_WARN(get_logger(),
                                "Joint-space target setup failed for phase '%s'",
                                phase.c_str());
                }
            }

            const bool use_cartesian = isCartesianMode(profile.mode);
            if (!target_set && use_cartesian)
            {
                return executeCartesianTarget(phase, target, profile);
            }

            if (!target_set)
            {
                if (!target.header.frame_id.empty())
                {
                    move_group_->setPoseReferenceFrame(target.header.frame_id);
                }
                else if (!reference_frame_.empty())
                {
                    move_group_->setPoseReferenceFrame(reference_frame_);
                }

                if (use_approximate_joint_target_)
                {
                    std::vector<std::string> candidate_ee_links;
                    if (!eef_link_.empty())
                    {
                        candidate_ee_links.push_back(eef_link_);
                    }

                    const std::string move_group_ee_link = move_group_->getEndEffectorLink();
                    if (!move_group_ee_link.empty() && move_group_ee_link != eef_link_)
                    {
                        candidate_ee_links.push_back(move_group_ee_link);
                    }

                    for (const auto &ee_link : candidate_ee_links)
                    {
                        target_set = move_group_->setApproximateJointValueTarget(target.pose, ee_link);
                        if (target_set)
                        {
                            break;
                        }
                    }

                    if (!target_set)
                    {
                        target_set = move_group_->setApproximateJointValueTarget(target.pose);
                    }
                    if (!target_set)
                    {
                        RCLCPP_WARN(get_logger(),
                                    "Approximate IK target failed for phase '%s'; falling back to pose target planning",
                                    phase.c_str());
                    }
                }
                if (!target_set)
                {
                    move_group_->setPoseTarget(target.pose);
                }
            }

            moveit::planning_interface::MoveGroupInterface::Plan plan;
            const auto plan_result = move_group_->plan(plan);
            if (plan_result != moveit::core::MoveItErrorCode::SUCCESS)
            {
                move_group_->clearPoseTargets();
                return false;
            }
            const bool completed = executeTrajectory(plan.trajectory);
            move_group_->clearPoseTargets();
            return completed;
        }

        bool executeTrajectoryLegacy(const moveit_msgs::msg::RobotTrajectory &trajectory,
                                     double execute_timeout_sec,
                                     double planned_duration_sec)
        {
            if (!trajectory_pub_ || !play_pub_)
            {
                RCLCPP_ERROR(get_logger(), "Legacy playback selected but command_estimator topics are not configured");
                return false;
            }

            {
                std::lock_guard<std::mutex> lock(exec_mutex_);
                ready_received_ = false;
                done_received_ = false;
            }

            trajectory_pub_->publish(trajectory);

            if (!waitForFlag(ready_received_, servo_ready_timeout_))
            {
                if (abort_requested_.load())
                {
                    RCLCPP_WARN(get_logger(),
                                "Legacy playback aborted while waiting for ready signal");
                }
                else
                {
                    RCLCPP_WARN(get_logger(),
                                "Timed out waiting %.2fs for ready signal on '%s'",
                                servo_ready_timeout_, servo_ready_topic_.c_str());
                }
                return false;
            }

            publishLegacyPlay(true);
            const bool completed = waitForFlag(done_received_, execute_timeout_sec);
            if (!completed)
            {
                if (abort_requested_.load())
                {
                    RCLCPP_WARN(get_logger(),
                                "Legacy playback aborted while waiting for done signal");
                }
                else
                {
                    RCLCPP_WARN(get_logger(),
                                "Timed out waiting %.2fs for done signal on '%s' (planned duration %.2fs)",
                                execute_timeout_sec, servo_done_topic_.c_str(), planned_duration_sec);
                }
            }
            publishLegacyPlay(false);
            return completed;
        }

        bool executeTrajectoryAction(const moveit_msgs::msg::RobotTrajectory &trajectory,
                                     double execute_timeout_sec,
                                     double planned_duration_sec)
        {
            if (!playback_action_client_)
            {
                RCLCPP_ERROR(get_logger(), "Playback action mode selected but action client is not configured");
                return false;
            }

            const double wait_timeout =
                (playback_server_timeout_ > 0.0) ? playback_server_timeout_ : servo_ready_timeout_;
            if (!playback_action_client_->wait_for_action_server(std::chrono::duration<double>(wait_timeout)))
            {
                RCLCPP_WARN(get_logger(),
                            "Timed out waiting %.2fs for playback action server '%s'",
                            wait_timeout, playback_action_name_.c_str());
                return false;
            }

            ExecuteTrajectoryPlaybackAction::Goal goal;
            goal.trajectory = trajectory;
            goal.start_paused = false;
            goal.initial_direction = 1;
            goal.initial_speed_scale = static_cast<float>(std::max(0.0, playback_initial_speed_scale_));
            goal.done_error_tolerance = 0.0f;
            goal.done_velocity_tolerance = 0.0f;

            auto goal_future = playback_action_client_->async_send_goal(goal);
            if (goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
            {
                RCLCPP_WARN(get_logger(),
                            "Timed out sending goal to playback action '%s'",
                            playback_action_name_.c_str());
                return false;
            }

            auto goal_handle = goal_future.get();
            if (!goal_handle)
            {
                RCLCPP_WARN(get_logger(), "Playback action goal rejected by server '%s'",
                            playback_action_name_.c_str());
                return false;
            }

            {
                std::lock_guard<std::mutex> lock(playback_goal_mutex_);
                active_playback_goal_handle_ = goal_handle;
            }

            auto result_future = playback_action_client_->async_get_result(goal_handle);
            const auto wait_step = std::chrono::milliseconds(50);
            const auto deadline =
                std::chrono::steady_clock::now() + std::chrono::duration<double>(execute_timeout_sec);

            bool timed_out = false;
            bool aborted = false;
            while (rclcpp::ok())
            {
                if (result_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
                {
                    break;
                }

                if (abort_requested_.load())
                {
                    aborted = true;
                    requestPlaybackCancel();
                    break;
                }

                if (execute_timeout_sec > 0.0 && std::chrono::steady_clock::now() >= deadline)
                {
                    timed_out = true;
                    requestPlaybackCancel();
                    break;
                }

                std::this_thread::sleep_for(wait_step);
            }

            if (result_future.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
            {
                clearPlaybackGoalHandle();
                if (timed_out)
                {
                    RCLCPP_WARN(get_logger(),
                                "Timed out waiting %.2fs for playback action result '%s' (planned duration %.2fs)",
                                execute_timeout_sec, playback_action_name_.c_str(), planned_duration_sec);
                }
                else if (aborted)
                {
                    RCLCPP_WARN(get_logger(),
                                "Playback action aborted while waiting for result");
                }
                else
                {
                    RCLCPP_WARN(get_logger(),
                                "Playback action did not return a result before timeout after execution");
                }
                return false;
            }

            const auto wrapped = result_future.get();
            clearPlaybackGoalHandle();
            const bool action_success = (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) &&
                                        wrapped.result && wrapped.result->success;
            if (action_success)
            {
                return true;
            }

            if (wrapped.result)
            {
                RCLCPP_WARN(get_logger(),
                            "Playback action failed (result_code=%d, status='%s')",
                            static_cast<int>(wrapped.code),
                            wrapped.result->status.c_str());
            }
            else
            {
                RCLCPP_WARN(get_logger(),
                            "Playback action failed (result_code=%d, empty result)",
                            static_cast<int>(wrapped.code));
            }

            if (timed_out)
            {
                RCLCPP_WARN(get_logger(),
                            "Playback action timed out after %.2fs (planned duration %.2fs)",
                            execute_timeout_sec, planned_duration_sec);
            }
            if (aborted)
            {
                RCLCPP_WARN(get_logger(), "Playback action aborted due to operations/manual mode");
            }
            return false;
        }

        bool waitForFlag(bool &flag, double timeout_sec)
        {
            if (timeout_sec <= 0.0)
            {
                return !abort_requested_.load();
            }
            std::unique_lock<std::mutex> lock(exec_mutex_);
            if (flag)
            {
                return true;
            }
            const auto timeout = std::chrono::duration<double>(timeout_sec);
            exec_cv_.wait_for(lock, timeout, [&flag, this]() { return flag || abort_requested_.load(); });
            if (abort_requested_.load())
            {
                return false;
            }
            return flag;
        }

        void publishResult(const std::string &phase, const std::string &status)
        {
            std_msgs::msg::String msg;
            msg.data = phase + ":" + status;
            result_pub_->publish(msg);
        }

        void setupGripper()
        {
            if (!use_action_gripper_ || !load_gripper_)
            {
                return;
            }

            const bool is_gazebo = use_sim_time_ && !use_fake_hardware_;

            if (is_gazebo)
            {
                const std::string gripper_traj_action = "/" + arm_id_ + "_gripper_controller/follow_joint_trajectory";
                gripper_joint_traj_client_ = rclcpp_action::create_client<FollowJointTrajectoryAction>(
                    shared_from_this(), gripper_traj_action);
                RCLCPP_INFO(get_logger(), "Created Gazebo gripper trajectory action client: %s",
                            gripper_traj_action.c_str());
            }
            else if (!use_fake_hardware_)
            {
                const std::string homing_name = gripper_ns_ + "/homing";
                const std::string grasp_name = gripper_ns_ + "/grasp";
                const std::string move_name = gripper_ns_ + "/move";

                franka_homing_client_ = rclcpp_action::create_client<FrankaHomingAction>(shared_from_this(), homing_name);
                franka_grasp_client_ = rclcpp_action::create_client<FrankaGraspAction>(shared_from_this(), grasp_name);
                franka_move_client_ = rclcpp_action::create_client<FrankaMoveAction>(shared_from_this(), move_name);

                RCLCPP_INFO(get_logger(), "Created Franka gripper action clients in ns '%s'", gripper_ns_.c_str());
            }
            else
            {
                const std::string gripper_action_name = "/" + arm_id_ + "_gripper_controller/gripper_cmd";
                gripper_action_client_ = rclcpp_action::create_client<GripperCommandAction>(shared_from_this(),
                                                                                           gripper_action_name);
                RCLCPP_INFO(get_logger(), "Created generic gripper action client for: %s",
                            gripper_action_name.c_str());
            }

            gripper_params_.speed = gripper_speed_;
            gripper_params_.force = gripper_close_effort_;
            gripper_params_.eps_inner = gripper_eps_inner_;
            gripper_params_.eps_outer = gripper_eps_outer_;
            if (is_gazebo || use_fake_hardware_)
            {
                gripper_params_.server_wait = std::chrono::seconds(2);
                gripper_params_.result_wait = std::chrono::seconds(10);
            }

            const std::string finger_joint_name = arm_id_ + "_finger_joint1";
            gripper_interface_ = std::make_unique<lxv_bringup::FrankaGripperInterface>(
                *this,
                gripper_joint_traj_client_,
                gripper_action_client_,
                franka_grasp_client_,
                franka_move_client_,
                franka_homing_client_,
                finger_joint_name,
                gripper_broadcast_all_);

            if (gripper_home_on_start_ && franka_homing_client_)
            {
                if (!gripper_interface_->home(gripper_params_))
                {
                    RCLCPP_WARN(get_logger(), "Gripper homing reported failure");
                }
            }
        }

        bool executeGripperForPhase(const std::string &phase)
        {
            if (!use_action_gripper_ || !gripper_interface_)
            {
                return true;
            }

            if (phase == "PRE_GRASP")
            {
                RCLCPP_INFO(get_logger(), "Opening gripper before grasp (width=%.3f)", gripper_open_width_);
                return gripper_interface_->open(gripper_open_width_, gripper_params_, gripper_open_effort_);
            }

            if (phase == "GRASP")
            {
                RCLCPP_INFO(get_logger(), "Closing gripper (width=%.3f, effort=%.1f)",
                            gripper_close_width_, gripper_close_effort_);
                const bool close_ok =
                    gripper_interface_->close(gripper_close_width_, gripper_params_, gripper_close_effort_);
                if (close_ok)
                {
                    pending_grasp_retry_.store(false);
                    return true;
                }

                pending_grasp_retry_.store(true);
                RCLCPP_WARN(get_logger(), "Grasp failed; reopening gripper before handing over to manual");
                if (!gripper_interface_->open(gripper_open_width_, gripper_params_, gripper_open_effort_))
                {
                    RCLCPP_WARN(get_logger(), "Failed to reopen gripper after grasp failure");
                }
                return false;
            }

            if (phase == "PLACE")
            {
                RCLCPP_INFO(get_logger(), "Opening gripper (width=%.3f)", gripper_open_width_);
                return gripper_interface_->open(gripper_open_width_, gripper_params_, gripper_open_effort_);
            }

            return true;
        }

        std::string arm_id_;
        std::string arm_group_;
        std::string eef_link_;
        std::string reference_frame_;
        double planning_time_{5.0};
        int num_planning_attempts_{2};
        double velocity_scaling_{0.3};
        double acceleration_scaling_{0.3};
        bool allow_replanning_{true};
        std::string planning_pipeline_id_{"ompl"};
        std::string planner_id_{"RRTConnectkConfigDefault"};
        bool use_approximate_joint_target_{true};
        bool use_named_target_for_homing_{true};
        std::string homing_phase_name_{"HOMING"};
        std::string homing_named_target_{"ready"};
        double goal_joint_tolerance_{0.01};
        double goal_position_tolerance_{0.01};
        double goal_orientation_tolerance_{0.2};
        double cartesian_default_max_step_{0.01};
        double cartesian_default_jump_threshold_{0.0};
        double cartesian_default_min_fraction_{0.95};

        bool apply_workspace_limits_{true};
        double workspace_x_min_{-0.6};
        double workspace_x_max_{0.6};
        double workspace_y_min_{-2.0};
        double workspace_y_max_{2.0};
        double workspace_z_min_{0.04};
        double workspace_z_max_{2.0};

        bool apply_joint_limit_avoidance_{true};
        double joint_limit_margin_{0.2};
        double joint_limit_weight_{2.0};

        std::string motion_goal_topic_;
        std::string motion_result_topic_;
        std::string operations_status_topic_;

        PlaybackMode playback_mode_{PlaybackMode::Action};
        std::string playback_mode_name_{"action"};
        std::string playback_action_name_;
        double playback_server_timeout_{2.0};
        double playback_initial_speed_scale_{1.0};

        std::string servo_trajectory_topic_;
        std::string servo_play_topic_;
        std::string servo_ready_topic_;
        std::string servo_done_topic_;
        double servo_ready_timeout_{2.0};
        double servo_execute_timeout_{15.0};

        bool use_sim_time_{false};
        bool load_gripper_{true};
        bool use_action_gripper_{false};
        bool use_fake_hardware_{false};
        std::string gripper_ns_;
        double gripper_speed_{0.1};
        double gripper_close_effort_{20.0};
        double gripper_open_effort_{5.0};
        double gripper_eps_inner_{0.002};
        double gripper_eps_outer_{0.002};
        double gripper_open_width_{0.08};
        double gripper_close_width_{0.02};
        bool gripper_home_on_start_{true};
        bool gripper_broadcast_all_{true};
        lxv_bringup::FrankaGripperParams gripper_params_;

        std::string mode_topic_;

        rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr gripper_joint_traj_client_;
        rclcpp_action::Client<GripperCommandAction>::SharedPtr gripper_action_client_;
        rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client_;
        rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client_;
        rclcpp_action::Client<FrankaHomingAction>::SharedPtr franka_homing_client_;
        std::unique_ptr<lxv_bringup::FrankaGripperInterface> gripper_interface_;

        std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
        std::atomic<bool> busy_{false};
        std::atomic<bool> manual_mode_{false};
        std::atomic<bool> abort_requested_{false};
        std::atomic<bool> pending_grasp_retry_{false};
        std::atomic<bool> skip_grasp_motion_once_{false};

        std::mutex exec_mutex_;
        std::condition_variable exec_cv_;
        bool ready_received_{false};
        bool done_received_{false};
        std::mutex playback_goal_mutex_;
        std::shared_ptr<ExecuteTrajectoryPlaybackGoalHandle> active_playback_goal_handle_;

        rclcpp::Subscription<lxv_bringup::msg::PhaseTarget>::SharedPtr goal_sub_;
        rclcpp::Subscription<lxv_bringup::msg::OperationStatus>::SharedPtr operations_status_sub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;

        rclcpp::Publisher<moveit_msgs::msg::RobotTrajectory>::SharedPtr trajectory_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr play_pub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr ready_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr done_sub_;
        rclcpp_action::Client<ExecuteTrajectoryPlaybackAction>::SharedPtr playback_action_client_;
    };
} // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<pick_and_place::MotionExecutorNode>(options);
    if (!node->initialize())
    {
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
