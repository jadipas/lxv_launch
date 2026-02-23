#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/msg/joint_jog.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "lxv_bringup/action/execute_trajectory_playback.hpp"
#include "lxv_bringup/msg/trajectory_playback_control.hpp"
#include "lxv_bringup/msg/trajectory_playback_state.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace pick_and_place
{
    namespace
    {
        double clampValue(double value, double min_value, double max_value)
        {
            return std::max(min_value, std::min(value, max_value));
        }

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

    class TrajectoryPlaybackControllerNode : public rclcpp::Node
    {
    public:
        using ExecuteTrajectoryPlayback = lxv_bringup::action::ExecuteTrajectoryPlayback;
        using GoalHandleExecuteTrajectoryPlayback =
            rclcpp_action::ServerGoalHandle<ExecuteTrajectoryPlayback>;
        using PlaybackStateMsg = lxv_bringup::msg::TrajectoryPlaybackState;

        explicit TrajectoryPlaybackControllerNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("trajectory_playback_controller", options)
        {
            action_name_ = getOrDeclareParam("action_name", std::string("/trajectory_playback/execute"));
            control_topic_ = getOrDeclareParam("control_topic", std::string("/trajectory_playback/control"));
            state_topic_ = getOrDeclareParam("state_topic", std::string("/trajectory_playback/state"));
            joint_state_topic_ = getOrDeclareParam("joint_state_topic", std::string("/joint_states"));
            joint_jog_topic_ = getOrDeclareParam("joint_jog_topic", std::string("/servo_node/delta_joint_cmds"));
            world_frame_ = getOrDeclareParam("world_frame", std::string("world"));

            publish_period_ = getOrDeclareParam("publish_period", 0.01);
            publish_period_ = std::max(1e-3, publish_period_);

            state_timeout_ = getOrDeclareParam("state_timeout", 0.5);
            use_joint_state_header_stamp_ = getOrDeclareParam("use_joint_state_header_stamp", false);
            joint_state_qos_depth_ = static_cast<std::size_t>(
                std::max(1, getOrDeclareParam("joint_state_qos_depth", 10)));
            joint_state_qos_reliable_ = getOrDeclareParam("joint_state_qos_reliable", false);
            merge_partial_joint_states_ = getOrDeclareParam("merge_partial_joint_states", true);

            speed_scale_max_ = getOrDeclareParam("speed_scale_max", 2.0);
            speed_epsilon_ = getOrDeclareParam("speed_epsilon", 1e-3);
            joint_state_invalid_grace_cycles_ = static_cast<std::size_t>(
                std::max(0, getOrDeclareParam("joint_state_invalid_grace_cycles", 8)));

            kp_track_ = getOrDeclareParam("kp_track", 0.8);
            kd_track_ = getOrDeclareParam("kd_track", 0.0);
            filter_alpha_ = clampValue(getOrDeclareParam("filter_alpha", 0.85), 0.0, 1.0);
            a_cmd_max_ = std::max(0.0, getOrDeclareParam("a_cmd_max", 1.0));

            v_max_ = getOrDeclareParam("v_max", std::vector<double>{});
            const double v_max_scalar = getOrDeclareParam("v_max_scalar", 0.3);
            if (v_max_.empty() && v_max_scalar > 0.0)
            {
                v_max_ = {v_max_scalar};
            }

            done_error_tolerance_default_ = std::max(0.0, getOrDeclareParam("done_error_tolerance", 0.08));
            done_velocity_tolerance_default_ = std::max(0.0, getOrDeclareParam("done_velocity_tolerance", 0.05));
            done_settle_cycles_default_ = static_cast<std::size_t>(
                std::max(1, getOrDeclareParam("done_settle_cycles", 5)));

            synth_point_dt_ = std::max(1e-3, getOrDeclareParam("synth_point_dt", publish_period_));
            publish_zero_on_finish_ = getOrDeclareParam("publish_zero_on_finish", true);

            set_servo_command_type_ = getOrDeclareParam("set_servo_command_type", true);
            servo_command_service_ = getOrDeclareParam("servo_command_service",
                                                       std::string("/servo_node/switch_command_type"));
            servo_command_timeout_ = std::max(0.5, getOrDeclareParam("servo_command_timeout", 3.0));

            if (set_servo_command_type_)
            {
                servo_command_client_ =
                    create_client<moveit_msgs::srv::ServoCommandType>(servo_command_service_);
            }

            control_sub_ = create_subscription<lxv_bringup::msg::TrajectoryPlaybackControl>(
                control_topic_, rclcpp::QoS(10),
                std::bind(&TrajectoryPlaybackControllerNode::onControl, this, std::placeholders::_1));
            auto joint_state_qos = rclcpp::QoS(rclcpp::KeepLast(joint_state_qos_depth_));
            if (joint_state_qos_reliable_)
            {
                joint_state_qos.reliable();
            }
            else
            {
                joint_state_qos.best_effort();
            }
            joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
                joint_state_topic_, joint_state_qos,
                std::bind(&TrajectoryPlaybackControllerNode::onJointState, this, std::placeholders::_1));
            state_pub_ = create_publisher<PlaybackStateMsg>(state_topic_, rclcpp::QoS(10));
            joint_jog_pub_ = create_publisher<control_msgs::msg::JointJog>(joint_jog_topic_, rclcpp::QoS(10));

            action_server_ = rclcpp_action::create_server<ExecuteTrajectoryPlayback>(
                this,
                action_name_,
                std::bind(&TrajectoryPlaybackControllerNode::handleGoal, this, std::placeholders::_1,
                          std::placeholders::_2),
                std::bind(&TrajectoryPlaybackControllerNode::handleCancel, this, std::placeholders::_1),
                std::bind(&TrajectoryPlaybackControllerNode::handleAccepted, this, std::placeholders::_1));

            state_timer_ = create_wall_timer(
                std::chrono::duration<double>(publish_period_),
                std::bind(&TrajectoryPlaybackControllerNode::onStateTimer, this));
        }

    private:
        struct PreparedTrajectory
        {
            std::vector<std::string> joint_names;
            std::vector<double> times;
            std::vector<std::vector<double>> positions;
            std::vector<std::vector<double>> velocities;
            double duration = 0.0;
        };

        struct ActiveExecution
        {
            std::string execution_id;
            PreparedTrajectory trajectory;

            uint8_t state = PlaybackStateMsg::STATE_IDLE;
            bool has_trajectory = false;
            bool playing = false;
            bool stop_requested = false;
            int direction = 1;
            double speed_scale = 1.0;

            double tau = 0.0;
            std::size_t nearest_index = 0;

            std::vector<int> joint_state_indices;
            bool joint_state_map_valid = false;

            std::vector<double> qdot_prev;
            std::vector<double> qdot_filtered;

            std::size_t settle_counter = 0;
            std::size_t invalid_state_counter = 0;
            double done_error_tolerance = 0.08;
            double done_velocity_tolerance = 0.05;
            std::size_t done_settle_cycles = 5;

            double terminal_error_norm = std::numeric_limits<double>::infinity();
            double command_speed_norm = 0.0;
            std::string detail;
            rclcpp::Time last_update{0, 0, RCL_ROS_TIME};
        };

        struct JointObservation
        {
            std::vector<double> positions;
            std::vector<double> velocities;
            bool has_velocity = false;
            rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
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

        rclcpp_action::GoalResponse handleGoal(
            const rclcpp_action::GoalUUID & /*uuid*/,
            std::shared_ptr<const ExecuteTrajectoryPlayback::Goal> goal)
        {
            if (!goal)
            {
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (goal->trajectory.joint_trajectory.points.empty() ||
                goal->trajectory.joint_trajectory.joint_names.empty())
            {
                RCLCPP_WARN(get_logger(), "Rejecting playback goal: trajectory is empty");
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (goal->initial_direction == 0)
            {
                RCLCPP_WARN(get_logger(),
                            "Rejecting playback goal: initial_direction must be +1 or -1");
                return rclcpp_action::GoalResponse::REJECT;
            }

            std::lock_guard<std::mutex> lock(exec_mutex_);
            if (active_execution_)
            {
                RCLCPP_WARN(get_logger(), "Rejecting playback goal: another execution is active");
                return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

        rclcpp_action::CancelResponse handleCancel(
            const std::shared_ptr<GoalHandleExecuteTrajectoryPlayback> goal_handle)
        {
            (void)goal_handle;
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        void handleAccepted(
            const std::shared_ptr<GoalHandleExecuteTrajectoryPlayback> goal_handle)
        {
            std::thread([this, goal_handle]() { executeGoal(goal_handle); }).detach();
        }

        void executeGoal(const std::shared_ptr<GoalHandleExecuteTrajectoryPlayback> &goal_handle)
        {
            const auto goal = goal_handle->get_goal();

            PreparedTrajectory prepared;
            std::string error;
            if (!prepareTrajectory(goal->trajectory, prepared, error))
            {
                auto result = std::make_shared<ExecuteTrajectoryPlayback::Result>();
                result->success = false;
                result->status = "invalid_trajectory:" + error;
                result->execution_id = goal->execution_id;
                result->final_progress = 0.0f;
                result->terminal_error_norm = std::numeric_limits<double>::infinity();
                goal_handle->abort(result);
                return;
            }

            if (!ensureJointJogCommandType())
            {
                auto result = std::make_shared<ExecuteTrajectoryPlayback::Result>();
                result->success = false;
                result->status = "servo_command_type_error";
                result->execution_id = goal->execution_id;
                result->final_progress = 0.0f;
                result->terminal_error_norm = std::numeric_limits<double>::infinity();
                goal_handle->abort(result);
                return;
            }

            auto execution = std::make_shared<ActiveExecution>();
            execution->execution_id = goal->execution_id.empty() ? generateExecutionId() : goal->execution_id;
            execution->trajectory = std::move(prepared);
            execution->has_trajectory = true;
            execution->direction = (goal->initial_direction >= 0) ? 1 : -1;
            execution->speed_scale = clampValue(std::max(0.0, static_cast<double>(goal->initial_speed_scale)),
                                                0.0, speed_scale_max_);
            execution->playing = !goal->start_paused && execution->speed_scale > speed_epsilon_;
            execution->tau = (execution->direction > 0) ? 0.0 : execution->trajectory.duration;
            execution->nearest_index = nearestIndexFromTime(execution->trajectory, execution->tau);
            execution->state = execution->playing ? PlaybackStateMsg::STATE_RUNNING
                                                  : PlaybackStateMsg::STATE_PAUSED;
            execution->detail = "Executing trajectory playback";
            execution->done_error_tolerance =
                (goal->done_error_tolerance > 0.0f) ? static_cast<double>(goal->done_error_tolerance)
                                                    : done_error_tolerance_default_;
            execution->done_velocity_tolerance =
                (goal->done_velocity_tolerance > 0.0f) ? static_cast<double>(goal->done_velocity_tolerance)
                                                       : done_velocity_tolerance_default_;
            execution->done_settle_cycles = done_settle_cycles_default_;
            execution->last_update = get_clock()->now();
            execution->qdot_prev.assign(execution->trajectory.joint_names.size(), 0.0);
            execution->qdot_filtered.assign(execution->trajectory.joint_names.size(), 0.0);

            {
                std::lock_guard<std::mutex> lock(exec_mutex_);
                active_execution_ = execution;
            }

            const auto cycle = std::chrono::duration<double>(publish_period_);
            bool success = false;
            bool canceled = false;
            std::string status = "aborted";

            while (rclcpp::ok())
            {
                const rclcpp::Time now = get_clock()->now();

                if (goal_handle->is_canceling())
                {
                    canceled = true;
                    status = "canceled";
                    updateExecutionState(execution, PlaybackStateMsg::STATE_DONE,
                                         "Playback canceled");
                    publishZeroJog(execution->trajectory.joint_names, now);
                    break;
                }

                bool playing = false;
                int direction = 1;
                double speed_scale = 0.0;
                double tau = 0.0;
                {
                    std::lock_guard<std::mutex> lock(exec_mutex_);
                    if (!active_execution_ || active_execution_.get() != execution.get())
                    {
                        status = "internal_preempted";
                        break;
                    }
                    if (execution->stop_requested)
                    {
                        status = "stopped_by_control";
                        execution->state = PlaybackStateMsg::STATE_DONE;
                        execution->playing = false;
                        execution->detail = "Stopped by control command";
                        publishZeroJog(execution->trajectory.joint_names, now);
                        break;
                    }
                    playing = execution->playing;
                    direction = execution->direction;
                    speed_scale = execution->speed_scale;
                    tau = execution->tau;
                }

                JointObservation obs;
                std::string obs_error;
                if (!readJointObservation(*execution, now, obs, obs_error))
                {
                    const bool transient = isTransientObservationError(obs_error);
                    if (transient)
                    {
                        ++execution->invalid_state_counter;
                        if (execution->invalid_state_counter <= joint_state_invalid_grace_cycles_)
                        {
                            {
                                std::lock_guard<std::mutex> lock(exec_mutex_);
                                if (!active_execution_ || active_execution_.get() != execution.get())
                                {
                                    status = "internal_preempted";
                                    break;
                                }
                                execution->command_speed_norm = 0.0;
                                execution->detail = "Waiting for valid joint_state: " + obs_error;
                            }
                            publishZeroJog(execution->trajectory.joint_names, now);
                            auto feedback = std::make_shared<ExecuteTrajectoryPlayback::Feedback>();
                            {
                                std::lock_guard<std::mutex> lock(exec_mutex_);
                                if (!active_execution_ || active_execution_.get() != execution.get())
                                {
                                    status = "internal_preempted";
                                    break;
                                }
                                feedback->state = buildStateMessage(*execution, now);
                            }
                            goal_handle->publish_feedback(feedback);
                            std::this_thread::sleep_for(cycle);
                            continue;
                        }
                    }
                    status = "fault:" + obs_error;
                    updateExecutionState(execution, PlaybackStateMsg::STATE_FAULT, obs_error);
                    publishZeroJog(execution->trajectory.joint_names, now);
                    break;
                }
                execution->invalid_state_counter = 0;

                const double dt = std::max(1e-6, (now - execution->last_update).seconds());
                execution->last_update = now;

                const bool active_motion = playing && speed_scale > speed_epsilon_;
                if (active_motion)
                {
                    const double tau_delta = direction * speed_scale * dt;
                    tau = clampValue(tau + tau_delta, 0.0, execution->trajectory.duration);
                }

                std::vector<double> q_ref;
                std::vector<double> qdot_forward;
                std::size_t nearest_index = 0;
                sampleTrajectory(execution->trajectory, tau, q_ref, qdot_forward, nearest_index);

                const bool at_boundary = (direction > 0)
                                             ? (tau >= execution->trajectory.duration - 1e-6)
                                             : (tau <= 1e-6);

                std::vector<double> qdot_cmd;
                computeCommand(*execution,
                               q_ref,
                               qdot_forward,
                               obs.positions,
                               obs.velocities,
                               obs.has_velocity,
                               dt,
                               active_motion,
                               at_boundary,
                               direction,
                               speed_scale,
                               qdot_cmd);

                double command_speed_norm = vectorNorm(qdot_cmd);
                double terminal_error_norm = endpointErrorNorm(*execution, obs.positions, direction);

                publishJog(execution->trajectory.joint_names, qdot_cmd, now);

                {
                    std::lock_guard<std::mutex> lock(exec_mutex_);
                    if (!active_execution_ || active_execution_.get() != execution.get())
                    {
                        status = "internal_preempted";
                        break;
                    }

                    execution->tau = tau;
                    execution->nearest_index = nearest_index;
                    execution->command_speed_norm = command_speed_norm;
                    execution->terminal_error_norm = terminal_error_norm;

                    if (at_boundary)
                    {
                        if (execution->terminal_error_norm <= execution->done_error_tolerance &&
                            execution->command_speed_norm <= execution->done_velocity_tolerance)
                        {
                            ++execution->settle_counter;
                        }
                        else
                        {
                            execution->settle_counter = 0;
                        }

                        if (execution->settle_counter >= execution->done_settle_cycles)
                        {
                            execution->playing = false;
                            execution->state = PlaybackStateMsg::STATE_DONE;
                            execution->detail = "Trajectory playback completed";
                            status = "completed";
                            success = true;
                        }
                        else
                        {
                            execution->state = PlaybackStateMsg::STATE_COMPLETING;
                            execution->detail = "Settling at trajectory boundary";
                        }
                    }
                    else
                    {
                        execution->settle_counter = 0;
                        execution->state = execution->playing ? PlaybackStateMsg::STATE_RUNNING
                                                              : PlaybackStateMsg::STATE_PAUSED;
                        execution->detail = execution->playing ? "Running" : "Paused";
                    }
                }

                if (at_boundary)
                {
                    if (success && publish_zero_on_finish_)
                    {
                        publishZeroJog(execution->trajectory.joint_names, now);
                    }
                }

                auto feedback = std::make_shared<ExecuteTrajectoryPlayback::Feedback>();
                {
                    std::lock_guard<std::mutex> lock(exec_mutex_);
                    if (!active_execution_ || active_execution_.get() != execution.get())
                    {
                        status = "internal_preempted";
                        break;
                    }
                    feedback->state = buildStateMessage(*execution, now);
                }
                goal_handle->publish_feedback(feedback);

                if (success)
                {
                    break;
                }

                std::this_thread::sleep_for(cycle);
            }

            auto result = std::make_shared<ExecuteTrajectoryPlayback::Result>();
            result->success = success;
            result->status = status;
            result->execution_id = execution->execution_id;
            if (execution->trajectory.duration > 1e-9)
            {
                result->final_progress = static_cast<float>(
                    clampValue(execution->tau / execution->trajectory.duration, 0.0, 1.0));
            }
            else
            {
                result->final_progress = 1.0f;
            }
            result->terminal_error_norm = execution->terminal_error_norm;

            if (canceled)
            {
                goal_handle->canceled(result);
            }
            else if (success)
            {
                goal_handle->succeed(result);
            }
            else
            {
                goal_handle->abort(result);
            }

            std::lock_guard<std::mutex> lock(exec_mutex_);
            if (active_execution_ && active_execution_.get() == execution.get())
            {
                active_execution_.reset();
            }
        }

        bool prepareTrajectory(const moveit_msgs::msg::RobotTrajectory &input,
                               PreparedTrajectory &out,
                               std::string &error) const
        {
            const auto &jt = input.joint_trajectory;
            if (jt.joint_names.empty() || jt.points.empty())
            {
                error = "missing joint names or points";
                return false;
            }

            const std::size_t n = jt.joint_names.size();
            out.joint_names = jt.joint_names;
            out.positions.clear();
            out.velocities.clear();
            out.times.clear();
            out.positions.reserve(jt.points.size());
            out.velocities.reserve(jt.points.size());
            out.times.reserve(jt.points.size());

            bool has_all_velocities = true;
            for (std::size_t i = 0; i < jt.points.size(); ++i)
            {
                const auto &pt = jt.points[i];
                if (pt.positions.size() != n)
                {
                    error = "trajectory point positions size mismatch";
                    return false;
                }

                const double t = static_cast<double>(pt.time_from_start.sec) +
                                 static_cast<double>(pt.time_from_start.nanosec) * 1e-9;
                out.times.push_back(t);
                out.positions.push_back(pt.positions);

                if (pt.velocities.size() == n)
                {
                    out.velocities.push_back(pt.velocities);
                }
                else
                {
                    has_all_velocities = false;
                    out.velocities.emplace_back(n, 0.0);
                }
            }

            bool strictly_increasing = true;
            for (std::size_t i = 1; i < out.times.size(); ++i)
            {
                if (!(out.times[i] > out.times[i - 1]))
                {
                    strictly_increasing = false;
                    break;
                }
            }

            if (!strictly_increasing || out.times.back() <= 1e-9)
            {
                out.times[0] = 0.0;
                for (std::size_t i = 1; i < out.times.size(); ++i)
                {
                    out.times[i] = out.times[i - 1] + synth_point_dt_;
                }
            }

            if (!has_all_velocities)
            {
                for (std::size_t i = 0; i < out.positions.size(); ++i)
                {
                    if (i == 0 && out.positions.size() > 1)
                    {
                        const double dt = std::max(1e-6, out.times[1] - out.times[0]);
                        for (std::size_t j = 0; j < n; ++j)
                        {
                            out.velocities[i][j] = (out.positions[1][j] - out.positions[0][j]) / dt;
                        }
                    }
                    else if (i + 1 == out.positions.size() && out.positions.size() > 1)
                    {
                        const double dt = std::max(1e-6, out.times[i] - out.times[i - 1]);
                        for (std::size_t j = 0; j < n; ++j)
                        {
                            out.velocities[i][j] = (out.positions[i][j] - out.positions[i - 1][j]) / dt;
                        }
                    }
                    else if (out.positions.size() > 2)
                    {
                        const double dt = std::max(1e-6, out.times[i + 1] - out.times[i - 1]);
                        for (std::size_t j = 0; j < n; ++j)
                        {
                            out.velocities[i][j] = (out.positions[i + 1][j] - out.positions[i - 1][j]) / dt;
                        }
                    }
                }
            }

            out.duration = out.times.empty() ? 0.0 : out.times.back();
            if (out.duration <= 1e-9)
            {
                out.duration = synth_point_dt_;
            }
            return true;
        }

        static std::size_t nearestIndexFromTime(const PreparedTrajectory &traj, double tau)
        {
            if (traj.times.empty())
            {
                return 0;
            }
            const double t = clampValue(tau, 0.0, traj.duration);
            auto upper = std::lower_bound(traj.times.begin(), traj.times.end(), t);
            if (upper == traj.times.end())
            {
                return traj.times.size() - 1;
            }
            return static_cast<std::size_t>(std::distance(traj.times.begin(), upper));
        }

        static void sampleTrajectory(const PreparedTrajectory &traj,
                                     double tau,
                                     std::vector<double> &q_ref,
                                     std::vector<double> &qdot_forward,
                                     std::size_t &nearest_index)
        {
            const std::size_t n = traj.joint_names.size();
            q_ref.assign(n, 0.0);
            qdot_forward.assign(n, 0.0);
            nearest_index = 0;

            if (traj.positions.empty())
            {
                return;
            }
            if (traj.positions.size() == 1)
            {
                q_ref = traj.positions.front();
                qdot_forward = traj.velocities.front();
                nearest_index = 0;
                return;
            }

            const double t = clampValue(tau, 0.0, traj.duration);
            auto upper = std::lower_bound(traj.times.begin(), traj.times.end(), t);
            std::size_t idx1 = static_cast<std::size_t>(std::distance(traj.times.begin(), upper));
            if (idx1 == 0)
            {
                idx1 = 1;
            }
            else if (idx1 >= traj.times.size())
            {
                idx1 = traj.times.size() - 1;
            }
            const std::size_t idx0 = idx1 - 1;

            const double t0 = traj.times[idx0];
            const double t1 = traj.times[idx1];
            const double dt = std::max(1e-6, t1 - t0);
            const double alpha = clampValue((t - t0) / dt, 0.0, 1.0);

            for (std::size_t j = 0; j < n; ++j)
            {
                q_ref[j] = (1.0 - alpha) * traj.positions[idx0][j] + alpha * traj.positions[idx1][j];
                qdot_forward[j] = (1.0 - alpha) * traj.velocities[idx0][j] + alpha * traj.velocities[idx1][j];
            }

            nearest_index = (alpha < 0.5) ? idx0 : idx1;
        }

        static bool isTransientObservationError(const std::string &error)
        {
            if (error == "no_joint_state" ||
                error == "joint_state_name_position_size_mismatch" ||
                error == "joint_state_index_out_of_range" ||
                error == "joint_state_map_mismatch")
            {
                return true;
            }
            return error.rfind("missing_joint:", 0) == 0;
        }

        bool readJointObservation(ActiveExecution &execution,
                                  const rclcpp::Time &now,
                                  JointObservation &out,
                                  std::string &error)
        {
            sensor_msgs::msg::JointState js;
            rclcpp::Time receive_time;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                if (!has_joint_state_)
                {
                    error = "no_joint_state";
                    return false;
                }
                js = last_joint_state_;
                receive_time = last_joint_state_receive_time_;
            }

            rclcpp::Time stamp = receive_time;
            if (use_joint_state_header_stamp_ && (js.header.stamp.sec != 0 || js.header.stamp.nanosec != 0))
            {
                stamp = rclcpp::Time(js.header.stamp);
            }

            if (state_timeout_ > 0.0)
            {
                const double age = (now - stamp).seconds();
                if (age > state_timeout_)
                {
                    error = "stale_joint_state";
                    return false;
                }
            }

            if (js.name.size() != js.position.size())
            {
                error = "joint_state_name_position_size_mismatch";
                return false;
            }

            auto rebuild_map = [&]() -> bool {
                execution.joint_state_indices.assign(execution.trajectory.joint_names.size(), -1);
                for (std::size_t i = 0; i < execution.trajectory.joint_names.size(); ++i)
                {
                    const auto it =
                        std::find(js.name.begin(), js.name.end(), execution.trajectory.joint_names[i]);
                    if (it == js.name.end())
                    {
                        error = "missing_joint:" + execution.trajectory.joint_names[i];
                        return false;
                    }
                    const int idx = static_cast<int>(std::distance(js.name.begin(), it));
                    if (idx < 0 || static_cast<std::size_t>(idx) >= js.position.size())
                    {
                        error = "joint_state_index_out_of_range";
                        return false;
                    }
                    execution.joint_state_indices[i] = idx;
                }
                execution.joint_state_map_valid = true;
                return true;
            };

            if (!execution.joint_state_map_valid)
            {
                if (!rebuild_map())
                {
                    return false;
                }
            }

            bool map_mismatch = false;
            for (std::size_t i = 0; i < execution.joint_state_indices.size(); ++i)
            {
                const int idx = execution.joint_state_indices[i];
                if (idx < 0 || static_cast<std::size_t>(idx) >= js.position.size() ||
                    static_cast<std::size_t>(idx) >= js.name.size() ||
                    js.name[idx] != execution.trajectory.joint_names[i])
                {
                    map_mismatch = true;
                    break;
                }
            }

            if (map_mismatch)
            {
                execution.joint_state_map_valid = false;
                if (!rebuild_map())
                {
                    error = (error.empty() ? "joint_state_map_mismatch" : error);
                    return false;
                }
            }

            out.positions.assign(execution.trajectory.joint_names.size(), 0.0);
            out.velocities.assign(execution.trajectory.joint_names.size(), 0.0);
            out.has_velocity = (js.velocity.size() == js.name.size());
            out.stamp = stamp;

            for (std::size_t i = 0; i < execution.joint_state_indices.size(); ++i)
            {
                const int idx = execution.joint_state_indices[i];
                if (idx < 0 || static_cast<std::size_t>(idx) >= js.position.size())
                {
                    error = "joint_state_index_out_of_range";
                    return false;
                }
                out.positions[i] = js.position[idx];
                if (out.has_velocity)
                {
                    out.velocities[i] = js.velocity[idx];
                }
            }
            return true;
        }

        void computeCommand(ActiveExecution &execution,
                            const std::vector<double> &q_ref,
                            const std::vector<double> &qdot_forward,
                            const std::vector<double> &q_meas,
                            const std::vector<double> &qdot_meas,
                            bool has_velocity,
                            double dt,
                            bool active_motion,
                            bool at_boundary,
                            int direction,
                            double speed_scale,
                            std::vector<double> &qdot_cmd)
        {
            const std::size_t n = execution.trajectory.joint_names.size();
            std::vector<double> qdot_target(n, 0.0);

            for (std::size_t j = 0; j < n; ++j)
            {
                const double along = (active_motion && !at_boundary)
                                         ? direction * speed_scale * qdot_forward[j]
                                         : 0.0;
                const double track = kp_track_ * (q_ref[j] - q_meas[j]);
                const double damp = (has_velocity ? kd_track_ * (along - qdot_meas[j]) : 0.0);
                qdot_target[j] = along + track + damp;

                execution.qdot_filtered[j] =
                    filter_alpha_ * execution.qdot_filtered[j] +
                    (1.0 - filter_alpha_) * qdot_target[j];
            }

            qdot_cmd.resize(n, 0.0);
            const double max_delta = a_cmd_max_ * dt;
            for (std::size_t j = 0; j < n; ++j)
            {
                const double delta = clampValue(execution.qdot_filtered[j] - execution.qdot_prev[j],
                                                -max_delta, max_delta);
                qdot_cmd[j] = execution.qdot_prev[j] + delta;
            }

            if (!v_max_.empty())
            {
                if (v_max_.size() == 1)
                {
                    const double limit = std::abs(v_max_.front());
                    for (double &v : qdot_cmd)
                    {
                        v = clampValue(v, -limit, limit);
                    }
                }
                else if (v_max_.size() == n)
                {
                    for (std::size_t j = 0; j < n; ++j)
                    {
                        const double limit = std::abs(v_max_[j]);
                        qdot_cmd[j] = clampValue(qdot_cmd[j], -limit, limit);
                    }
                }
            }

            execution.qdot_prev = qdot_cmd;
        }

        double endpointErrorNorm(const ActiveExecution &execution,
                                 const std::vector<double> &q_meas,
                                 int direction) const
        {
            const auto &traj = execution.trajectory;
            if (traj.positions.empty() || q_meas.size() != traj.joint_names.size())
            {
                return std::numeric_limits<double>::infinity();
            }

            const std::vector<double> &target =
                (direction > 0) ? traj.positions.back() : traj.positions.front();

            double sum = 0.0;
            for (std::size_t i = 0; i < target.size(); ++i)
            {
                const double d = target[i] - q_meas[i];
                sum += d * d;
            }
            return std::sqrt(sum);
        }

        void onControl(const lxv_bringup::msg::TrajectoryPlaybackControl::SharedPtr msg)
        {
            if (!msg)
            {
                return;
            }

            std::lock_guard<std::mutex> lock(exec_mutex_);
            if (!active_execution_)
            {
                return;
            }
            auto &execution = *active_execution_;

            if (!msg->execution_id.empty() && msg->execution_id != execution.execution_id)
            {
                return;
            }

            switch (msg->command)
            {
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_PLAY:
                execution.playing = true;
                execution.state = PlaybackStateMsg::STATE_RUNNING;
                execution.detail = "Play command received";
                break;
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_PAUSE:
                execution.playing = false;
                execution.state = PlaybackStateMsg::STATE_PAUSED;
                execution.detail = "Pause command received";
                break;
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_STOP:
                execution.stop_requested = true;
                execution.playing = false;
                execution.detail = "Stop command received";
                break;
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_SET_DIRECTION:
                if (msg->direction != 0)
                {
                    execution.direction = (msg->direction >= 0) ? 1 : -1;
                    execution.detail = "Direction updated";
                }
                break;
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_SET_SPEED_SCALE:
                execution.speed_scale = clampValue(std::max(0.0, static_cast<double>(msg->speed_scale)),
                                                   0.0, speed_scale_max_);
                if (execution.speed_scale <= speed_epsilon_)
                {
                    execution.playing = false;
                    execution.state = PlaybackStateMsg::STATE_PAUSED;
                }
                execution.detail = "Speed scale updated";
                break;
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_SCRUB_TO_PROGRESS:
                if (execution.trajectory.duration > 1e-9)
                {
                    const double progress = clampValue(static_cast<double>(msg->progress), 0.0, 1.0);
                    execution.tau = progress * execution.trajectory.duration;
                    execution.nearest_index = nearestIndexFromTime(execution.trajectory, execution.tau);
                    execution.detail = "Progress scrubbed";
                }
                break;
            case lxv_bringup::msg::TrajectoryPlaybackControl::CMD_NOP:
            default:
                break;
            }
        }

        void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
        {
            if (!msg)
            {
                return;
            }
            if (msg->name.size() != msg->position.size())
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Ignoring joint state with name/position size mismatch (%zu != %zu)",
                                     msg->name.size(), msg->position.size());
                return;
            }

            const auto receive_time = get_clock()->now();
            std::lock_guard<std::mutex> lock(state_mutex_);

            if (!has_joint_state_ || !merge_partial_joint_states_)
            {
                last_joint_state_ = *msg;
                last_joint_state_receive_time_ = receive_time;
                has_joint_state_ = true;
                return;
            }

            if (last_joint_state_.name.size() != last_joint_state_.position.size())
            {
                last_joint_state_.name.clear();
                last_joint_state_.position.clear();
                last_joint_state_.velocity.clear();
                last_joint_state_.effort.clear();
            }

            auto &cached = last_joint_state_;
            std::unordered_map<std::string, std::size_t> index_by_name;
            index_by_name.reserve(cached.name.size() + msg->name.size());
            for (std::size_t i = 0; i < cached.name.size(); ++i)
            {
                index_by_name.emplace(cached.name[i], i);
            }

            if (!cached.velocity.empty() && cached.velocity.size() != cached.name.size())
            {
                cached.velocity.clear();
            }
            if (!cached.effort.empty() && cached.effort.size() != cached.name.size())
            {
                cached.effort.clear();
            }

            const bool incoming_has_velocity = (msg->velocity.size() == msg->name.size());
            const bool incoming_has_effort = (msg->effort.size() == msg->name.size());

            if (incoming_has_velocity && cached.velocity.empty())
            {
                cached.velocity.assign(cached.name.size(), 0.0);
            }
            if (incoming_has_effort && cached.effort.empty())
            {
                cached.effort.assign(cached.name.size(), 0.0);
            }

            for (std::size_t i = 0; i < msg->name.size(); ++i)
            {
                const auto &name = msg->name[i];
                const auto it = index_by_name.find(name);
                if (it == index_by_name.end())
                {
                    const std::size_t new_idx = cached.name.size();
                    index_by_name.emplace(name, new_idx);
                    cached.name.push_back(name);
                    cached.position.push_back(msg->position[i]);
                    if (!cached.velocity.empty())
                    {
                        cached.velocity.push_back(incoming_has_velocity ? msg->velocity[i] : 0.0);
                    }
                    if (!cached.effort.empty())
                    {
                        cached.effort.push_back(incoming_has_effort ? msg->effort[i] : 0.0);
                    }
                    continue;
                }

                const std::size_t idx = it->second;
                cached.position[idx] = msg->position[i];
                if (incoming_has_velocity && !cached.velocity.empty())
                {
                    cached.velocity[idx] = msg->velocity[i];
                }
                if (incoming_has_effort && !cached.effort.empty())
                {
                    cached.effort[idx] = msg->effort[i];
                }
            }

            cached.header = msg->header;
            last_joint_state_receive_time_ = receive_time;
            has_joint_state_ = true;
        }

        void onStateTimer()
        {
            PlaybackStateMsg msg;
            const rclcpp::Time now = get_clock()->now();

            {
                std::lock_guard<std::mutex> lock(exec_mutex_);
                if (active_execution_)
                {
                    msg = buildStateMessage(*active_execution_, now);
                }
                else
                {
                    msg.stamp = now;
                    msg.execution_id.clear();
                    msg.state = PlaybackStateMsg::STATE_IDLE;
                    msg.has_trajectory = false;
                    msg.playing = false;
                    msg.direction = 1;
                    msg.speed_scale = 0.0f;
                    msg.progress = 0.0f;
                    msg.nearest_index = 0;
                    msg.terminal_error_norm = std::numeric_limits<double>::infinity();
                    msg.command_speed_norm = 0.0;
                    msg.detail = "Idle";
                }
            }

            state_pub_->publish(msg);
        }

        PlaybackStateMsg buildStateMessage(const ActiveExecution &execution,
                                           const rclcpp::Time &now) const
        {
            PlaybackStateMsg msg;
            msg.stamp = now;
            msg.execution_id = execution.execution_id;
            msg.state = execution.state;
            msg.has_trajectory = execution.has_trajectory;
            msg.playing = execution.playing;
            msg.direction = static_cast<int8_t>(execution.direction);
            msg.speed_scale = static_cast<float>(execution.speed_scale);
            if (execution.trajectory.duration > 1e-9)
            {
                msg.progress = static_cast<float>(
                    clampValue(execution.tau / execution.trajectory.duration, 0.0, 1.0));
            }
            else
            {
                msg.progress = 1.0f;
            }
            msg.nearest_index = static_cast<uint32_t>(execution.nearest_index);
            msg.terminal_error_norm = execution.terminal_error_norm;
            msg.command_speed_norm = execution.command_speed_norm;
            msg.detail = execution.detail;
            return msg;
        }

        void publishJog(const std::vector<std::string> &joint_names,
                        const std::vector<double> &velocities,
                        const rclcpp::Time &now)
        {
            control_msgs::msg::JointJog jog;
            jog.header.stamp = now;
            jog.header.frame_id = world_frame_;
            jog.joint_names = joint_names;
            jog.velocities = velocities;
            jog.duration = publish_period_;
            joint_jog_pub_->publish(jog);
        }

        void publishZeroJog(const std::vector<std::string> &joint_names, const rclcpp::Time &now)
        {
            control_msgs::msg::JointJog jog;
            jog.header.stamp = now;
            jog.header.frame_id = world_frame_;
            jog.joint_names = joint_names;
            jog.velocities.assign(joint_names.size(), 0.0);
            jog.duration = publish_period_;
            joint_jog_pub_->publish(jog);
        }

        void updateExecutionState(const std::shared_ptr<ActiveExecution> &execution,
                                  uint8_t state,
                                  const std::string &detail)
        {
            std::lock_guard<std::mutex> lock(exec_mutex_);
            if (!active_execution_ || active_execution_.get() != execution.get())
            {
                return;
            }
            execution->state = state;
            execution->detail = detail;
            if (state == PlaybackStateMsg::STATE_FAULT || state == PlaybackStateMsg::STATE_DONE)
            {
                execution->playing = false;
            }
        }

        bool ensureJointJogCommandType()
        {
            if (!set_servo_command_type_)
            {
                return true;
            }
            if (!servo_command_client_)
            {
                return false;
            }

            if (!servo_command_client_->wait_for_service(std::chrono::duration<double>(servo_command_timeout_)))
            {
                RCLCPP_WARN(get_logger(), "Servo command type service unavailable: %s",
                            servo_command_service_.c_str());
                return false;
            }

            auto request = std::make_shared<moveit_msgs::srv::ServoCommandType::Request>();
            request->command_type = moveit_msgs::srv::ServoCommandType::Request::JOINT_JOG;
            auto future = servo_command_client_->async_send_request(request);

            if (future.wait_for(std::chrono::duration<double>(servo_command_timeout_)) !=
                std::future_status::ready)
            {
                RCLCPP_WARN(get_logger(), "Timed out switching Servo command type to JOINT_JOG");
                return false;
            }

            auto response = future.get();
            if (!response || !response->success)
            {
                RCLCPP_WARN(get_logger(), "Failed switching Servo command type to JOINT_JOG");
                return false;
            }
            return true;
        }

        std::string generateExecutionId()
        {
            const auto now_ns = get_clock()->now().nanoseconds();
            const std::uint64_t seq = execution_seq_.fetch_add(1);
            return std::to_string(now_ns) + "_" + std::to_string(seq);
        }

        std::string action_name_;
        std::string control_topic_;
        std::string state_topic_;
        std::string joint_state_topic_;
        std::string joint_jog_topic_;
        std::string world_frame_;

        double publish_period_{0.01};
        double state_timeout_{0.5};
        bool use_joint_state_header_stamp_{false};
        std::size_t joint_state_qos_depth_{10};
        bool joint_state_qos_reliable_{false};
        bool merge_partial_joint_states_{true};
        std::size_t joint_state_invalid_grace_cycles_{8};

        double speed_scale_max_{2.0};
        double speed_epsilon_{1e-3};

        double kp_track_{0.8};
        double kd_track_{0.0};
        double filter_alpha_{0.85};
        double a_cmd_max_{1.0};
        std::vector<double> v_max_;

        double done_error_tolerance_default_{0.08};
        double done_velocity_tolerance_default_{0.05};
        std::size_t done_settle_cycles_default_{5};

        double synth_point_dt_{0.01};
        bool publish_zero_on_finish_{true};

        bool set_servo_command_type_{true};
        std::string servo_command_service_;
        double servo_command_timeout_{3.0};

        std::atomic<std::uint64_t> execution_seq_{1};

        std::mutex exec_mutex_;
        std::shared_ptr<ActiveExecution> active_execution_;

        std::mutex state_mutex_;
        sensor_msgs::msg::JointState last_joint_state_;
        rclcpp::Time last_joint_state_receive_time_{0, 0, RCL_ROS_TIME};
        bool has_joint_state_{false};

        rclcpp_action::Server<ExecuteTrajectoryPlayback>::SharedPtr action_server_;
        rclcpp::Subscription<lxv_bringup::msg::TrajectoryPlaybackControl>::SharedPtr control_sub_;
        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
        rclcpp::Publisher<PlaybackStateMsg>::SharedPtr state_pub_;
        rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr joint_jog_pub_;
        rclcpp::TimerBase::SharedPtr state_timer_;

        rclcpp::Client<moveit_msgs::srv::ServoCommandType>::SharedPtr servo_command_client_;
    };
}  // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    auto node = std::make_shared<pick_and_place::TrajectoryPlaybackControllerNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
