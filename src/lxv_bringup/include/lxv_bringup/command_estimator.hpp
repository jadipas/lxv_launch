#pragma once

#include <rclcpp/rclcpp.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

#include <cstddef>
#include <string>
#include <vector>

namespace pick_and_place
{
    class CommandEstimator
    {
    public:
        enum class Mode
        {
            Pause,
            Play
        };

        enum class State
        {
            Idle,
            Ready,
            Running,
            FaultStaleState,
            FaultServoHalted
        };

        struct Params
        {
            double dt_est = 0.01;                // [s] nominal estimator period
            double state_timeout = 0.25;         // [s] stale state timeout
            double v_nominal = 0.35;             // [rad/s] nominal along-rail speed
            double speed_scale_max = 1.2;        // upper bound on speed_scale
            double k_track = 0.8;                // tracking gain (scalar)
            std::vector<double> k_track_joints;  // per-joint gains (optional)
            double max_track = 0.1;              // [rad/s] tracking velocity clamp
            std::vector<double> max_track_joints;// per-joint clamp (optional)
            double a_cmd_max = 1.0;              // [rad/s^2] slew limit
            std::vector<double> v_max;           // [rad/s] hard velocity limits (optional)
            double filter_alpha = 0.8;           // low-pass coefficient (0..1)
            double track_filter_alpha = 0.9;     // tracking-term low-pass coefficient (0..1)
            double max_track_norm_ratio = 0.6;   // cap ||qdot_track|| <= ratio * ||qdot_along||
            std::size_t tangent_lookahead = 3;   // lookahead samples for tangent estimation
            bool filter_along_only = true;       // filter only along-rail term
            std::size_t search_window_back = 15; // window behind last index
            std::size_t search_window_fwd = 30;  // window ahead of last index
            bool stop_at_ends = true;            // auto-pause at path ends
            bool halt_on_servo_fault = false;    // enter fault on servo halt
            double speed_epsilon = 1e-3;         // treat near-zero speed as pause
        };

        struct JointState
        {
            std::vector<double> positions;
            std::vector<double> velocities;
            rclcpp::Time stamp;
            bool valid = false;
            bool has_velocity = false;
            bool has_stamp = false;
        };

        struct UserIntent
        {
            Mode mode = Mode::Pause;
            int dir = 1;                  // +1 forward, -1 reverse
            double speed_scale = 0.0;     // 0..speed_scale_max
            bool has_scrub_target = false;
            double scrub_target = 0.0;    // 0..1
        };

        struct ServoFeedback
        {
            bool has_feedback = false;
            bool ok = true;
            bool halted = false;
            double collision_scale = 1.0;
        };

        CommandEstimator();

        void setParams(const Params &params);
        const Params &params() const;

        bool loadReference(const trajectory_msgs::msg::JointTrajectory &traj,
                           std::size_t resample_points = 1000);
        bool loadReference(const moveit_msgs::msg::RobotTrajectory &traj,
                           std::size_t resample_points = 1000);
        void clearReference();

        State state() const;
        double progress() const;
        std::size_t index() const;
        std::size_t referenceSize() const;
        std::size_t jointCount() const;
        const std::vector<std::string> &jointNames() const;
        double terminalErrorNorm(const std::vector<double> &q) const;

        // Compute the next joint velocity command. `now` must use the same clock
        // type as `JointState::stamp` if stale-state checking is enabled.
        bool tick(const JointState &state,
                  const UserIntent &intent,
                  const ServoFeedback &servo,
                  const rclcpp::Time &now,
                  std::vector<double> &qdot_cmd);

    private:
        bool loadReferenceFromPoints(const std::vector<std::vector<double>> &points,
                                     const std::vector<std::string> &joint_names,
                                     std::size_t resample_points);
        std::size_t findNearestIndex(const std::vector<double> &q, int dir) const;
        std::size_t indexFromScrubTarget(double s_target) const;
        void resizeBuffers(std::size_t n);
        void zeroCommand(std::vector<double> &qdot_cmd);
        void enterStaleFault(std::vector<double> &qdot_cmd);
        void enterServoFault(std::vector<double> &qdot_cmd);
        void updateProgress();

        Params params_;
        State state_ = State::Idle;

        std::vector<std::string> joint_names_;
        std::vector<std::vector<double>> q_ref_;
        std::vector<double> arc_length_;
        double total_length_ = 0.0;

        std::size_t i_hat_ = 0;
        double s_hat_ = 0.0;

        std::vector<double> qdot_prev_;
        std::vector<double> qdot_filtered_;
        std::vector<double> qdot_along_filtered_;
        std::vector<double> qdot_raw_;
        std::vector<double> qdot_track_;
        std::vector<double> qdot_track_filtered_;
        std::vector<double> qdot_along_;

        rclcpp::Time last_tick_time_{0, 0, RCL_ROS_TIME};
        bool last_tick_valid_ = false;
        bool reference_loaded_ = false;
    };
}  // namespace pick_and_place
