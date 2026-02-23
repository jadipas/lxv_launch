#include "lxv_bringup/command_estimator.hpp"

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>

namespace pick_and_place
{
    namespace
    {
        constexpr double kNearestIndexHysteresisRatio = 0.10;
        constexpr double kNearestIndexHysteresisAbs = 1e-6;
        constexpr double kDistanceTieEpsilon = 1e-12;

        double clampValue(double value, double min_val, double max_val)
        {
            return std::max(min_val, std::min(max_val, value));
        }

        double vectorNorm(const std::vector<double> &v)
        {
            double sum = 0.0;
            for (double x : v)
            {
                sum += x * x;
            }
            return std::sqrt(sum);
        }

        void normalizeVector(std::vector<double> &v)
        {
            const double norm = vectorNorm(v);
            if (norm <= 1e-12)
            {
                std::fill(v.begin(), v.end(), 0.0);
                return;
            }
            for (double &x : v)
            {
                x /= norm;
            }
        }

        std::vector<double> diffVector(const std::vector<double> &a,
                                       const std::vector<double> &b)
        {
            std::vector<double> out(a.size(), 0.0);
            for (std::size_t i = 0; i < a.size(); ++i)
            {
                out[i] = a[i] - b[i];
            }
            return out;
        }
    }  // namespace

    CommandEstimator::CommandEstimator() = default;

    void CommandEstimator::setParams(const Params &params)
    {
        params_ = params;
        params_.filter_alpha = clampValue(params_.filter_alpha, 0.0, 1.0);
        params_.track_filter_alpha = clampValue(params_.track_filter_alpha, 0.0, 1.0);
        if (params_.speed_scale_max < 0.0)
        {
            params_.speed_scale_max = 0.0;
        }
        if (params_.max_track_norm_ratio < 0.0)
        {
            params_.max_track_norm_ratio = 0.0;
        }
        if (params_.tangent_lookahead == 0)
        {
            params_.tangent_lookahead = 1;
        }
    }

    const CommandEstimator::Params &CommandEstimator::params() const
    {
        return params_;
    }

    bool CommandEstimator::loadReference(const trajectory_msgs::msg::JointTrajectory &traj,
                                         std::size_t resample_points)
    {
        std::vector<std::vector<double>> points;
        if (traj.points.empty())
        {
            return false;
        }

        const std::size_t joint_count = traj.points.front().positions.size();
        if (joint_count == 0)
        {
            return false;
        }

        points.reserve(traj.points.size());
        for (const auto &pt : traj.points)
        {
            if (pt.positions.size() != joint_count)
            {
                return false;
            }
            points.push_back(pt.positions);
        }

        return loadReferenceFromPoints(points, traj.joint_names, resample_points);
    }

    bool CommandEstimator::loadReference(const moveit_msgs::msg::RobotTrajectory &traj,
                                         std::size_t resample_points)
    {
        return loadReference(traj.joint_trajectory, resample_points);
    }

    void CommandEstimator::clearReference()
    {
        q_ref_.clear();
        arc_length_.clear();
        joint_names_.clear();
        total_length_ = 0.0;
        i_hat_ = 0;
        s_hat_ = 0.0;
        reference_loaded_ = false;
        state_ = State::Idle;
        last_tick_valid_ = false;
        qdot_prev_.clear();
        qdot_filtered_.clear();
        qdot_along_filtered_.clear();
        qdot_raw_.clear();
        qdot_track_.clear();
        qdot_track_filtered_.clear();
        qdot_along_.clear();
    }

    CommandEstimator::State CommandEstimator::state() const
    {
        return state_;
    }

    double CommandEstimator::progress() const
    {
        return s_hat_;
    }

    std::size_t CommandEstimator::index() const
    {
        return i_hat_;
    }

    std::size_t CommandEstimator::referenceSize() const
    {
        return q_ref_.size();
    }

    std::size_t CommandEstimator::jointCount() const
    {
        if (!q_ref_.empty())
        {
            return q_ref_.front().size();
        }
        return 0;
    }

    const std::vector<std::string> &CommandEstimator::jointNames() const
    {
        return joint_names_;
    }

    double CommandEstimator::terminalErrorNorm(const std::vector<double> &q) const
    {
        if (q_ref_.empty() || q.size() != jointCount())
        {
            return std::numeric_limits<double>::infinity();
        }

        double sum = 0.0;
        const auto &q_terminal = q_ref_.back();
        for (std::size_t j = 0; j < q_terminal.size(); ++j)
        {
            const double d = q_terminal[j] - q[j];
            sum += d * d;
        }
        return std::sqrt(sum);
    }

    bool CommandEstimator::tick(const JointState &state,
                                const UserIntent &intent,
                                const ServoFeedback &servo,
                                const rclcpp::Time &now,
                                std::vector<double> &qdot_cmd)
    {
        if (!reference_loaded_ || q_ref_.empty())
        {
            state_ = State::Idle;
            zeroCommand(qdot_cmd);
            return false;
        }

        const std::size_t n = jointCount();
        if (qdot_prev_.size() != n)
        {
            resizeBuffers(n);
        }
        if (qdot_cmd.size() != n)
        {
            qdot_cmd.assign(n, 0.0);
        }

        double dt = params_.dt_est;
        if (last_tick_valid_)
        {
            const double measured = (now - last_tick_time_).seconds();
            if (measured > 0.0)
            {
                dt = measured;
            }
        }
        last_tick_time_ = now;
        last_tick_valid_ = true;

        if (!state.valid || state.positions.size() != n)
        {
            enterStaleFault(qdot_cmd);
            return false;
        }

        if (state.has_stamp && params_.state_timeout > 0.0)
        {
            const double age = (now - state.stamp).seconds();
            if (age > params_.state_timeout)
            {
                enterStaleFault(qdot_cmd);
                return false;
            }
        }

        if (params_.halt_on_servo_fault && servo.has_feedback &&
            (!servo.ok || servo.halted))
        {
            enterServoFault(qdot_cmd);
            return false;
        }

        if (state_ == State::FaultStaleState)
        {
            state_ = State::Ready;
        }
        if (state_ == State::FaultServoHalted)
        {
            state_ = State::Ready;
        }

        if (intent.mode == Mode::Play)
        {
            if (state_ == State::Ready)
            {
                state_ = State::Running;
            }
        }
        else
        {
            if (state_ == State::Running)
            {
                state_ = State::Ready;
            }
        }

        const int dir = (intent.dir >= 0) ? 1 : -1;
        const std::size_t previous_index = i_hat_;
        i_hat_ = findNearestIndex(state.positions, dir);
        if (intent.has_scrub_target)
        {
            i_hat_ = indexFromScrubTarget(intent.scrub_target);
        }
        else if (state_ == State::Running && intent.mode == Mode::Play)
        {
            // Keep playback progress monotonic while running to avoid index bounce jitter.
            if (dir > 0 && i_hat_ < previous_index)
            {
                i_hat_ = previous_index;
            }
            else if (dir < 0 && i_hat_ > previous_index)
            {
                i_hat_ = previous_index;
            }
        }
        updateProgress();

        const double speed_scale = clampValue(intent.speed_scale, 0.0, params_.speed_scale_max);
        bool playing = (state_ == State::Running) &&
                       (intent.mode == Mode::Play) &&
                       (speed_scale > params_.speed_epsilon);

        if (params_.stop_at_ends && playing)
        {
            const bool at_start = (i_hat_ == 0);
            const bool at_end = (i_hat_ + 1 >= q_ref_.size());
            if ((dir < 0 && at_start) || (dir > 0 && at_end))
            {
                playing = false;
                state_ = State::Ready;
            }
        }

        std::fill(qdot_raw_.begin(), qdot_raw_.end(), 0.0);
        std::fill(qdot_track_.begin(), qdot_track_.end(), 0.0);
        std::fill(qdot_along_.begin(), qdot_along_.end(), 0.0);

        if (playing)
        {
            const double v_path = speed_scale * std::abs(params_.v_nominal);
            const std::size_t lookahead = std::max<std::size_t>(1, params_.tangent_lookahead);
            const std::size_t idx_back = (i_hat_ > lookahead) ? (i_hat_ - lookahead) : 0;
            const std::size_t idx_fwd = std::min(i_hat_ + lookahead, q_ref_.size() - 1);
            for (std::size_t j = 0; j < n; ++j)
            {
                qdot_along_[j] = static_cast<double>(dir) * (q_ref_[idx_fwd][j] - q_ref_[idx_back][j]);
            }
            normalizeVector(qdot_along_);
            for (std::size_t j = 0; j < n; ++j)
            {
                qdot_along_[j] *= v_path;
            }

            for (std::size_t j = 0; j < n; ++j)
            {
                const double gain = (params_.k_track_joints.size() == n) ? params_.k_track_joints[j]
                                                                         : params_.k_track;
                const double clamp = (params_.max_track_joints.size() == n) ? params_.max_track_joints[j]
                                                                            : params_.max_track;
                const double limit = std::abs(clamp);
                const double error = q_ref_[i_hat_][j] - state.positions[j];
                qdot_track_[j] = clampValue(gain * error, -limit, limit);
            }

            const double track_norm = vectorNorm(qdot_track_);
            const double track_norm_limit = params_.max_track_norm_ratio * v_path;
            if (track_norm_limit >= 0.0 && track_norm > track_norm_limit && track_norm > 1e-12)
            {
                const double scale = track_norm_limit / track_norm;
                for (std::size_t j = 0; j < n; ++j)
                {
                    qdot_track_[j] *= scale;
                }
            }
        }

        if (params_.filter_along_only)
        {
            for (std::size_t j = 0; j < n; ++j)
            {
                qdot_along_filtered_[j] = params_.filter_alpha * qdot_along_filtered_[j] +
                                          (1.0 - params_.filter_alpha) * qdot_along_[j];
                qdot_track_filtered_[j] = params_.track_filter_alpha * qdot_track_filtered_[j] +
                                          (1.0 - params_.track_filter_alpha) * qdot_track_[j];
                qdot_raw_[j] = qdot_along_filtered_[j] + qdot_track_filtered_[j];
            }
        }
        else
        {
            for (std::size_t j = 0; j < n; ++j)
            {
                qdot_track_filtered_[j] = params_.track_filter_alpha * qdot_track_filtered_[j] +
                                          (1.0 - params_.track_filter_alpha) * qdot_track_[j];
                qdot_raw_[j] = qdot_along_[j] + qdot_track_filtered_[j];
                qdot_filtered_[j] = params_.filter_alpha * qdot_filtered_[j] +
                                    (1.0 - params_.filter_alpha) * qdot_raw_[j];
            }
        }

        for (std::size_t j = 0; j < n; ++j)
        {
            const double target = params_.filter_along_only ? qdot_raw_[j] : qdot_filtered_[j];
            const double max_delta = std::abs(params_.a_cmd_max) * dt;
            const double delta = clampValue(target - qdot_prev_[j], -max_delta, max_delta);
            qdot_cmd[j] = qdot_prev_[j] + delta;
        }

        if (!params_.v_max.empty())
        {
            if (params_.v_max.size() == 1)
            {
                const double limit = std::abs(params_.v_max.front());
                for (std::size_t j = 0; j < n; ++j)
                {
                    qdot_cmd[j] = clampValue(qdot_cmd[j], -limit, limit);
                }
            }
            else if (params_.v_max.size() == n)
            {
                for (std::size_t j = 0; j < n; ++j)
                {
                    const double limit = std::abs(params_.v_max[j]);
                    qdot_cmd[j] = clampValue(qdot_cmd[j], -limit, limit);
                }
            }
        }

        qdot_prev_ = qdot_cmd;
        return true;
    }

    bool CommandEstimator::loadReferenceFromPoints(const std::vector<std::vector<double>> &points,
                                                   const std::vector<std::string> &joint_names,
                                                   std::size_t resample_points)
    {
        if (points.empty())
        {
            return false;
        }

        const std::size_t joint_count = points.front().size();
        if (joint_count == 0)
        {
            return false;
        }

        for (const auto &pt : points)
        {
            if (pt.size() != joint_count)
            {
                return false;
            }
        }

        if (resample_points < 2)
        {
            resample_points = 2;
        }

        std::vector<double> cumulative(points.size(), 0.0);
        double total = 0.0;
        for (std::size_t i = 1; i < points.size(); ++i)
        {
            const std::vector<double> diff = diffVector(points[i], points[i - 1]);
            total += vectorNorm(diff);
            cumulative[i] = total;
        }

        q_ref_.assign(resample_points, std::vector<double>(joint_count, 0.0));
        for (std::size_t i = 0; i < resample_points; ++i)
        {
            const double s = static_cast<double>(i) / static_cast<double>(resample_points - 1);
            if (total <= 1e-12)
            {
                q_ref_[i] = points.front();
                continue;
            }

            const double target = s * total;
            auto upper = std::lower_bound(cumulative.begin(), cumulative.end(), target);
            std::size_t idx = static_cast<std::size_t>(std::distance(cumulative.begin(), upper));
            if (idx == 0)
            {
                q_ref_[i] = points.front();
                continue;
            }
            if (idx >= points.size())
            {
                q_ref_[i] = points.back();
                continue;
            }

            const double seg_len = cumulative[idx] - cumulative[idx - 1];
            double ratio = 0.0;
            if (seg_len > 1e-12)
            {
                ratio = (target - cumulative[idx - 1]) / seg_len;
            }
            for (std::size_t j = 0; j < joint_count; ++j)
            {
                q_ref_[i][j] = (1.0 - ratio) * points[idx - 1][j] + ratio * points[idx][j];
            }
        }

        arc_length_.assign(q_ref_.size(), 0.0);
        total_length_ = 0.0;
        for (std::size_t i = 1; i < q_ref_.size(); ++i)
        {
            const std::vector<double> diff = diffVector(q_ref_[i], q_ref_[i - 1]);
            total_length_ += vectorNorm(diff);
            arc_length_[i] = total_length_;
        }

        joint_names_ = joint_names;
        reference_loaded_ = true;
        state_ = State::Ready;
        i_hat_ = 0;
        s_hat_ = 0.0;
        resizeBuffers(joint_count);
        return true;
    }

    std::size_t CommandEstimator::findNearestIndex(const std::vector<double> &q, int dir) const
    {
        if (q_ref_.empty())
        {
            return 0;
        }

        const std::size_t n = q.size();
        std::size_t back = params_.search_window_back;
        std::size_t fwd = params_.search_window_fwd;

        if (dir < 0)
        {
            std::swap(back, fwd);
        }

        const std::size_t start = i_hat_;
        const std::size_t start_index = (start > back) ? start - back : 0;
        const std::size_t end_index = std::min(start + fwd, q_ref_.size() - 1);

        std::size_t best_idx = start;
        double best_dist = std::numeric_limits<double>::infinity();
        double start_dist = std::numeric_limits<double>::infinity();

        for (std::size_t i = start_index; i <= end_index; ++i)
        {
            double dist = 0.0;
            const auto &ref = q_ref_[i];
            for (std::size_t j = 0; j < n; ++j)
            {
                const double diff = ref[j] - q[j];
                dist += diff * diff;
            }

            if (i == start)
            {
                start_dist = dist;
            }

            if (dist + kDistanceTieEpsilon < best_dist)
            {
                best_dist = dist;
                best_idx = i;
            }
            else if (std::abs(dist - best_dist) <= kDistanceTieEpsilon)
            {
                if ((dir > 0 && i > best_idx) || (dir < 0 && i < best_idx))
                {
                    best_idx = i;
                }
            }
        }

        if (!std::isfinite(start_dist))
        {
            start_dist = best_dist;
        }

        if (best_idx != start)
        {
            // Require a meaningful improvement before switching reference index.
            // This dampens one-sample index flips caused by measurement noise.
            const double improvement = start_dist - best_dist;
            const double required_improvement = std::max(
                kNearestIndexHysteresisAbs,
                kNearestIndexHysteresisRatio * start_dist);
            if (improvement < required_improvement)
            {
                return start;
            }
        }

        return best_idx;
    }

    std::size_t CommandEstimator::indexFromScrubTarget(double s_target) const
    {
        if (q_ref_.empty())
        {
            return 0;
        }

        const double s_clamped = clampValue(s_target, 0.0, 1.0);
        if (!arc_length_.empty() && total_length_ > 1e-12)
        {
            const double target = s_clamped * total_length_;
            auto upper = std::lower_bound(arc_length_.begin(), arc_length_.end(), target);
            std::size_t idx = static_cast<std::size_t>(std::distance(arc_length_.begin(), upper));
            if (idx >= q_ref_.size())
            {
                idx = q_ref_.size() - 1;
            }
            return idx;
        }

        const double raw_index = s_clamped * static_cast<double>(q_ref_.size() - 1);
        return static_cast<std::size_t>(std::round(raw_index));
    }

    void CommandEstimator::resizeBuffers(std::size_t n)
    {
        qdot_prev_.assign(n, 0.0);
        qdot_filtered_.assign(n, 0.0);
        qdot_along_filtered_.assign(n, 0.0);
        qdot_raw_.assign(n, 0.0);
        qdot_track_.assign(n, 0.0);
        qdot_track_filtered_.assign(n, 0.0);
        qdot_along_.assign(n, 0.0);
    }

    void CommandEstimator::zeroCommand(std::vector<double> &qdot_cmd)
    {
        if (qdot_cmd.size() != jointCount())
        {
            qdot_cmd.assign(jointCount(), 0.0);
        }
        else
        {
            std::fill(qdot_cmd.begin(), qdot_cmd.end(), 0.0);
        }
        qdot_prev_.assign(qdot_cmd.size(), 0.0);
        qdot_filtered_.assign(qdot_cmd.size(), 0.0);
        qdot_along_filtered_.assign(qdot_cmd.size(), 0.0);
        qdot_track_filtered_.assign(qdot_cmd.size(), 0.0);
    }

    void CommandEstimator::enterStaleFault(std::vector<double> &qdot_cmd)
    {
        state_ = State::FaultStaleState;
        zeroCommand(qdot_cmd);
    }

    void CommandEstimator::enterServoFault(std::vector<double> &qdot_cmd)
    {
        state_ = State::FaultServoHalted;
        zeroCommand(qdot_cmd);
    }

    void CommandEstimator::updateProgress()
    {
        if (q_ref_.empty())
        {
            s_hat_ = 0.0;
            return;
        }

        if (!arc_length_.empty() && total_length_ > 1e-12)
        {
            s_hat_ = arc_length_[i_hat_] / total_length_;
        }
        else
        {
            s_hat_ = (q_ref_.size() > 1)
                         ? static_cast<double>(i_hat_) / static_cast<double>(q_ref_.size() - 1)
                         : 0.0;
        }
    }
}  // namespace pick_and_place
