#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "lxv_bringup/msg/operation_status.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace pick_and_place
{
class OperationMonitorNode : public rclcpp::Node
{
public:
    OperationMonitorNode()
        : rclcpp::Node("operation_monitor")
    {
        collision_coll_id_topic_ =
            getOrDeclareParam("collision_coll_id_topic", std::string("/franka_collision_svd/coll_id"));
        operations_status_topic_ =
            getOrDeclareParam("operations_status_topic", std::string("/operations_master/status"));
        handover_state_topic_ = getOrDeclareParam("handover_state_topic", std::string("/handover_state"));

        collision_coll_id_activation_threshold_ =
            getOrDeclareParam("collision_coll_id_activation_threshold", 0.1);
        latch_manual_ = getOrDeclareParam("latch_manual", true);
        cooldown_sec_ = getOrDeclareParam("cooldown_sec", 0.0);

        handover_pub_ = create_publisher<std_msgs::msg::String>(
            handover_state_topic_, rclcpp::QoS(1).transient_local().reliable());
        operations_status_pub_ =
            create_publisher<lxv_bringup::msg::OperationStatus>(operations_status_topic_, rclcpp::QoS(10));

        collision_coll_id_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
            collision_coll_id_topic_, rclcpp::QoS(10),
            std::bind(&OperationMonitorNode::onCollisionCollId, this, std::placeholders::_1));

        publishHandoverState("AUTO");

        RCLCPP_INFO(get_logger(),
                    "operation_monitor running in coll_id-only mode (topic='%s', threshold=%.3f)",
                    collision_coll_id_topic_.c_str(),
                    collision_coll_id_activation_threshold_);
    }

private:
    struct ParsedCollision
    {
        bool active{false};
        int collision_joint{-1};
        std::vector<double> joint_matrix;
        std::string detail;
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

    void onCollisionCollId(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        if (!msg)
        {
            return;
        }

        const auto parsed = parseCollisionPayload(msg->data);
        if (!parsed)
        {
            return;
        }

        const auto status = makeStatusFromCollision(*parsed);
        publishOperationStatus(status);

        if (status.active && status.requires_manual)
        {
            triggerManual(status.code);
        }
    }

    std::optional<ParsedCollision> parseCollisionPayload(const std::vector<double> &payload) const
    {
        if (payload.empty())
        {
            return std::nullopt;
        }

        ParsedCollision event;
        event.detail = "parsed from Float64MultiArray coll_id";

        const std::size_t n = payload.size();
        if (n >= 50)
        {
            event.joint_matrix.assign(payload.begin(), payload.begin() + 49);
            event.collision_joint = static_cast<int>(std::lround(payload[49]));
            event.active = isValidJoint(event.collision_joint);
            event.detail += " (49 matrix + joint id)";
        }
        else if (n == 49)
        {
            event.joint_matrix = payload;
            event.collision_joint = inferJointFromMatrix(event.joint_matrix);
            event.active = isValidJoint(event.collision_joint);
            event.detail += " (49 matrix only)";
        }
        else if (n == 8)
        {
            const int explicit_joint = static_cast<int>(std::lround(payload[7]));
            event.collision_joint = isValidJoint(explicit_joint)
                                        ? explicit_joint
                                        : indexAbsMax(payload, 7);
            if (isNoCollisionJoint(explicit_joint))
            {
                event.collision_joint = explicit_joint;
                event.active = false;
            }
            else if (isValidJoint(event.collision_joint))
            {
                const double score = std::abs(payload[static_cast<std::size_t>(event.collision_joint)]);
                event.active = score >= collision_coll_id_activation_threshold_;
            }
            event.joint_matrix = diagonalFromScores(payload, 7);
            event.detail += " (7 scores + joint id)";
        }
        else if (n == 2)
        {
            int explicit_joint = -2;
            double score = 0.0;

            const int second_as_joint = static_cast<int>(std::lround(payload[1]));
            if (isJointFieldCandidate(payload[1], second_as_joint))
            {
                explicit_joint = second_as_joint;
                score = std::abs(payload[0]);
                event.detail += " (score + joint id)";
            }
            else
            {
                const int first_as_joint = static_cast<int>(std::lround(payload[0]));
                if (isJointFieldCandidate(payload[0], first_as_joint))
                {
                    explicit_joint = first_as_joint;
                    score = std::abs(payload[1]);
                    event.detail += " (joint id + score)";
                }
            }

            if (isValidJoint(explicit_joint))
            {
                event.collision_joint = explicit_joint;
                event.active = score >= collision_coll_id_activation_threshold_;
                event.joint_matrix = diagonalFromScores({score}, 1);
            }
            else if (isNoCollisionJoint(explicit_joint))
            {
                event.collision_joint = explicit_joint;
                event.active = false;
                event.detail += " (clear sentinel)";
            }
            else
            {
                const std::size_t limit = std::min<std::size_t>(7, n);
                event.collision_joint = indexAbsMax(payload, limit);
                if (event.collision_joint >= 0)
                {
                    const double fallback_score = std::abs(payload[static_cast<std::size_t>(event.collision_joint)]);
                    event.active = fallback_score >= collision_coll_id_activation_threshold_;
                }
                event.joint_matrix = diagonalFromScores(payload, limit);
                event.detail += " (fallback parse)";
            }
        }
        else if (n == 7)
        {
            event.collision_joint = indexAbsMax(payload, 7);
            if (isValidJoint(event.collision_joint))
            {
                const double score = std::abs(payload[static_cast<std::size_t>(event.collision_joint)]);
                event.active = score >= collision_coll_id_activation_threshold_;
            }
            event.joint_matrix = diagonalFromScores(payload, 7);
            event.detail += " (7 scores)";
        }
        else if (n == 1)
        {
            event.collision_joint = static_cast<int>(std::lround(payload[0]));
            event.active = isValidJoint(event.collision_joint);
            event.detail += " (scalar joint id)";
        }
        else
        {
            const std::size_t limit = std::min<std::size_t>(7, n);
            event.collision_joint = indexAbsMax(payload, limit);
            if (event.collision_joint >= 0)
            {
                const double score = std::abs(payload[static_cast<std::size_t>(event.collision_joint)]);
                event.active = score >= collision_coll_id_activation_threshold_;
            }
            event.joint_matrix = diagonalFromScores(payload, limit);
            event.detail += " (fallback parse)";
        }

        if (!isValidJoint(event.collision_joint))
        {
            if (!event.active && isNoCollisionJoint(event.collision_joint))
            {
                return event;
            }
            RCLCPP_WARN(get_logger(),
                        "Could not extract valid collision_joint from coll_id payload (size=%zu)",
                        n);
            return std::nullopt;
        }

        return event;
    }

    static int indexAbsMax(const std::vector<double> &values, std::size_t limit)
    {
        if (values.empty() || limit == 0)
        {
            return -1;
        }

        const std::size_t bounded = std::min(limit, values.size());
        std::size_t best = 0;
        double best_abs = std::abs(values[0]);

        for (std::size_t i = 1; i < bounded; ++i)
        {
            const double value_abs = std::abs(values[i]);
            if (value_abs > best_abs)
            {
                best = i;
                best_abs = value_abs;
            }
        }

        return static_cast<int>(best);
    }

    static bool isValidJoint(int joint)
    {
        return joint >= 0 && joint < 7;
    }

    static bool isNoCollisionJoint(int joint)
    {
        return joint == -1;
    }

    static bool isJointFieldCandidate(double raw_value, int rounded_value)
    {
        constexpr double kEpsilon = 1e-6;
        return std::abs(raw_value - static_cast<double>(rounded_value)) <= kEpsilon &&
               (isValidJoint(rounded_value) || isNoCollisionJoint(rounded_value));
    }

    static int inferJointFromMatrix(const std::vector<double> &matrix)
    {
        if (matrix.size() < 49)
        {
            return -1;
        }

        std::vector<double> diag_scores(7, 0.0);
        for (int i = 0; i < 7; ++i)
        {
            const std::size_t idx = static_cast<std::size_t>(i * 7 + i);
            diag_scores[static_cast<std::size_t>(i)] = std::abs(matrix[idx]);
        }
        return indexAbsMax(diag_scores, 7);
    }

    static std::vector<double> diagonalFromScores(const std::vector<double> &scores, std::size_t limit)
    {
        std::vector<double> matrix(49, 0.0);
        const std::size_t bounded = std::min<std::size_t>(7, std::min(limit, scores.size()));
        for (std::size_t i = 0; i < bounded; ++i)
        {
            matrix[i * 7 + i] = scores[i];
        }
        return matrix;
    }

    lxv_bringup::msg::OperationStatus makeStatusFromCollision(const ParsedCollision &event) const
    {
        const bool has_joint = isValidJoint(event.collision_joint);
        const bool is_nullspace = has_joint && event.collision_joint < 5;
        const std::string strategy = has_joint
                                         ? (is_nullspace ? "null_space_exploration" : "end_effector_control")
                                         : "none";
        const std::string code = has_joint
                                     ? (is_nullspace ? "collision_nullspace_recovery" : "collision_ee_recovery")
                                     : "collision_clear";

        std::ostringstream detail_stream;
        detail_stream << "collision_joint=" << event.collision_joint
                      << ", strategy=" << strategy
                      << ", matrix_size=" << event.joint_matrix.size();
        if (!event.detail.empty())
        {
            detail_stream << ", detector_detail=" << event.detail;
        }

        if (event.active)
        {
            RCLCPP_WARN(get_logger(),
                        "Collision detected from coll_id: %s",
                        detail_stream.str().c_str());
        }
        else
        {
            RCLCPP_INFO(get_logger(), "Collision clear from coll_id");
        }

        lxv_bringup::msg::OperationStatus status;
        status.stamp = get_clock()->now();
        status.source = "franka_collision_svd";
        status.category = "collision";
        status.code = code;
        status.detail = detail_stream.str();
        status.active = event.active;
        status.requires_manual = event.active;
        status.abort_motion = event.active;
        return status;
    }

    void triggerManual(const std::string &reason)
    {
        const auto now = get_clock()->now();
        if (cooldown_sec_ > 0.0 && last_trigger_time_)
        {
            const double elapsed = (now - *last_trigger_time_).seconds();
            if (elapsed < cooldown_sec_)
            {
                return;
            }
        }

        if (latch_manual_ && manual_latched_)
        {
            return;
        }

        if (latch_manual_)
        {
            manual_latched_ = true;
        }

        last_trigger_time_ = now;

        RCLCPP_WARN(get_logger(), "Collision event (%s). Switching to manual.", reason.c_str());
        publishHandoverState("MANUAL_LOCKED");
    }

    void publishHandoverState(const std::string &state)
    {
        std_msgs::msg::String msg;
        msg.data = state;
        handover_pub_->publish(msg);
    }

    void publishOperationStatus(const lxv_bringup::msg::OperationStatus &status)
    {
        operations_status_pub_->publish(status);
    }

    std::string collision_coll_id_topic_;
    std::string operations_status_topic_;
    std::string handover_state_topic_;

    double collision_coll_id_activation_threshold_{0.1};
    bool latch_manual_{true};
    double cooldown_sec_{0.0};

    bool manual_latched_{false};
    std::optional<rclcpp::Time> last_trigger_time_;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr handover_pub_;
    rclcpp::Publisher<lxv_bringup::msg::OperationStatus>::SharedPtr operations_status_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr collision_coll_id_sub_;
};
} // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<pick_and_place::OperationMonitorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
