#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <string>

namespace pick_and_place
{
    class TaskFrameProviderNode : public rclcpp::Node
    {
    public:
        explicit TaskFrameProviderNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("task_frame_provider", options)
        {
            bottle_input_topic_ = getOrDeclareParam("bottle_input_topic", std::string("/perception/tag_bottle"));
            cup_input_topic_ = getOrDeclareParam("cup_input_topic", std::string("/perception/tag_cup"));
            mouth_input_topic_ = getOrDeclareParam("mouth_input_topic", std::string("/perception/tag_mouth"));

            bottle_output_topic_ = getOrDeclareParam("bottle_output_topic", std::string("/task_frames/bottle"));
            cup_output_topic_ = getOrDeclareParam("cup_output_topic", std::string("/task_frames/cup"));
            mouth_output_topic_ = getOrDeclareParam("mouth_output_topic", std::string("/task_frames/mouth"));

            bottle_frame_ = getOrDeclareParam("bottle_frame", std::string("task_bottle"));
            cup_frame_ = getOrDeclareParam("cup_frame", std::string("task_cup"));
            mouth_frame_ = getOrDeclareParam("mouth_frame", std::string("task_mouth"));

            health_topic_ = getOrDeclareParam("health_topic", std::string("/perception/health"));
            health_reason_topic_ = getOrDeclareParam("health_reason_topic",
                                                     std::string("/perception/health_reason"));

            require_all_ = getOrDeclareParam("require_all_frames", true);
            max_staleness_sec_ = getOrDeclareParam("max_staleness_sec", 0.25);
            health_publish_rate_ = getOrDeclareParam("health_publish_rate", 10.0);
            broadcast_tf_ = getOrDeclareParam("broadcast_tf", true);

            bottle_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                bottle_input_topic_, rclcpp::QoS(10),
                std::bind(&TaskFrameProviderNode::onBottlePose, this, std::placeholders::_1));
            cup_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                cup_input_topic_, rclcpp::QoS(10),
                std::bind(&TaskFrameProviderNode::onCupPose, this, std::placeholders::_1));
            mouth_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                mouth_input_topic_, rclcpp::QoS(10),
                std::bind(&TaskFrameProviderNode::onMouthPose, this, std::placeholders::_1));

            bottle_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
                bottle_output_topic_, rclcpp::QoS(10));
            cup_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
                cup_output_topic_, rclcpp::QoS(10));
            mouth_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
                mouth_output_topic_, rclcpp::QoS(10));

            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            health_pub_ = create_publisher<std_msgs::msg::Bool>(health_topic_, latched_qos);
            health_reason_pub_ = create_publisher<std_msgs::msg::String>(health_reason_topic_, latched_qos);

            if (broadcast_tf_)
            {
                tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
            }

            if (health_publish_rate_ > 0.0)
            {
                health_timer_ = create_wall_timer(
                    std::chrono::duration<double>(1.0 / health_publish_rate_),
                    std::bind(&TaskFrameProviderNode::publishHealth, this));
            }
        }

    private:
        struct PoseCache
        {
            geometry_msgs::msg::PoseStamped pose;
            rclcpp::Time last_receive_time{0, 0, RCL_ROS_TIME};
            bool has_pose{false};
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

        void onBottlePose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            updateCache(bottle_cache_, *msg);
            bottle_pub_->publish(*msg);
            broadcastPose(*msg, bottle_frame_);
        }

        void onCupPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            updateCache(cup_cache_, *msg);
            cup_pub_->publish(*msg);
            broadcastPose(*msg, cup_frame_);
        }

        void onMouthPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            updateCache(mouth_cache_, *msg);
            mouth_pub_->publish(*msg);
            broadcastPose(*msg, mouth_frame_);
        }

        void updateCache(PoseCache &cache, const geometry_msgs::msg::PoseStamped &pose)
        {
            cache.pose = pose;
            cache.last_receive_time = get_clock()->now();
            cache.has_pose = true;
        }

        void broadcastPose(const geometry_msgs::msg::PoseStamped &pose,
                           const std::string &child_frame)
        {
            if (!broadcast_tf_ || !tf_broadcaster_)
            {
                return;
            }
            if (pose.header.frame_id.empty())
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                     "Skipping TF broadcast for '%s' because frame_id is empty",
                                     child_frame.c_str());
                return;
            }

            geometry_msgs::msg::TransformStamped tf_msg;
            tf_msg.header = pose.header;
            tf_msg.child_frame_id = child_frame;
            tf_msg.transform.translation.x = pose.pose.position.x;
            tf_msg.transform.translation.y = pose.pose.position.y;
            tf_msg.transform.translation.z = pose.pose.position.z;
            tf_msg.transform.rotation = pose.pose.orientation;
            tf_broadcaster_->sendTransform(tf_msg);
        }

        bool isFresh(const PoseCache &cache, const rclcpp::Time &now) const
        {
            if (!cache.has_pose)
            {
                return false;
            }
            if (max_staleness_sec_ <= 0.0)
            {
                return true;
            }
            return (now - cache.last_receive_time).seconds() <= max_staleness_sec_;
        }

        void publishHealth()
        {
            const rclcpp::Time now = get_clock()->now();
            const bool bottle_ok = isFresh(bottle_cache_, now);
            const bool cup_ok = isFresh(cup_cache_, now);
            const bool mouth_ok = isFresh(mouth_cache_, now);

            bool health_ok = false;
            std::string reason = "ok";
            if (require_all_)
            {
                health_ok = bottle_ok && cup_ok && mouth_ok;
                if (!health_ok)
                {
                    reason = "missing:";
                    if (!bottle_ok)
                    {
                        reason += " bottle";
                    }
                    if (!cup_ok)
                    {
                        reason += " cup";
                    }
                    if (!mouth_ok)
                    {
                        reason += " mouth";
                    }
                }
            }
            else
            {
                health_ok = bottle_ok || cup_ok || mouth_ok;
                if (!health_ok)
                {
                    reason = "all_missing_or_stale";
                }
            }

            std_msgs::msg::Bool health_msg;
            health_msg.data = health_ok;
            health_pub_->publish(health_msg);

            std_msgs::msg::String reason_msg;
            reason_msg.data = reason;
            health_reason_pub_->publish(reason_msg);
        }

        std::string bottle_input_topic_;
        std::string cup_input_topic_;
        std::string mouth_input_topic_;
        std::string bottle_output_topic_;
        std::string cup_output_topic_;
        std::string mouth_output_topic_;
        std::string bottle_frame_;
        std::string cup_frame_;
        std::string mouth_frame_;
        std::string health_topic_;
        std::string health_reason_topic_;

        bool require_all_{true};
        double max_staleness_sec_{0.25};
        double health_publish_rate_{10.0};
        bool broadcast_tf_{true};

        PoseCache bottle_cache_;
        PoseCache cup_cache_;
        PoseCache mouth_cache_;

        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr bottle_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cup_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr mouth_sub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr bottle_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cup_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mouth_pub_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr health_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_reason_pub_;
        rclcpp::TimerBase::SharedPtr health_timer_;
        std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    };
} // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<pick_and_place::TaskFrameProviderNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
