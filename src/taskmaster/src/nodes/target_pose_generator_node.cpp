#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <std_msgs/msg/string.hpp>

#include <tf2/LinearMath/Transform.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <chrono>
#include <string>
#include <vector>

namespace pick_and_place
{
    class TargetPoseGeneratorNode : public rclcpp::Node
    {
    public:
        explicit TargetPoseGeneratorNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("target_pose_generator", options)
        {
            config_topic_ = getOrDeclareParam("config_topic", std::string("/task_planning/episode_config"));
            bottle_topic_ = getOrDeclareParam("bottle_frame_topic", std::string("/task_frames/bottle"));
            cup_topic_ = getOrDeclareParam("cup_frame_topic", std::string("/task_frames/cup"));
            mouth_topic_ = getOrDeclareParam("mouth_frame_topic", std::string("/task_frames/mouth"));

            pregrasp_topic_ = getOrDeclareParam("pregrasp_topic", std::string("/targets/pregrasp"));
            grasp_topic_ = getOrDeclareParam("grasp_topic", std::string("/targets/grasp"));
            pour_pre_topic_ = getOrDeclareParam("pour_pre_topic", std::string("/targets/pour_pre"));
            pour_topic_ = getOrDeclareParam("pour_topic", std::string("/targets/pour"));
            sip_topic_ = getOrDeclareParam("sip_topic", std::string("/targets/sip"));
            place_topic_ = getOrDeclareParam("place_topic", std::string("/targets/place"));
            status_topic_ = getOrDeclareParam("status_topic", std::string("/targets/status"));

            publish_rate_ = getOrDeclareParam("publish_rate", 20.0);
            input_timeout_sec_ = getOrDeclareParam("input_timeout_sec", 0.5);

            pregrasp_offset_ = getVectorParam("pregrasp_offset", {0.0, 0.0, 0.12});
            grasp_offset_ = getVectorParam("grasp_offset", {0.0, 0.0, 0.0});
            pour_pre_offset_ = getVectorParam("pour_pre_offset", {0.0, 0.0, 0.12});
            pour_offset_ = getVectorParam("pour_offset", {0.0, 0.0, 0.08});
            sip_offset_ = getVectorParam("sip_offset", {0.0, 0.0, 0.05});
            place_offset_ = getVectorParam("place_offset", {0.0, 0.0, 0.12});

            config_sub_ = create_subscription<std_msgs::msg::String>(
                config_topic_, rclcpp::QoS(1).transient_local().reliable(),
                std::bind(&TargetPoseGeneratorNode::onConfig, this, std::placeholders::_1));
            bottle_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                bottle_topic_, rclcpp::QoS(10),
                std::bind(&TargetPoseGeneratorNode::onBottle, this, std::placeholders::_1));
            cup_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                cup_topic_, rclcpp::QoS(10),
                std::bind(&TargetPoseGeneratorNode::onCup, this, std::placeholders::_1));
            mouth_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
                mouth_topic_, rclcpp::QoS(10),
                std::bind(&TargetPoseGeneratorNode::onMouth, this, std::placeholders::_1));

            pregrasp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pregrasp_topic_, rclcpp::QoS(10));
            grasp_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(grasp_topic_, rclcpp::QoS(10));
            pour_pre_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pour_pre_topic_, rclcpp::QoS(10));
            pour_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(pour_topic_, rclcpp::QoS(10));
            sip_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(sip_topic_, rclcpp::QoS(10));
            place_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(place_topic_, rclcpp::QoS(10));
            status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(10));

            if (publish_rate_ > 0.0)
            {
                publish_timer_ = create_wall_timer(
                    std::chrono::duration<double>(1.0 / publish_rate_),
                    std::bind(&TargetPoseGeneratorNode::publishTargets, this));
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

        std::vector<double> getVectorParam(const std::string &name, const std::vector<double> &default_value)
        {
            auto values = getOrDeclareParam(name, default_value);
            if (values.size() != default_value.size())
            {
                RCLCPP_WARN(get_logger(),
                            "Parameter '%s' expected %zu values, got %zu. Using defaults.",
                            name.c_str(), default_value.size(), values.size());
                return default_value;
            }
            return values;
        }

        void onConfig(const std_msgs::msg::String::SharedPtr msg)
        {
            last_config_ = msg->data;
            last_config_time_ = get_clock()->now();
        }

        void onBottle(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            updateCache(bottle_cache_, *msg);
        }

        void onCup(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            updateCache(cup_cache_, *msg);
        }

        void onMouth(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
            updateCache(mouth_cache_, *msg);
        }

        void updateCache(PoseCache &cache, const geometry_msgs::msg::PoseStamped &pose)
        {
            cache.pose = pose;
            cache.last_receive_time = get_clock()->now();
            cache.has_pose = true;
        }

        bool isFresh(const PoseCache &cache, const rclcpp::Time &now) const
        {
            if (!cache.has_pose)
            {
                return false;
            }
            if (input_timeout_sec_ <= 0.0)
            {
                return true;
            }
            return (now - cache.last_receive_time).seconds() <= input_timeout_sec_;
        }

        geometry_msgs::msg::Vector3 toVector3(const std::vector<double> &values) const
        {
            geometry_msgs::msg::Vector3 v;
            v.x = values[0];
            v.y = values[1];
            v.z = values[2];
            return v;
        }

        geometry_msgs::msg::PoseStamped applyOffset(const geometry_msgs::msg::PoseStamped &base,
                                                    const geometry_msgs::msg::Vector3 &offset) const
        {
            tf2::Transform base_tf;
            tf2::fromMsg(base.pose, base_tf);
            tf2::Vector3 offset_vec(offset.x, offset.y, offset.z);
            tf2::Vector3 result = base_tf * offset_vec;

            geometry_msgs::msg::PoseStamped out = base;
            out.pose.position.x = result.x();
            out.pose.position.y = result.y();
            out.pose.position.z = result.z();
            out.pose.orientation = base.pose.orientation;
            return out;
        }

        void publishTargets()
        {
            const rclcpp::Time now = get_clock()->now();
            const bool bottle_ok = isFresh(bottle_cache_, now);
            const bool cup_ok = isFresh(cup_cache_, now);
            const bool mouth_ok = isFresh(mouth_cache_, now);

            std::string status = "ok";
            if (!bottle_ok || !cup_ok || !mouth_ok)
            {
                status = "missing:";
                if (!bottle_ok)
                {
                    status += " bottle";
                }
                if (!cup_ok)
                {
                    status += " cup";
                }
                if (!mouth_ok)
                {
                    status += " mouth";
                }
            }

            if (bottle_ok)
            {
                const auto pregrasp = applyOffset(bottle_cache_.pose, toVector3(pregrasp_offset_));
                const auto grasp = applyOffset(bottle_cache_.pose, toVector3(grasp_offset_));
                const auto place = applyOffset(bottle_cache_.pose, toVector3(place_offset_));
                pregrasp_pub_->publish(pregrasp);
                grasp_pub_->publish(grasp);
                place_pub_->publish(place);
            }

            if (cup_ok)
            {
                const auto pour_pre = applyOffset(cup_cache_.pose, toVector3(pour_pre_offset_));
                const auto pour = applyOffset(cup_cache_.pose, toVector3(pour_offset_));
                pour_pre_pub_->publish(pour_pre);
                pour_pub_->publish(pour);
            }

            if (mouth_ok)
            {
                const auto sip = applyOffset(mouth_cache_.pose, toVector3(sip_offset_));
                sip_pub_->publish(sip);
            }

            std_msgs::msg::String status_msg;
            status_msg.data = status;
            status_pub_->publish(status_msg);
        }

        std::string config_topic_;
        std::string bottle_topic_;
        std::string cup_topic_;
        std::string mouth_topic_;
        std::string pregrasp_topic_;
        std::string grasp_topic_;
        std::string pour_pre_topic_;
        std::string pour_topic_;
        std::string sip_topic_;
        std::string place_topic_;
        std::string status_topic_;

        double publish_rate_{20.0};
        double input_timeout_sec_{0.5};

        std::vector<double> pregrasp_offset_;
        std::vector<double> grasp_offset_;
        std::vector<double> pour_pre_offset_;
        std::vector<double> pour_offset_;
        std::vector<double> sip_offset_;
        std::vector<double> place_offset_;

        std::string last_config_;
        rclcpp::Time last_config_time_{0, 0, RCL_ROS_TIME};

        PoseCache bottle_cache_;
        PoseCache cup_cache_;
        PoseCache mouth_cache_;

        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr config_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr bottle_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cup_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr mouth_sub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pregrasp_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr grasp_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pour_pre_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pour_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr sip_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr place_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
        rclcpp::TimerBase::SharedPtr publish_timer_;
    };
} // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<pick_and_place::TargetPoseGeneratorNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
