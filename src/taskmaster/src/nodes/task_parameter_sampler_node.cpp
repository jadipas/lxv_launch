#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace pick_and_place
{
    class TaskParameterSamplerNode : public rclcpp::Node
    {
    public:
        explicit TaskParameterSamplerNode(const rclcpp::NodeOptions &options)
            : rclcpp::Node("task_parameter_sampler", options)
        {
            config_topic_ = getOrDeclareParam("config_topic", std::string("/task_planning/episode_config"));
            event_topic_ = getOrDeclareParam("event_topic", std::string("/task_planning/episode_event"));
            sample_service_name_ = getOrDeclareParam("sample_service_name",
                                                     std::string("/task_planning/sample_episode"));
            publish_on_start_ = getOrDeclareParam("publish_on_start", true);
            auto_resample_ = getOrDeclareParam("auto_resample", false);
            sample_period_ = getOrDeclareParam("sample_period", 0.0);
            seed_param_ = getOrDeclareParam("random_seed", 0);

            grasp_offset_min_ = getVectorParam("grasp_offset_min", {-0.02, -0.02, -0.01});
            grasp_offset_max_ = getVectorParam("grasp_offset_max", {0.02, 0.02, 0.02});
            yaw_deg_min_ = getOrDeclareParam("yaw_deg_min", -15.0);
            yaw_deg_max_ = getOrDeclareParam("yaw_deg_max", 15.0);
            approach_distance_min_ = getOrDeclareParam("approach_distance_min", 0.05);
            approach_distance_max_ = getOrDeclareParam("approach_distance_max", 0.15);
            pour_tilt_deg_min_ = getOrDeclareParam("pour_tilt_deg_min", 15.0);
            pour_tilt_deg_max_ = getOrDeclareParam("pour_tilt_deg_max", 60.0);
            speed_scale_min_ = getOrDeclareParam("speed_scale_min", 0.2);
            speed_scale_max_ = getOrDeclareParam("speed_scale_max", 1.0);

            initRng();

            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            config_pub_ = create_publisher<std_msgs::msg::String>(config_topic_, latched_qos);
            event_pub_ = create_publisher<std_msgs::msg::String>(event_topic_, rclcpp::QoS(10));

            sample_service_ = create_service<std_srvs::srv::Trigger>(
                sample_service_name_,
                std::bind(&TaskParameterSamplerNode::onSampleRequest, this,
                          std::placeholders::_1, std::placeholders::_2));

            if (auto_resample_ && sample_period_ > 0.0)
            {
                sample_timer_ = create_wall_timer(
                    std::chrono::duration<double>(sample_period_),
                    std::bind(&TaskParameterSamplerNode::onSampleTimer, this));
            }

            if (publish_on_start_)
            {
                sampleAndPublish("startup");
            }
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

        void initRng()
        {
            if (seed_param_ == 0)
            {
                std::random_device rd;
                seed_ = rd();
            }
            else
            {
                seed_ = static_cast<unsigned int>(seed_param_);
            }
            rng_.seed(seed_);
        }

        double sampleUniform(double min_value, double max_value)
        {
            if (min_value > max_value)
            {
                std::swap(min_value, max_value);
            }
            std::uniform_real_distribution<double> dist(min_value, max_value);
            return dist(rng_);
        }

        std::string buildConfigYaml(std::uint64_t episode_id,
                                    double grasp_x, double grasp_y, double grasp_z,
                                    double yaw_deg, double approach_distance,
                                    double pour_tilt_deg, double speed_scale) const
        {
            std::ostringstream ss;
            ss.setf(std::ios::fixed);
            ss.precision(4);
            ss << "episode_id: " << episode_id << "\n";
            ss << "timestamp_sec: " << get_clock()->now().seconds() << "\n";
            ss << "seed: " << seed_ << "\n";
            ss << "grasp:\n";
            ss << "  offset_xyz: [" << grasp_x << ", " << grasp_y << ", " << grasp_z << "]\n";
            ss << "  yaw_deg: " << yaw_deg << "\n";
            ss << "approach:\n";
            ss << "  distance: " << approach_distance << "\n";
            ss << "pour:\n";
            ss << "  tilt_deg: " << pour_tilt_deg << "\n";
            ss << "speed:\n";
            ss << "  scale: " << speed_scale << "\n";
            return ss.str();
        }

        void onSampleTimer()
        {
            sampleAndPublish("timer");
        }

        void onSampleRequest(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                             std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            sampleAndPublish("service");
            response->success = true;
            response->message = "sampled";
        }

        void sampleAndPublish(const std::string &reason)
        {
            const double grasp_x = sampleUniform(grasp_offset_min_[0], grasp_offset_max_[0]);
            const double grasp_y = sampleUniform(grasp_offset_min_[1], grasp_offset_max_[1]);
            const double grasp_z = sampleUniform(grasp_offset_min_[2], grasp_offset_max_[2]);
            const double yaw_deg = sampleUniform(yaw_deg_min_, yaw_deg_max_);
            const double approach_distance = sampleUniform(approach_distance_min_, approach_distance_max_);
            const double pour_tilt_deg = sampleUniform(pour_tilt_deg_min_, pour_tilt_deg_max_);
            const double speed_scale = sampleUniform(speed_scale_min_, speed_scale_max_);

            std_msgs::msg::String config_msg;
            config_msg.data = buildConfigYaml(episode_counter_++, grasp_x, grasp_y, grasp_z,
                                              yaw_deg, approach_distance, pour_tilt_deg, speed_scale);
            config_pub_->publish(config_msg);

            std_msgs::msg::String event_msg;
            event_msg.data = "episode_config_published reason=" + reason;
            event_pub_->publish(event_msg);
        }

        std::string config_topic_;
        std::string event_topic_;
        std::string sample_service_name_;
        bool publish_on_start_{true};
        bool auto_resample_{false};
        double sample_period_{0.0};
        int seed_param_{0};
        unsigned int seed_{0};
        std::mt19937 rng_;

        std::vector<double> grasp_offset_min_;
        std::vector<double> grasp_offset_max_;
        double yaw_deg_min_{-15.0};
        double yaw_deg_max_{15.0};
        double approach_distance_min_{0.05};
        double approach_distance_max_{0.15};
        double pour_tilt_deg_min_{15.0};
        double pour_tilt_deg_max_{60.0};
        double speed_scale_min_{0.2};
        double speed_scale_max_{1.0};

        std::uint64_t episode_counter_{0};

        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr config_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr sample_service_;
        rclcpp::TimerBase::SharedPtr sample_timer_;
    };
} // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions options;
    auto node = std::make_shared<pick_and_place::TaskParameterSamplerNode>(options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
