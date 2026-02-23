#include <smacc2/smacc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "lxv_bringup/msg/operation_status.hpp"
#include "lxv_bringup/msg/phase_target.hpp"

#include <chrono>
#include <string>
#include <unordered_map>
#include <vector>

namespace pick_and_place
{
    namespace sc = boost::statechart;
    namespace mpl = boost::mpl;

    struct StIdle;
    struct StAutoPhase;
    struct StHoming;
    struct StManual;
    struct StDone;

    struct EvStart : sc::event<EvStart>
    {
    };
    struct EvReset : sc::event<EvReset>
    {
    };
    struct EvHome : sc::event<EvHome>
    {
    };
    struct EvManualTakeover : sc::event<EvManualTakeover>
    {
    };
    struct EvManualReleaseToAuto : sc::event<EvManualReleaseToAuto>
    {
    };
    struct EvManualReleaseToIdle : sc::event<EvManualReleaseToIdle>
    {
    };
    struct EvManualReleaseToDone : sc::event<EvManualReleaseToDone>
    {
    };
    struct EvManualReleaseToHoming : sc::event<EvManualReleaseToHoming>
    {
    };
    struct EvAdvancePhase : sc::event<EvAdvancePhase>
    {
    };
    struct EvSequenceDone : sc::event<EvSequenceDone>
    {
    };
    struct EvMotionFailureToManual : sc::event<EvMotionFailureToManual>
    {
    };
    struct EvMotionFailureToDone : sc::event<EvMotionFailureToDone>
    {
    };

    enum class PhaseMode
    {
        Idle,
        Auto,
        Homing,
        Done,
        Manual
    };

    class TaskStateMachineSmacc : public smacc2::SmaccStateMachineBase<TaskStateMachineSmacc, StIdle>
    {
    public:
        TaskStateMachineSmacc(my_context ctx,
                              smacc2::SignalDetector *signal_detector,
                              rclcpp::NodeOptions node_options = rclcpp::NodeOptions())
            : smacc2::SmaccStateMachineBase<TaskStateMachineSmacc, StIdle>(ctx, signal_detector, node_options)
        {
        }

        void onInitialize() override
        {
            node_ = getNode();
            frame_id_ = getOrDeclareParam("frame_id", std::string("world"));

            phase_topic_ = getOrDeclareParam("phase_topic", std::string("/task_state/phase"));
            mode_topic_ = getOrDeclareParam("mode_topic", std::string("/task_state/mode"));
            active_target_topic_ = getOrDeclareParam("active_target_topic",
                                                     std::string("/task_state/active_target"));
            motion_request_topic_ = getOrDeclareParam("motion_request_topic",
                                                      std::string("/task_state/motion_request"));
            motion_goal_topic_ = getOrDeclareParam("motion_goal_topic",
                                                   std::string("/task_state/motion_goal"));
            motion_result_topic_ = getOrDeclareParam("motion_result_topic",
                                                     std::string("/task_state/motion_result"));
            operations_status_topic_ = getOrDeclareParam("operations_status_topic",
                                                         std::string("/operations_master/status"));
            event_topic_ = getOrDeclareParam("event_topic", std::string("/task_state/event"));
            rosbag_control_topic_ =
                getOrDeclareParam("rosbag_control_topic", std::string("/task_state/rosbag_control"));

            start_service_name_ = getOrDeclareParam("start_service_name", std::string("/task_state/start"));
            reset_service_name_ = getOrDeclareParam("reset_service_name", std::string("/task_state/reset"));
            resume_service_name_ = getOrDeclareParam("resume_service_name", std::string("/task_state/resume"));
            home_service_name_ = getOrDeclareParam("home_service_name", std::string("/task_state/home"));
            manual_takeover_topic_ =
                getOrDeclareParam("manual_takeover_topic", std::string("/task_state/manual_takeover"));
            manual_release_topic_ =
                getOrDeclareParam("manual_release_topic", std::string("/task_state/manual_release"));

            publish_rate_ = getOrDeclareParam("publish_rate", 20.0);
            resume_to_previous_phase_ = getOrDeclareParam("resume_to_previous_phase", true);
            failure_to_manual_ = getOrDeclareParam("failure_to_manual", true);

            const std::vector<std::string> default_sequence{
                "PRE_GRASP",
                "GRASP",
                "LIFT",
                "MOVE_REACH",
                "PLACE",
            };
            phase_sequence_ = getOrDeclareParam("phase_sequence", default_sequence);
            phase_sequence_ = sanitizePhaseSequence(phase_sequence_, default_sequence);
            homing_phase_name_ = getOrDeclareParam("homing_phase_name", std::string("HOMING"));
            resume_phase_ = getOrDeclareParam("resume_phase", std::string("MOVE_REACH"));

            use_fixed_targets_ = getOrDeclareParam("use_fixed_targets", true);

            std::unordered_map<std::string, std::vector<double>> default_targets;
            loadPhaseTargets(default_targets);
            loadPhaseMotionProfiles();
            warnMissingTargets();

            if (findPhaseIndex(resume_phase_) >= phase_sequence_.size())
            {
                RCLCPP_WARN(node_->get_logger(),
                            "resume_phase '%s' not found in phase_sequence. Falling back to '%s'.",
                            resume_phase_.c_str(),
                            phase_sequence_.empty() ? "" : phase_sequence_.front().c_str());
                if (!phase_sequence_.empty())
                {
                    resume_phase_ = phase_sequence_.front();
                }
            }

            auto node = node_;
            operations_status_sub_ = node->create_subscription<lxv_bringup::msg::OperationStatus>(
                operations_status_topic_, rclcpp::QoS(10),
                std::bind(&TaskStateMachineSmacc::onOperationStatus, this, std::placeholders::_1));
            motion_result_sub_ = node->create_subscription<std_msgs::msg::String>(
                motion_result_topic_, rclcpp::QoS(10),
                std::bind(&TaskStateMachineSmacc::onMotionResult, this, std::placeholders::_1));
            manual_takeover_sub_ = node->create_subscription<std_msgs::msg::Empty>(
                manual_takeover_topic_, rclcpp::QoS(10),
                std::bind(&TaskStateMachineSmacc::onManualTakeover, this, std::placeholders::_1));
            manual_release_sub_ = node->create_subscription<std_msgs::msg::Empty>(
                manual_release_topic_, rclcpp::QoS(10),
                std::bind(&TaskStateMachineSmacc::onManualRelease, this, std::placeholders::_1));

            auto latched_qos = rclcpp::QoS(1).transient_local().reliable();
            phase_pub_ = node->create_publisher<std_msgs::msg::String>(phase_topic_, latched_qos);
            mode_pub_ = node->create_publisher<std_msgs::msg::String>(mode_topic_, latched_qos);
            if (!rosbag_control_topic_.empty())
            {
                rosbag_control_pub_ = node->create_publisher<std_msgs::msg::String>(rosbag_control_topic_, latched_qos);
            }
            active_target_pub_ = node->create_publisher<geometry_msgs::msg::PoseStamped>(
                active_target_topic_, rclcpp::QoS(10));
            motion_request_pub_ = node->create_publisher<std_msgs::msg::String>(motion_request_topic_, rclcpp::QoS(10));
            goal_pub_ = node->create_publisher<lxv_bringup::msg::PhaseTarget>(motion_goal_topic_, rclcpp::QoS(10));
            event_pub_ = node->create_publisher<std_msgs::msg::String>(event_topic_, rclcpp::QoS(10));

            start_service_ = node->create_service<std_srvs::srv::Trigger>(
                start_service_name_,
                std::bind(&TaskStateMachineSmacc::onStart, this,
                          std::placeholders::_1, std::placeholders::_2));
            reset_service_ = node->create_service<std_srvs::srv::Trigger>(
                reset_service_name_,
                std::bind(&TaskStateMachineSmacc::onReset, this,
                          std::placeholders::_1, std::placeholders::_2));
            resume_service_ = node->create_service<std_srvs::srv::Trigger>(
                resume_service_name_,
                std::bind(&TaskStateMachineSmacc::onResume, this,
                          std::placeholders::_1, std::placeholders::_2));
            home_service_ = node->create_service<std_srvs::srv::Trigger>(
                home_service_name_,
                std::bind(&TaskStateMachineSmacc::onHome, this,
                          std::placeholders::_1, std::placeholders::_2));

            if (publish_rate_ > 0.0)
            {
                timer_ = node->create_wall_timer(
                    std::chrono::duration<double>(1.0 / publish_rate_),
                    std::bind(&TaskStateMachineSmacc::onTimer, this));
            }
        }

        void setMode(PhaseMode mode)
        {
            mode_ = mode;
        }

        void onStateEntry()
        {
            publishState();
            publishTransitionIfPending();
        }

    private:
        template <typename T>
        T getOrDeclareParam(const std::string &name, const T &default_value)
        {
            T value = default_value;
            auto node = getNode();
            if (node->has_parameter(name))
            {
                node->get_parameter(name, value);
            }
            else
            {
                value = node->declare_parameter<T>(name, default_value);
            }
            return value;
        }

        std::vector<double> getPoseParamAllowEmpty(const std::string &name,
                                                   const std::vector<double> &default_value)
        {
            auto values = getOrDeclareParam(name, default_value);
            if (values.empty())
            {
                return values;
            }
            if (values.size() != 7)
            {
                RCLCPP_WARN(getLogger(),
                            "Parameter '%s' expected 7 values [x,y,z,qx,qy,qz,qw], got %zu. Ignoring.",
                            name.c_str(), values.size());
                return default_value;
            }
            return values;
        }

        std::vector<double> getJointTargetParamAllowEmpty(
            const std::string &name,
            const std::vector<double> &default_value)
        {
            auto values = getOrDeclareParam(name, default_value);
            if (!values.empty() && values.size() < 2)
            {
                RCLCPP_WARN(getLogger(),
                            "Parameter '%s' has only %zu value. Joint targets typically require multiple joints.",
                            name.c_str(), values.size());
            }
            return values;
        }

        std::vector<std::string> getJointTargetNamesParamAllowEmpty(
            const std::string &name,
            const std::vector<std::string> &default_value)
        {
            auto values = getOrDeclareParam(name, default_value);
            if (!values.empty() && values.size() < 2)
            {
                RCLCPP_WARN(getLogger(),
                            "Parameter '%s' has only %zu joint name. Check configuration.",
                            name.c_str(), values.size());
            }
            return values;
        }

        bool isReservedPhaseName(const std::string &phase) const
        {
            return phase == "IDLE" || phase == "DONE" || phase == "MANUAL";
        }

        std::vector<std::string> sanitizePhaseSequence(const std::vector<std::string> &sequence,
                                                       const std::vector<std::string> &fallback)
        {
            std::vector<std::string> sanitized;
            sanitized.reserve(sequence.size());
            for (const auto &phase : sequence)
            {
                if (phase.empty())
                {
                    continue;
                }
                if (isReservedPhaseName(phase))
                {
                    RCLCPP_WARN(getLogger(),
                                "Phase '%s' is reserved (IDLE/DONE/MANUAL). Skipping it in phase_sequence.",
                                phase.c_str());
                    continue;
                }
                sanitized.push_back(phase);
            }

            if (sanitized.empty())
            {
                RCLCPP_WARN(getLogger(),
                            "phase_sequence is empty after sanitization. Falling back to default sequence.");
                return fallback;
            }

            return sanitized;
        }

        void loadPhaseTargets(const std::unordered_map<std::string, std::vector<double>> &defaults)
        {
            phase_targets_.clear();
            phase_joint_targets_.clear();
            phase_joint_target_names_.clear();
            for (const auto &phase : phase_sequence_)
            {
                const auto it = defaults.find(phase);
                const std::vector<double> default_pose = (it != defaults.end())
                                                             ? it->second
                                                             : std::vector<double>{};
                auto pose = getPoseParamAllowEmpty("phase_targets." + phase, default_pose);
                if (pose.size() == 7)
                {
                    phase_targets_[phase] = pose;
                }

                const auto joint_target =
                    getJointTargetParamAllowEmpty("phase_joint_targets." + phase, std::vector<double>{});
                if (!joint_target.empty())
                {
                    phase_joint_targets_[phase] = joint_target;
                }

                const auto joint_names =
                    getJointTargetNamesParamAllowEmpty("phase_joint_target_names." + phase,
                                                       std::vector<std::string>{});
                if (!joint_names.empty())
                {
                    phase_joint_target_names_[phase] = joint_names;
                }

                validatePhaseJointTarget(phase);
            }

            if (isReservedPhaseName(homing_phase_name_))
            {
                RCLCPP_WARN(getLogger(),
                            "homing_phase_name '%s' is reserved (IDLE/DONE/MANUAL). Homing target will be ignored.",
                            homing_phase_name_.c_str());
                return;
            }

            const auto homing_it = defaults.find(homing_phase_name_);
            const std::vector<double> homing_default = (homing_it != defaults.end())
                                                           ? homing_it->second
                                                           : std::vector<double>{};
            auto homing_pose = getPoseParamAllowEmpty("phase_targets." + homing_phase_name_, homing_default);
            if (homing_pose.size() == 7)
            {
                phase_targets_[homing_phase_name_] = homing_pose;
            }

            const auto homing_joint_target =
                getJointTargetParamAllowEmpty("phase_joint_targets." + homing_phase_name_,
                                              std::vector<double>{});
            if (!homing_joint_target.empty())
            {
                phase_joint_targets_[homing_phase_name_] = homing_joint_target;
            }

            const auto homing_joint_names =
                getJointTargetNamesParamAllowEmpty("phase_joint_target_names." + homing_phase_name_,
                                                   std::vector<std::string>{});
            if (!homing_joint_names.empty())
            {
                phase_joint_target_names_[homing_phase_name_] = homing_joint_names;
            }

            validatePhaseJointTarget(homing_phase_name_);
        }

        void validatePhaseJointTarget(const std::string &phase)
        {
            const auto positions_it = phase_joint_targets_.find(phase);
            const auto names_it = phase_joint_target_names_.find(phase);
            if (positions_it == phase_joint_targets_.end())
            {
                if (names_it != phase_joint_target_names_.end())
                {
                    RCLCPP_WARN(getLogger(),
                                "phase_joint_target_names.%s configured without phase_joint_targets.%s. Ignoring names.",
                                phase.c_str(), phase.c_str());
                    phase_joint_target_names_.erase(names_it);
                }
                return;
            }

            if (names_it == phase_joint_target_names_.end())
            {
                return;
            }

            if (names_it->second.size() != positions_it->second.size())
            {
                RCLCPP_WARN(getLogger(),
                            "phase_joint_target_names.%s (%zu) does not match phase_joint_targets.%s (%zu). Ignoring names.",
                            phase.c_str(),
                            names_it->second.size(),
                            phase.c_str(),
                            positions_it->second.size());
                phase_joint_target_names_.erase(names_it);
            }
        }

        void loadPhaseMotionProfiles()
        {
            phase_motion_modes_.clear();
            phase_cartesian_max_step_.clear();
            phase_cartesian_jump_threshold_.clear();
            phase_cartesian_min_fraction_.clear();
            phase_velocity_scaling_.clear();
            phase_acceleration_scaling_.clear();

            auto load_for_phase = [this](const std::string &phase) {
                const std::string mode =
                    getOrDeclareParam("phase_motion_modes." + phase, std::string(""));
                if (!mode.empty())
                {
                    phase_motion_modes_[phase] = mode;
                }

                const double cartesian_max_step =
                    getOrDeclareParam("phase_cartesian_max_step." + phase, 0.0);
                if (cartesian_max_step > 0.0)
                {
                    phase_cartesian_max_step_[phase] = cartesian_max_step;
                }

                const double cartesian_jump_threshold =
                    getOrDeclareParam("phase_cartesian_jump_threshold." + phase, 0.0);
                if (cartesian_jump_threshold >= 0.0)
                {
                    phase_cartesian_jump_threshold_[phase] = cartesian_jump_threshold;
                }

                const double cartesian_min_fraction =
                    getOrDeclareParam("phase_cartesian_min_fraction." + phase, 0.0);
                if (cartesian_min_fraction > 0.0)
                {
                    phase_cartesian_min_fraction_[phase] = cartesian_min_fraction;
                }

                const double velocity_scaling =
                    getOrDeclareParam("phase_velocity_scaling." + phase, 0.0);
                if (velocity_scaling > 0.0)
                {
                    phase_velocity_scaling_[phase] = velocity_scaling;
                }

                const double acceleration_scaling =
                    getOrDeclareParam("phase_acceleration_scaling." + phase, 0.0);
                if (acceleration_scaling > 0.0)
                {
                    phase_acceleration_scaling_[phase] = acceleration_scaling;
                }
            };

            for (const auto &phase : phase_sequence_)
            {
                load_for_phase(phase);
            }
            if (!isReservedPhaseName(homing_phase_name_))
            {
                load_for_phase(homing_phase_name_);
            }
        }

        std::string phaseMotionMode(const std::string &phase) const
        {
            const auto it = phase_motion_modes_.find(phase);
            if (it == phase_motion_modes_.end())
            {
                return {};
            }
            return it->second;
        }

        double phaseValueOrZero(const std::unordered_map<std::string, double> &values,
                                const std::string &phase) const
        {
            const auto it = values.find(phase);
            if (it == values.end())
            {
                return 0.0;
            }
            return it->second;
        }

        void warnMissingTargets() const
        {
            for (const auto &phase : phase_sequence_)
            {
                const bool has_pose_target = phase_targets_.find(phase) != phase_targets_.end();
                const bool has_joint_target = phase_joint_targets_.find(phase) != phase_joint_targets_.end();
                if (!has_pose_target && !has_joint_target)
                {
                    RCLCPP_WARN(node_->get_logger(),
                                "No target configured for phase '%s' (phase_targets.%s or phase_joint_targets.%s). Motion goal will be skipped.",
                                phase.c_str(), phase.c_str(), phase.c_str());
                }
            }
            const bool has_homing_pose = phase_targets_.find(homing_phase_name_) != phase_targets_.end();
            const bool has_homing_joint = phase_joint_targets_.find(homing_phase_name_) != phase_joint_targets_.end();
            if (!has_homing_pose && !has_homing_joint)
            {
                RCLCPP_INFO(node_->get_logger(),
                            "No pose/joint target configured for homing phase '%s' "
                            "(phase_targets.%s / phase_joint_targets.%s). Motion executor may use a named homing target instead.",
                            homing_phase_name_.c_str(), homing_phase_name_.c_str(), homing_phase_name_.c_str());
            }
        }

        size_t findPhaseIndex(const std::string &phase_name) const
        {
            for (size_t i = 0; i < phase_sequence_.size(); ++i)
            {
                if (phase_sequence_[i] == phase_name)
                {
                    return i;
                }
            }
            return phase_sequence_.size();
        }

        void captureManualReturn()
        {
            manual_return_mode_ = mode_;
            if (mode_ == PhaseMode::Auto)
            {
                manual_return_auto_index_ = auto_phase_index_;
            }
        }

        void clearManualResumeOverride()
        {
            manual_resume_override_active_ = false;
            manual_resume_override_index_ = 0;
        }

        void maybeSetManualResumeOverrideFromFailure(const std::string &phase, const std::string &status)
        {
            clearManualResumeOverride();
            if (phase != "GRASP" || status != "grasp_failed")
            {
                return;
            }
            if (mode_ != PhaseMode::Auto || phase_sequence_.empty())
            {
                return;
            }
            const size_t next_index = auto_phase_index_ + 1;
            manual_resume_override_active_ = true;
            manual_resume_override_index_ = next_index;
            if (next_index < phase_sequence_.size())
            {
                RCLCPP_INFO(getLogger(),
                            "GRASP failure will resume at next phase '%s' (index %zu).",
                            phase_sequence_[next_index].c_str(), next_index);
            }
            else
            {
                RCLCPP_INFO(getLogger(),
                            "GRASP failure happened at final phase; resume will transition to DONE.");
            }
        }

        void setPendingTransition(const std::string &reason)
        {
            pending_transition_from_ = currentPhaseName();
            pending_transition_reason_ = reason;
            has_pending_transition_ = true;
        }

        void resumeFromManual(const std::string &reason)
        {
            setPendingTransition(reason);

            if (manual_resume_override_active_ && manual_return_mode_ == PhaseMode::Auto)
            {
                const size_t override_index = manual_resume_override_index_;
                clearManualResumeOverride();
                if (phase_sequence_.empty() || override_index >= phase_sequence_.size())
                {
                    postEvent<EvManualReleaseToDone>();
                    return;
                }
                auto_phase_index_ = override_index;
                postEvent<EvManualReleaseToAuto>();
                return;
            }

            if (resume_to_previous_phase_)
            {
                switch (manual_return_mode_)
                {
                case PhaseMode::Auto:
                    auto_phase_index_ = manual_return_auto_index_;
                    postEvent<EvManualReleaseToAuto>();
                    return;
                case PhaseMode::Idle:
                    postEvent<EvManualReleaseToIdle>();
                    return;
                case PhaseMode::Done:
                    postEvent<EvManualReleaseToDone>();
                    return;
                case PhaseMode::Homing:
                    postEvent<EvManualReleaseToHoming>();
                    return;
                case PhaseMode::Manual:
                default:
                    break;
                }
            }

            if (phase_sequence_.empty())
            {
                postEvent<EvManualReleaseToDone>();
                return;
            }

            size_t index = findPhaseIndex(resume_phase_);
            if (index >= phase_sequence_.size())
            {
                RCLCPP_WARN(getLogger(),
                            "resume_phase '%s' not found in phase_sequence. Falling back to '%s'.",
                            resume_phase_.c_str(), phase_sequence_.front().c_str());
                index = 0;
            }
            auto_phase_index_ = index;
            postEvent<EvManualReleaseToAuto>();
        }

        void onStart(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            clearManualResumeOverride();
            if (mode_ == PhaseMode::Manual)
            {
                response->success = false;
                response->message = "manual mode active";
                return;
            }
            if (mode_ != PhaseMode::Idle && mode_ != PhaseMode::Done)
            {
                response->success = false;
                response->message = "already running";
                return;
            }
            if (phase_sequence_.empty())
            {
                response->success = false;
                response->message = "phase_sequence empty";
                return;
            }
            auto_phase_index_ = 0;
            setPendingTransition("start");
            publishRosbagControl("start");
            postEvent<EvStart>();
            response->success = true;
            response->message = "started";
        }

        void onReset(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            clearManualResumeOverride();
            setPendingTransition("reset");
            postEvent<EvReset>();
            response->success = true;
            response->message = "reset";
        }

        void onResume(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                      std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            if (mode_ != PhaseMode::Manual)
            {
                response->success = false;
                response->message = "not in manual";
                return;
            }
            resumeFromManual("resume");
            response->success = true;
            response->message = "resumed";
        }

        void onHome(const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
                    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
            clearManualResumeOverride();
            if (mode_ != PhaseMode::Idle && mode_ != PhaseMode::Done && mode_ != PhaseMode::Manual)
            {
                response->success = false;
                response->message = "homing only allowed in idle, done, or manual";
                return;
            }
            setPendingTransition("home");
            postEvent<EvHome>();
            response->success = true;
            response->message = "homing";
        }

        void onOperationStatus(const lxv_bringup::msg::OperationStatus::SharedPtr msg)
        {
            if (!msg->active || !msg->requires_manual)
            {
                return;
            }
            if (mode_ == PhaseMode::Manual)
            {
                return;
            }
            RCLCPP_WARN(getLogger(),
                        "Operation status requested manual handover "
                        "(source='%s', category='%s', code='%s')",
                        msg->source.c_str(), msg->category.c_str(), msg->code.c_str());
            clearManualResumeOverride();
            captureManualReturn();
            setPendingTransition("operation_failure");
            postEvent<EvManualTakeover>();
        }

        void onMotionResult(const std_msgs::msg::String::SharedPtr msg)
        {
            const auto parsed = parseMotionResult(msg->data);
            if (parsed.phase.empty())
            {
                return;
            }
            if (currentPhaseName() != parsed.phase)
            {
                return;
            }
            if (mode_ != PhaseMode::Auto && mode_ != PhaseMode::Homing)
            {
                return;
            }

            if (parsed.success)
            {
                clearManualResumeOverride();
                setPendingTransition("motion_success");
                if (mode_ == PhaseMode::Auto)
                {
                    if (auto_phase_index_ + 1 < phase_sequence_.size())
                    {
                        ++auto_phase_index_;
                        postEvent<EvAdvancePhase>();
                    }
                    else
                    {
                        postEvent<EvSequenceDone>();
                    }
                }
                else
                {
                    postEvent<EvSequenceDone>();
                }
            }
            else
            {
                maybeSetManualResumeOverrideFromFailure(parsed.phase, parsed.status);
                setPendingTransition("motion_failed");
                if (failure_to_manual_)
                {
                    captureManualReturn();
                    postEvent<EvMotionFailureToManual>();
                }
                else
                {
                    clearManualResumeOverride();
                    postEvent<EvMotionFailureToDone>();
                }
            }
        }

        void onManualTakeover(const std_msgs::msg::Empty::SharedPtr /*msg*/)
        {
            if (mode_ == PhaseMode::Manual)
            {
                return;
            }
            clearManualResumeOverride();
            captureManualReturn();
            setPendingTransition("manual_takeover");
            postEvent<EvManualTakeover>();
        }

        void onManualRelease(const std_msgs::msg::Empty::SharedPtr /*msg*/)
        {
            if (mode_ != PhaseMode::Manual)
            {
                return;
            }
            resumeFromManual("manual_release");
        }

        void onTimer()
        {
            publishState();
        }

        std::string currentPhaseName() const
        {
            switch (mode_)
            {
            case PhaseMode::Idle:
                return "IDLE";
            case PhaseMode::Manual:
                return "MANUAL";
            case PhaseMode::Done:
                return "DONE";
            case PhaseMode::Homing:
                return homing_phase_name_;
            case PhaseMode::Auto:
                if (phase_sequence_.empty() || auto_phase_index_ >= phase_sequence_.size())
                {
                    return "UNKNOWN";
                }
                return phase_sequence_[auto_phase_index_];
            default:
                return "UNKNOWN";
            }
        }

        std::string modeForState() const
        {
            switch (mode_)
            {
            case PhaseMode::Manual:
                return "manual";
            case PhaseMode::Idle:
                return "idle";
            case PhaseMode::Done:
                return "done";
            default:
                return "auto";
            }
        }

        bool shouldPublishMotion() const
        {
            return mode_ == PhaseMode::Auto || mode_ == PhaseMode::Homing;
        }

        const std::vector<double> *poseForPhase(const std::string &phase) const
        {
            const auto it = phase_targets_.find(phase);
            if (it == phase_targets_.end())
            {
                return nullptr;
            }
            return &it->second;
        }

        const std::vector<double> *jointTargetForPhase(const std::string &phase) const
        {
            const auto it = phase_joint_targets_.find(phase);
            if (it == phase_joint_targets_.end())
            {
                return nullptr;
            }
            return &it->second;
        }

        const std::vector<std::string> *jointTargetNamesForPhase(const std::string &phase) const
        {
            const auto it = phase_joint_target_names_.find(phase);
            if (it == phase_joint_target_names_.end())
            {
                return nullptr;
            }
            return &it->second;
        }

        void publishTransitionIfPending()
        {
            if (!has_pending_transition_)
            {
                return;
            }
            publishTransition(pending_transition_from_, pending_transition_reason_);
            has_pending_transition_ = false;
        }

        void publishTransition(const std::string &from, const std::string &reason)
        {
            std_msgs::msg::String event_msg;
            event_msg.data = "transition " + from + " -> " + currentPhaseName() + " reason=" + reason;
            event_pub_->publish(event_msg);

            publishActiveTarget();
            publishMotionRequest();
            publishMotionGoal();

            if (mode_ == PhaseMode::Done)
            {
                publishRosbagControl("stop");
            }
        }

        struct MotionResult
        {
            std::string phase;
            std::string status;
            bool success{false};
        };

        MotionResult parseMotionResult(const std::string &payload) const
        {
            MotionResult result;
            const auto delim = payload.find(':');
            if (delim == std::string::npos)
            {
                return result;
            }
            result.phase = payload.substr(0, delim);
            result.status = payload.substr(delim + 1);
            result.success = (result.status == "success");
            return result;
        }

        geometry_msgs::msg::PoseStamped buildPoseMsg(const std::vector<double> &pose) const
        {
            geometry_msgs::msg::PoseStamped msg;
            msg.header.stamp = node_->get_clock()->now();
            msg.header.frame_id = frame_id_;
            msg.pose.position.x = pose[0];
            msg.pose.position.y = pose[1];
            msg.pose.position.z = pose[2];
            msg.pose.orientation.x = pose[3];
            msg.pose.orientation.y = pose[4];
            msg.pose.orientation.z = pose[5];
            msg.pose.orientation.w = pose[6];
            return msg;
        }

        void publishState()
        {
            std_msgs::msg::String phase_msg;
            phase_msg.data = currentPhaseName();
            phase_pub_->publish(phase_msg);

            std_msgs::msg::String mode_msg;
            mode_msg.data = modeForState();
            mode_pub_->publish(mode_msg);

            publishActiveTarget();
        }

        void publishActiveTarget()
        {
            if (!use_fixed_targets_)
            {
                return;
            }

            const auto *pose = poseForPhase(currentPhaseName());
            if (!pose)
            {
                return;
            }
            active_target_pub_->publish(buildPoseMsg(*pose));
        }

        void publishMotionRequest()
        {
            if (!shouldPublishMotion())
            {
                return;
            }
            std_msgs::msg::String msg;
            msg.data = currentPhaseName();
            motion_request_pub_->publish(msg);
        }

        void publishMotionGoal()
        {
            if (!shouldPublishMotion())
            {
                return;
            }

            const std::string phase = currentPhaseName();
            const auto *pose = poseForPhase(phase);
            const auto *joint_target = jointTargetForPhase(phase);
            const auto *joint_names = jointTargetNamesForPhase(phase);
            if (!pose && !joint_target && phase != homing_phase_name_)
            {
                return;
            }

            lxv_bringup::msg::PhaseTarget msg;
            msg.phase = phase;
            msg.motion_mode = phaseMotionMode(phase);
            msg.cartesian_max_step = phaseValueOrZero(phase_cartesian_max_step_, phase);
            msg.cartesian_jump_threshold = phaseValueOrZero(phase_cartesian_jump_threshold_, phase);
            msg.cartesian_min_fraction = phaseValueOrZero(phase_cartesian_min_fraction_, phase);
            msg.velocity_scaling = phaseValueOrZero(phase_velocity_scaling_, phase);
            msg.acceleration_scaling = phaseValueOrZero(phase_acceleration_scaling_, phase);
            if (joint_target)
            {
                msg.joint_positions = *joint_target;
                if (joint_names)
                {
                    msg.joint_names = *joint_names;
                }
            }
            if (pose)
            {
                msg.target = buildPoseMsg(*pose);
            }
            else
            {
                msg.target.header.stamp = node_->get_clock()->now();
                msg.target.header.frame_id = frame_id_;
            }
            goal_pub_->publish(msg);
        }

        void publishRosbagControl(const std::string &command)
        {
            if (!rosbag_control_pub_)
            {
                return;
            }
            std_msgs::msg::String msg;
            msg.data = command;
            rosbag_control_pub_->publish(msg);
        }

        std::string frame_id_;
        std::string phase_topic_;
        std::string mode_topic_;
        std::string active_target_topic_;
        std::string motion_request_topic_;
        std::string motion_goal_topic_;
        std::string motion_result_topic_;
        std::string operations_status_topic_;
        std::string event_topic_;
        std::string rosbag_control_topic_;
        std::string start_service_name_;
        std::string reset_service_name_;
        std::string resume_service_name_;
        std::string home_service_name_;
        std::string manual_takeover_topic_;
        std::string manual_release_topic_;

        double publish_rate_{20.0};
        bool resume_to_previous_phase_{true};
        bool failure_to_manual_{true};
        bool use_fixed_targets_{true};
        bool manual_resume_override_active_{false};
        size_t manual_resume_override_index_{0};

        std::vector<std::string> phase_sequence_;
        std::string homing_phase_name_;
        std::string resume_phase_;
        std::unordered_map<std::string, std::vector<double>> phase_targets_;
        std::unordered_map<std::string, std::vector<double>> phase_joint_targets_;
        std::unordered_map<std::string, std::vector<std::string>> phase_joint_target_names_;
        std::unordered_map<std::string, std::string> phase_motion_modes_;
        std::unordered_map<std::string, double> phase_cartesian_max_step_;
        std::unordered_map<std::string, double> phase_cartesian_jump_threshold_;
        std::unordered_map<std::string, double> phase_cartesian_min_fraction_;
        std::unordered_map<std::string, double> phase_velocity_scaling_;
        std::unordered_map<std::string, double> phase_acceleration_scaling_;

        PhaseMode mode_{PhaseMode::Idle};
        PhaseMode manual_return_mode_{PhaseMode::Auto};
        size_t auto_phase_index_{0};
        size_t manual_return_auto_index_{0};

        bool has_pending_transition_{false};
        std::string pending_transition_from_;
        std::string pending_transition_reason_;

        rclcpp::Subscription<lxv_bringup::msg::OperationStatus>::SharedPtr operations_status_sub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr motion_result_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr manual_takeover_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr manual_release_sub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr phase_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr rosbag_control_pub_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr active_target_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr motion_request_pub_;
        rclcpp::Publisher<lxv_bringup::msg::PhaseTarget>::SharedPtr goal_pub_;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_service_;
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr home_service_;
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::Node::SharedPtr node_;
    };

    struct StIdle : smacc2::SmaccState<StIdle, TaskStateMachineSmacc>
    {
        using Base = smacc2::SmaccState<StIdle, TaskStateMachineSmacc>;
        using Base::Base;
        typedef mpl::list<
            smacc2::Transition<EvStart, StAutoPhase>,
            smacc2::Transition<EvHome, StHoming>,
            smacc2::Transition<EvManualTakeover, StManual>,
            smacc2::Transition<EvReset, StIdle>>
            reactions;

        void onEntry()
        {
            auto &sm = static_cast<TaskStateMachineSmacc &>(getStateMachine());
            sm.setMode(PhaseMode::Idle);
            sm.onStateEntry();
        }
    };

    struct StAutoPhase : smacc2::SmaccState<StAutoPhase, TaskStateMachineSmacc>
    {
        using Base = smacc2::SmaccState<StAutoPhase, TaskStateMachineSmacc>;
        using Base::Base;
        typedef mpl::list<
            smacc2::Transition<EvAdvancePhase, StAutoPhase>,
            smacc2::Transition<EvSequenceDone, StDone>,
            smacc2::Transition<EvMotionFailureToManual, StManual>,
            smacc2::Transition<EvMotionFailureToDone, StDone>,
            smacc2::Transition<EvManualTakeover, StManual>,
            smacc2::Transition<EvReset, StIdle>>
            reactions;

        void onEntry()
        {
            auto &sm = static_cast<TaskStateMachineSmacc &>(getStateMachine());
            sm.setMode(PhaseMode::Auto);
            sm.onStateEntry();
        }
    };

    struct StHoming : smacc2::SmaccState<StHoming, TaskStateMachineSmacc>
    {
        using Base = smacc2::SmaccState<StHoming, TaskStateMachineSmacc>;
        using Base::Base;
        typedef mpl::list<
            smacc2::Transition<EvSequenceDone, StDone>,
            smacc2::Transition<EvMotionFailureToManual, StManual>,
            smacc2::Transition<EvMotionFailureToDone, StDone>,
            smacc2::Transition<EvManualTakeover, StManual>,
            smacc2::Transition<EvReset, StIdle>>
            reactions;

        void onEntry()
        {
            auto &sm = static_cast<TaskStateMachineSmacc &>(getStateMachine());
            sm.setMode(PhaseMode::Homing);
            sm.onStateEntry();
        }
    };

    struct StManual : smacc2::SmaccState<StManual, TaskStateMachineSmacc>
    {
        using Base = smacc2::SmaccState<StManual, TaskStateMachineSmacc>;
        using Base::Base;
        typedef mpl::list<
            smacc2::Transition<EvManualReleaseToAuto, StAutoPhase>,
            smacc2::Transition<EvManualReleaseToIdle, StIdle>,
            smacc2::Transition<EvManualReleaseToDone, StDone>,
            smacc2::Transition<EvManualReleaseToHoming, StHoming>,
            smacc2::Transition<EvHome, StHoming>,
            smacc2::Transition<EvReset, StIdle>>
            reactions;

        void onEntry()
        {
            auto &sm = static_cast<TaskStateMachineSmacc &>(getStateMachine());
            sm.setMode(PhaseMode::Manual);
            sm.onStateEntry();
        }
    };

    struct StDone : smacc2::SmaccState<StDone, TaskStateMachineSmacc>
    {
        using Base = smacc2::SmaccState<StDone, TaskStateMachineSmacc>;
        using Base::Base;
        typedef mpl::list<
            smacc2::Transition<EvStart, StAutoPhase>,
            smacc2::Transition<EvHome, StHoming>,
            smacc2::Transition<EvManualTakeover, StManual>,
            smacc2::Transition<EvReset, StIdle>>
            reactions;

        void onEntry()
        {
            auto &sm = static_cast<TaskStateMachineSmacc &>(getStateMachine());
            sm.setMode(PhaseMode::Done);
            sm.onStateEntry();
        }
    };
} // namespace pick_and_place

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    smacc2::run<pick_and_place::TaskStateMachineSmacc>();
    rclcpp::shutdown();
    return 0;
}
