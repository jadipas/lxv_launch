// pick_and_place_node.cpp (ROS 2 Jazzy, MoveIt 2)
// Pick and place task: Multiple consecutive experiments with hardcoded positions

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <franka_msgs/action/homing.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <thread>
#include <vector>
#include <string>
#include <map>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <algorithm>

// Include organized utility headers
#include "lxv_bringup/experiment_types.hpp"
#include "lxv_bringup/string_utils.hpp"
#include "lxv_bringup/pose_utils.hpp"
#include "lxv_bringup/moveit_helpers.hpp"
#include "lxv_bringup/csv_trajectory.hpp"
#include "lxv_bringup/pick_and_place_fsm.hpp"
#include "lxv_bringup/gripper_utils.hpp"

namespace pick_and_place
{   
    using GripperCommandAction = control_msgs::action::GripperCommand;
    using GripperGoalHandle = rclcpp_action::ClientGoalHandle<GripperCommandAction>;
    using FollowJointTrajectoryAction = control_msgs::action::FollowJointTrajectory;
    using FrankaGraspAction = franka_msgs::action::Grasp;
    using FrankaMoveAction = franka_msgs::action::Move;
    using FrankaHomingAction = franka_msgs::action::Homing;
}

using namespace pick_and_place;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions opts;
    opts.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("pick_and_place", opts);
    RCLCPP_INFO(node->get_logger(), "Started pick and place node");

    // Create a separate executor for spinning the node
    // This allows MoveIt's internal executor to work without conflicts
    auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    std::thread spinner([executor]()
                        { executor->spin(); });

    const std::string arm_id = getOrDeclareParameter(node, "arm_id", std::string("fr3"));
    const bool load_gripper = getOrDeclareParameter(node, "load_gripper", true);
    const bool use_fake_hardware = getOrDeclareParameter(node, "use_fake_hardware", false);
    const bool fake_sensor_commands = getOrDeclareParameter(node, "fake_sensor_commands", false);
    const bool use_sim_time = getOrDeclareParameter(node, "use_sim_time", false);
    const bool use_action_gripper = getOrDeclareParameter(node, "use_action_gripper", false);
    const double obj_w = getOrDeclareParameter(node, "obj_w", 0.01); // Object width in meters (default 10mm - reasonable for small objects)
    const double grasp_force = getOrDeclareParameter(node, "grasp_force", 20.0); // Grasp force in Newtons (default 20N)
    const double post_gripper_close_delay_sec = getOrDeclareParameter(node, "post_gripper_close_delay_sec", 1.0);

    // Real-hardware gripper configuration
    const std::string gripper_ns = getOrDeclareParameter(node, "gripper_ns", std::string("franka_gripper"));
    const bool gripper_home_on_start = getOrDeclareParameter(node, "gripper_home_on_start", true);
    const double gripper_speed = getOrDeclareParameter(node, "gripper_speed", 0.1);
    const double gripper_force = getOrDeclareParameter(node, "gripper_force", 20.0);
    const double gripper_eps_inner = getOrDeclareParameter(node, "gripper_eps_inner", 0.002);
    const double gripper_eps_outer = getOrDeclareParameter(node, "gripper_eps_outer", 0.002);
    const bool gripper_broadcast_all = getOrDeclareParameter(node, "gripper_broadcast_all", true);

    RCLCPP_INFO(node->get_logger(), "Launch parameters: arm_id=%s, load_gripper=%s, use_fake_hardware=%s, fake_sensor_commands=%s, use_sim_time=%s, use_action_gripper=%s, obj_w=%.4f, grasp_force=%.2f",
                arm_id.c_str(),
                load_gripper ? "true" : "false",
                use_fake_hardware ? "true" : "false",
                fake_sensor_commands ? "true" : "false",
                use_sim_time ? "true" : "false",
                use_action_gripper ? "true" : "false",
                obj_w,
                grasp_force);

    // NEW CSV trajectory parameters
    const std::string csv_trajectory_path = getOrDeclareParameter(node, "csv_trajectory_path", std::string(""));
    const int csv_stride = getOrDeclareParameter(node, "csv_stride", 1);
    const bool use_cartesian_execution = getOrDeclareParameter(node, "use_cartesian_execution", true);
    const double cartesian_eef_step = getOrDeclareParameter(node, "cartesian_eef_step", 0.01);
    const bool enable_csv_mode = (!csv_trajectory_path.empty());
    if (enable_csv_mode)
    {
        RCLCPP_INFO(node->get_logger(), "CSV mode ENABLED: csv_trajectory_path=%s, csv_stride=%d", csv_trajectory_path.c_str(), csv_stride);
        RCLCPP_INFO(node->get_logger(), "  Execution mode: %s", use_cartesian_execution ? "CARTESIAN (smooth)" : "POINT-BY-POINT (slow)");
        if (use_cartesian_execution)
        {
            RCLCPP_INFO(node->get_logger(), "  Cartesian eef_step: %.3f m", cartesian_eef_step);
        }
    }

    const std::string default_arm_group = arm_id.empty() ? std::string("fer_arm") : arm_id + "_arm";
    const std::string arm_group = getOrDeclareParameter(node, "arm_group", default_arm_group);

    // Note: vendor SRDF doesn't define hand group. Hand control via action servers instead.
    // Set hand_group explicitly if needed (e.g., for custom SRDF with gripper group)
    const std::string default_hand_group = std::string("");  // Empty by default
    const std::string hand_group = getOrDeclareParameter(node, "hand_group", default_hand_group);

    const std::string default_eef_link = arm_id.empty() ? std::string("fer_link8") : arm_id + "_link8";
    const std::string eef_link = getOrDeclareParameter(node, "eef_link", default_eef_link);

    const std::string world_frame = getOrDeclareParameter(node, "world_frame", std::string("world"));

    RCLCPP_INFO(node->get_logger(), "Parameters loaded: arm_group=%s, hand_group=%s, eef_link=%s, world_frame=%s",
                arm_group.c_str(), hand_group.c_str(), eef_link.c_str(), world_frame.c_str());

    // ---- Hardcoded position lists ----
    const double GRIPPER_OFFSET = 0.2; // Offset to account for gripper height
    // List A positions: [x, y, z]
    std::vector<std::vector<double>> list_a = {
        {0.4, -0.2, 0.2 + GRIPPER_OFFSET},  // position x
        {0.5, -0.1, 0.25 + GRIPPER_OFFSET}, // position y
        {0.3, -0.3, 0.15 + GRIPPER_OFFSET}  // position z
    };

    // List B positions: [x, y, z]
    std::vector<std::vector<double>> list_b = {
        {0.4, 0.2, 0.2 + GRIPPER_OFFSET},  // position q
        {0.6, 0.1, 0.15 + GRIPPER_OFFSET}, // position w
        {0.2, 0.3, 0.25 + GRIPPER_OFFSET}  // position e
    };

    // Standard orientation for all poses [qx, qy, qz, qw] (top-down: gripper opening facing down)
    std::vector<double> standard_orientation = {1.0, 0.0, 0.0, 0.0};

    int num_experiments = getOrDeclareParameter(node, "num_experiments", 1);
    if (num_experiments <= 0)
    {
        RCLCPP_WARN(node->get_logger(), "num_experiments must be positive; defaulting to 1");
        num_experiments = 1;
    }

    std::vector<std::string> default_grip_force = {"nominal"};
    std::vector<std::string> default_motion_profile = {"moderate-acceleration"};
    std::vector<std::string> default_perturbation = {"none"};
    std::vector<double> default_perturbation_force = {3.5};

    auto grip_force_param = getOrDeclareParameter(node, "experiment_grip_force", default_grip_force);
    auto motion_profile_param = getOrDeclareParameter(node, "experiment_motion_profile", default_motion_profile);
    auto perturbation_param = getOrDeclareParameter(node, "experiment_perturbation", default_perturbation);
    auto perturbation_force_param = getOrDeclareParameter(node, "experiment_perturbation_force", default_perturbation_force);

    // ---- MoveIt setup ----
    RCLCPP_INFO(node->get_logger(), "Waiting for MoveIt to initialize...");
    rclcpp::sleep_for(std::chrono::seconds(3));

    moveit::planning_interface::MoveGroupInterface arm_mgi(node, arm_group);
    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> hand_mgi;

    // Planning scene interface for adding collision objects
    moveit::planning_interface::PlanningSceneInterface planning_scene_interface;

    // Only create hand MoveGroupInterface if hand_group is not empty.  When the
    // gripper is disabled in the launch file the hand_group parameter will
    // be an empty string, in which case we skip initialization entirely.  Use
    // broad exception handling because MoveGroupInterface may throw types
    // other than std::exception on failure (e.g., rclcpp exceptions).
    if (!hand_group.empty())
    {
        try
        {
            hand_mgi = std::make_unique<moveit::planning_interface::MoveGroupInterface>(node, hand_group);
            RCLCPP_INFO(node->get_logger(), "Hand group '%s' initialized", hand_group.c_str());
        }
        catch (const std::exception &e)
        {
            RCLCPP_WARN(node->get_logger(), "Failed to initialize hand group '%s': %s", hand_group.c_str(), e.what());
            hand_mgi.reset();
        }
        catch (...)
        {
            RCLCPP_WARN(node->get_logger(), "Failed to initialize hand group '%s': unknown error", hand_group.c_str());
            hand_mgi.reset();
        }
    }

    // Create gripper action client if using action-based control
    rclcpp_action::Client<GripperCommandAction>::SharedPtr gripper_action_client;
    rclcpp_action::Client<FollowJointTrajectoryAction>::SharedPtr gripper_joint_traj_client;
    rclcpp_action::Client<FrankaGraspAction>::SharedPtr franka_grasp_client;
    rclcpp_action::Client<FrankaMoveAction>::SharedPtr franka_move_client;
    rclcpp_action::Client<FrankaHomingAction>::SharedPtr franka_homing_client;
    std::unique_ptr<lxv_bringup::FrankaGripperInterface> gripper_interface;

    // Detect if we're in Gazebo by checking use_sim_time parameter
    const bool is_gazebo = use_sim_time && !use_fake_hardware;

    lxv_bringup::FrankaGripperParams gripper_params;
    gripper_params.speed = gripper_speed;
    gripper_params.force = gripper_force;
    gripper_params.eps_inner = gripper_eps_inner;
    gripper_params.eps_outer = gripper_eps_outer;
    if (is_gazebo || use_fake_hardware)
    {
        gripper_params.server_wait = std::chrono::seconds(2);
        gripper_params.result_wait = std::chrono::seconds(10);
    }

    if (use_action_gripper && load_gripper)
    {
        // For Gazebo: use JointTrajectoryController
        if (is_gazebo)
        {
            const std::string gripper_traj_action = "/" + arm_id + "_gripper_controller/follow_joint_trajectory";
            gripper_joint_traj_client = rclcpp_action::create_client<FollowJointTrajectoryAction>(node, gripper_traj_action);
            RCLCPP_INFO(node->get_logger(), "Created Gazebo gripper trajectory action client: %s", gripper_traj_action.c_str());
        }
        // For real hardware: use Franka-specific action servers
        else if (!use_fake_hardware)
        {
            // Use configurable namespace (avoid leading slash to support higher-level namespaces)
            const std::string homing_name = gripper_ns + "/homing";
            const std::string grasp_name = gripper_ns + "/grasp";
            const std::string move_name = gripper_ns + "/move";

            franka_homing_client = rclcpp_action::create_client<FrankaHomingAction>(node, homing_name);
            franka_grasp_client = rclcpp_action::create_client<FrankaGraspAction>(node, grasp_name);
            franka_move_client = rclcpp_action::create_client<FrankaMoveAction>(node, move_name);
            
            RCLCPP_INFO(node->get_logger(), "Created Franka gripper action clients in ns '%s'", gripper_ns.c_str());

            // Wait longer for real hardware initialization
            const auto wait_to = std::chrono::seconds(15);
            bool ready = true;
            if (!franka_move_client->wait_for_action_server(wait_to)) { ready = false; }
            if (!franka_grasp_client->wait_for_action_server(wait_to)) { ready = false; }
            if (!franka_homing_client->wait_for_action_server(wait_to)) { ready = false; }
            if (!ready)
            {
                RCLCPP_ERROR(node->get_logger(), "Franka gripper action servers not available within timeout");
            }
        }
        // For fake hardware with action server (if configured)
        else
        {
            const std::string gripper_action_name = "/" + arm_id + "_gripper_controller/gripper_cmd";
            gripper_action_client = rclcpp_action::create_client<GripperCommandAction>(node, gripper_action_name);
            
            RCLCPP_INFO(node->get_logger(), "Created generic gripper action client for: %s", gripper_action_name.c_str());
        }
    }

    if (use_action_gripper && load_gripper)
    {
        const std::string finger_joint_name = arm_id + "_finger_joint1";
        gripper_interface = std::make_unique<lxv_bringup::FrankaGripperInterface>(
            *node,
            gripper_joint_traj_client,
            gripper_action_client,
            franka_grasp_client,
            franka_move_client,
            franka_homing_client,
            finger_joint_name,
            gripper_broadcast_all);

        if (gripper_home_on_start && franka_homing_client)
        {
            if (!gripper_interface->home(gripper_params))
            {
                RCLCPP_WARN(node->get_logger(), "Gripper homing reported failure");
            }
        }
    }

    arm_mgi.setEndEffectorLink(eef_link);
    arm_mgi.setPoseReferenceFrame(world_frame);
    arm_mgi.setMaxVelocityScalingFactor(0.3);     // Increased from 0.1 for faster execution
    arm_mgi.setMaxAccelerationScalingFactor(0.3); // Increased from 0.1 for faster execution
    arm_mgi.setPlanningTime(10.0);
    arm_mgi.setNumPlanningAttempts(5);
    arm_mgi.allowReplanning(true);

    try
    {
        arm_mgi.setPlannerId("RRTConnect");
    }
    catch (const std::exception &e)
    {
        RCLCPP_WARN(node->get_logger(), "Could not set planner ID: %s", e.what());
    }

    RCLCPP_INFO(node->get_logger(), "MoveIt interface initialized for group '%s'", arm_group.c_str());

    // ---- Add table/floor collision object to planning scene ----
    RCLCPP_INFO(node->get_logger(), "Adding table collision object to planning scene...");
    rclcpp::sleep_for(std::chrono::milliseconds(500)); // Brief delay to ensure planning scene is ready
    
    moveit_msgs::msg::CollisionObject table;
    table.header.frame_id = world_frame;
    table.id = "table";

    // Define table as a box primitive
    shape_msgs::msg::SolidPrimitive table_primitive;
    table_primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    table_primitive.dimensions.resize(3);
    table_primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_X] = 2.0;  // 2m wide (X)
    table_primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Y] = 2.0;  // 2m deep (Y)
    table_primitive.dimensions[shape_msgs::msg::SolidPrimitive::BOX_Z] = 0.05; // 5cm thick (Z)

    // Position table below robot base (z = -0.025 means top surface at z=0)
    geometry_msgs::msg::Pose table_pose;
    table_pose.position.x = 0.0;
    table_pose.position.y = 0.0;
    table_pose.position.z = -0.025; // Half thickness below z=0
    table_pose.orientation.w = 1.0;

    table.primitives.push_back(table_primitive);
    table.primitive_poses.push_back(table_pose);
    table.operation = moveit_msgs::msg::CollisionObject::ADD;

    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    collision_objects.push_back(table);
    planning_scene_interface.addCollisionObjects(collision_objects);
    
    RCLCPP_DEBUG(node->get_logger(), "Table collision object added (2m x 2m x 5cm at z=-0.025)");

    // ---- Move to safe position first ----
    if (!moveToSafePosition(arm_mgi, node))
    {
        RCLCPP_ERROR(node->get_logger(), "Failed to move to safe position. Cannot continue.");
        rclcpp::shutdown();
        spinner.join();
        return 1;
    }

    // ---- Step 1: Open gripper fully and wait 4 seconds ----
    if (hand_mgi || use_action_gripper)
    {
        RCLCPP_INFO(node->get_logger(), "Step 1: Opening gripper fully");
        
        if (use_action_gripper)
        {
            if (gripper_interface)
            {
                const double open_width = 0.08;
                if (!gripper_interface->open(open_width, gripper_params, 5.0))
                {
                    RCLCPP_WARN(node->get_logger(), "Initial gripper opening reported failure");
                }
            }
            else
            {
                RCLCPP_WARN(node->get_logger(), "No action gripper interface available");
            }
        }
        else if (hand_mgi)
        {
            // Open via MoveIt interface
            try
            {
                const auto joint_names = hand_mgi->getJointNames();
                if (!joint_names.empty())
                {
                    std::map<std::string, double> targets;
                    for (const auto &joint : joint_names)
                    {
                        targets[joint] = 0.035; // Open position
                    }
                    hand_mgi->setJointValueTarget(targets);
                    planAndExecute(*hand_mgi, node, 0.2, 0.2);
                    RCLCPP_DEBUG(node->get_logger(), "Initial gripper opening complete");
                }
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node->get_logger(), "Failed to open gripper initially: %s", e.what());
            }
        }
        
        // Wait 4 seconds after opening
        RCLCPP_DEBUG(node->get_logger(), "Waiting 4 seconds after opening...");
        rclcpp::sleep_for(std::chrono::seconds(4));
        
        // ---- Step 2: Close gripper to obj_w width using grasp action ----
        RCLCPP_INFO(node->get_logger(), "Step 2: Grasping with width=%.4f m, force=%.1f N", obj_w, grasp_force);
        
        if (use_action_gripper)
        {
            if (gripper_interface)
            {
                if (!gripper_interface->close(obj_w, gripper_params, gripper_force))
                {
                    RCLCPP_WARN(node->get_logger(), "Gripper close reported failure");
                }
            }
            else
            {
                RCLCPP_WARN(node->get_logger(), "No action gripper interface available");
            }
        }
        else if (hand_mgi)
        {
            // Close via MoveIt interface
            try
            {
                const auto joint_names = hand_mgi->getJointNames();
                if (!joint_names.empty())
                {
                    std::map<std::string, double> targets;
                    for (const auto &joint : joint_names)
                    {
                        targets[joint] = obj_w / 2.0; // Half width per finger
                    }
                    hand_mgi->setJointValueTarget(targets);
                    planAndExecute(*hand_mgi, node, 0.2, 0.2);
                    RCLCPP_DEBUG(node->get_logger(), "Gripper closed to obj_w");
                }
            }
            catch (const std::exception &e)
            {
                RCLCPP_WARN(node->get_logger(), "Failed to close gripper to obj_w: %s", e.what());
            }
        }

        // Ensure the gripper has time to fully settle before any arm motion
        if (post_gripper_close_delay_sec > 0.0)
        {
            RCLCPP_DEBUG(node->get_logger(), "Waiting %.2f s after gripper close...", post_gripper_close_delay_sec);
            rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(post_gripper_close_delay_sec)));
        }
    }
    else
    {
        RCLCPP_INFO(node->get_logger(), "No gripper configured, skipping initial opening and closing");
    }

    // ================================================
    // MAIN EXECUTION LOOP: CSV mode or hardcoded experiments
    // ================================================
    if (enable_csv_mode)
    {
        // ---- CSV MODE: Load trajectories from CSV and execute them ----
        std::vector<CsvTrajectory> trajectories = loadCsvTrajectories(csv_trajectory_path, world_frame, node, csv_stride);
        if (trajectories.empty())
        {
            RCLCPP_ERROR(node->get_logger(), "No trajectories loaded from CSV file. Exiting.");
            rclcpp::shutdown();
            spinner.join();
            return 1;
        }

        RCLCPP_INFO(node->get_logger(), "Executing %zu CSV trajectories", trajectories.size());
        for (size_t i = 0; i < trajectories.size(); ++i)
        {
            const auto &traj = trajectories[i];
            RCLCPP_INFO(node->get_logger(), "=== Trajectory %zu/%zu: %s (%zu poses) ===",
                        i + 1, trajectories.size(), traj.id.c_str(), traj.poses.size());
            
            // Log some sample poses to verify they're loaded correctly
            if (traj.poses.size() > 0)
            {
                RCLCPP_DEBUG(node->get_logger(), "First pose: (%.3f, %.3f, %.3f)",
                           traj.poses[0].position.x, traj.poses[0].position.y, traj.poses[0].position.z);
                if (traj.poses.size() > 1)
                {
                    RCLCPP_DEBUG(node->get_logger(), "Last pose:  (%.3f, %.3f, %.3f)",
                               traj.poses.back().position.x, traj.poses.back().position.y, traj.poses.back().position.z);
                }
            }

            // Execute this trajectory using the selected method
            bool success;
            if (use_cartesian_execution)
            {
                RCLCPP_INFO(node->get_logger(), "  Using CARTESIAN execution mode");
                success = executeCartesianTrajectory(arm_mgi, node, traj.poses, 0.3, 0.3, cartesian_eef_step, true);
            }
            else
            {
                RCLCPP_INFO(node->get_logger(), "  Using POINT-BY-POINT execution mode");
                success = executePoseSequence(arm_mgi, node, traj.poses, 0.3, 0.3);
            }
            
            if (!success)
            {
                RCLCPP_ERROR(node->get_logger(), "Failed executing trajectory %s", traj.id.c_str());
                rclcpp::shutdown();
                spinner.join();
                return 1;
            }

            // After trajectory is done, return to safe home position before starting next trajectory
            if (i + 1 < trajectories.size())
            {
                RCLCPP_INFO(node->get_logger(), "Returning to safe home position before next trajectory");
                if (!moveToSafePosition(arm_mgi, node))
                {
                    RCLCPP_WARN(node->get_logger(), "Could not return to safe home position (robot may be at joint limits). Continuing anyway...");
                    // Don't exit - the next trajectory might still be reachable from current position
                }
                else
                {
                    RCLCPP_DEBUG(node->get_logger(), "Ready for next trajectory '%s'", trajectories[i + 1].id.c_str());
                }
            }
        }

        RCLCPP_INFO(node->get_logger(), "All CSV trajectories executed successfully.");
        
        // ---- Step 3: Return to home and open gripper fully ----
        RCLCPP_INFO(node->get_logger(), "Step 3: Returning to home position");
        if (!moveToSafePosition(arm_mgi, node))
        {
            RCLCPP_ERROR(node->get_logger(), "Failed to return to home position");
        }
        else
        {
            RCLCPP_INFO(node->get_logger(), "Opening gripper fully");
            if (use_action_gripper)
            {
                if (gripper_interface)
                {
                    const double open_width = 0.08;
                    if (!gripper_interface->open(open_width, gripper_params, 5.0))
                    {
                        RCLCPP_WARN(node->get_logger(), "Final gripper opening reported failure");
                    }
                }
                else
                {
                    RCLCPP_WARN(node->get_logger(), "No action gripper interface available");
                }
            }
            else if (hand_mgi)
            {
                try
                {
                    const auto joint_names = hand_mgi->getJointNames();
                    if (!joint_names.empty())
                    {
                        std::map<std::string, double> targets;
                        for (const auto &joint : joint_names)
                        {
                            targets[joint] = 0.035; // Open position
                        }
                        hand_mgi->setJointValueTarget(targets);
                        planAndExecute(*hand_mgi, node, 0.2, 0.2);
                        RCLCPP_DEBUG(node->get_logger(), "Final gripper opening complete");
                    }
                }
                catch (const std::exception &e)
                {
                    RCLCPP_WARN(node->get_logger(), "Failed to open gripper finally: %s", e.what());
                }
            }
        }
    }
    else
    {
        // ---- HARDCODED LEGACY MODE: Execute consecutive pick-and-place experiments ----
        RCLCPP_INFO(node->get_logger(), "Starting %d pick-and-place experiments (legacy)", num_experiments);

        // Create combined position list (alternating between list_a and list_b)
        std::vector<std::vector<double>> all_positions;
        for (size_t i = 0; i < list_a.size(); ++i)
        {
            all_positions.push_back(list_a[i]);
            all_positions.push_back(list_b[i]);
        }

        for (int experiment = 1; experiment <= num_experiments; ++experiment)
        {
            // Calculate start and end position indices
            int start_idx = (experiment - 1) % all_positions.size();
            int end_idx = experiment % all_positions.size();

            // Create poses
            geometry_msgs::msg::PoseStamped start_pose = createPose(
                all_positions[start_idx], standard_orientation, world_frame, node);
            geometry_msgs::msg::PoseStamped end_pose = createPose(
                all_positions[end_idx], standard_orientation, world_frame, node);

            ExperimentSettings settings;
            const std::string grip_force_value = grip_force_param.empty()
                                                     ? std::string("nominal")
                                                     : grip_force_param[(experiment - 1) % grip_force_param.size()];
            settings.grip_force = parseGripForce(grip_force_value, node->get_logger());

            const std::string motion_profile_value = motion_profile_param.empty()
                                                         ? std::string("moderate-acceleration")
                                                         : motion_profile_param[(experiment - 1) % motion_profile_param.size()];
            settings.motion_profile = parseMotionProfile(motion_profile_value, node->get_logger());
            settings.randomize_timing = (settings.motion_profile == MotionProfile::LATERAL_JERK);

            const std::string perturbation_value = perturbation_param.empty()
                                                       ? std::string("none")
                                                       : perturbation_param[(experiment - 1) % perturbation_param.size()];
            settings.perturbation = parsePerturbationMode(perturbation_value, node->get_logger());

            const double perturbation_force_value = perturbation_force_param.empty()
                                                        ? 3.5
                                                        : perturbation_force_param[(experiment - 1) % perturbation_force_param.size()];
            settings.perturbation_force_newtons = perturbation_force_value;

            RCLCPP_INFO(node->get_logger(), "Experiment %d: Moving from (%.3f, %.3f, %.3f) to (%.3f, %.3f, %.3f)",
                        experiment,
                        start_pose.pose.position.x, start_pose.pose.position.y, start_pose.pose.position.z,
                        end_pose.pose.position.x, end_pose.pose.position.y, end_pose.pose.position.z);

            // Execute pick and place via finite state machine
            PickAndPlaceFSM fsm(arm_mgi, hand_mgi, start_pose, end_pose, node, experiment, settings,
                                use_action_gripper, gripper_action_client, franka_grasp_client, franka_move_client);
            if (!fsm.run())
            {
                RCLCPP_ERROR(node->get_logger(), "Experiment %d failed", experiment);
                rclcpp::shutdown();
                spinner.join();
                return 1;
            }

            // Optional: Return to safe position between experiments
            moveToSafePosition(arm_mgi, node);
        }
        
        // ---- Step 3: Return to home and open gripper fully (legacy mode) ----
        RCLCPP_INFO(node->get_logger(), "Step 3: Final return to home position");
        if (!moveToSafePosition(arm_mgi, node))
        {
            RCLCPP_ERROR(node->get_logger(), "Failed to return to home position");
        }
        else
        {
            RCLCPP_INFO(node->get_logger(), "Opening gripper fully");
            if (use_action_gripper)
            {
                if (gripper_interface)
                {
                    const double open_width = 0.08;
                    if (!gripper_interface->open(open_width, gripper_params, 5.0))
                    {
                        RCLCPP_WARN(node->get_logger(), "Final gripper opening reported failure");
                    }
                }
                else
                {
                    RCLCPP_WARN(node->get_logger(), "No action gripper interface available");
                }
            }
            else if (hand_mgi)
            {
                try
                {
                    const auto joint_names = hand_mgi->getJointNames();
                    if (!joint_names.empty())
                    {
                        std::map<std::string, double> targets;
                        for (const auto &joint : joint_names)
                        {
                            targets[joint] = 0.035; // Open position
                        }
                        hand_mgi->setJointValueTarget(targets);
                        planAndExecute(*hand_mgi, node, 0.2, 0.2);
                        RCLCPP_DEBUG(node->get_logger(), "Final gripper opening complete");
                    }
                }
                catch (const std::exception &e)
                {
                    RCLCPP_WARN(node->get_logger(), "Failed to open gripper finally: %s", e.what());
                }
            }
        }
    }

    RCLCPP_INFO(node->get_logger(), "All operations complete. Shutting down.");
    rclcpp::shutdown();
    spinner.join();
    return 0;
}
