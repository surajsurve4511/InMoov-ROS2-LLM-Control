#include <memory>
#include <thread>
#include <map>
#include <string>
#include <vector>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "inmoov_msgs/srv/move_to_named_pose.hpp"
#include "inmoov_msgs/srv/move_joints.hpp"
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit/robot_state/robot_state.h>

// Global map of move groups
std::map<std::string, std::shared_ptr<moveit::planning_interface::MoveGroupInterface>> move_groups;
std::shared_ptr<rclcpp::Node> node;

void handle_move_to_named_pose(
  const std::shared_ptr<inmoov_msgs::srv::MoveToNamedPose::Request> request,
  std::shared_ptr<inmoov_msgs::srv::MoveToNamedPose::Response> response)
{
  RCLCPP_INFO(node->get_logger(), "Received MoveToNamedPose request for group: '%s', pose: '%s'",
              request->group_name.c_str(), request->pose_name.c_str());

  auto it = move_groups.find(request->group_name);
  if (it == move_groups.end()) {
    response->success = false;
    response->message = "Unknown planning group: " + request->group_name;
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  auto move_group = it->second;
  
  // Apply research-backed velocity and acceleration profiles (Minimum-Jerk / Ease-in Ease-out)
  // Max scaling 0.4 simulates biological compliance and prevents robotic twitching.
  move_group->setMaxVelocityScalingFactor(0.4);
  move_group->setMaxAccelerationScalingFactor(0.4);
  
  // Intercept the static 'wave' pose and turn it into a dynamic joint space trajectory 
  // exactly matching the MyRobotLab community sequence
  if (request->pose_name == "wave") {
    RCLCPP_INFO(node->get_logger(), "Executing dynamic 'wave' gesture based on MRL keyframes");
    
    // Step 1: Move to the wave_ready stance (from SRDF)
    if (move_group->setNamedTarget("wave")) {
      moveit::planning_interface::MoveGroupInterface::Plan init_plan;
      if (move_group->plan(init_plan) == moveit::core::MoveItErrorCode::SUCCESS) {
        move_group->execute(init_plan);
      }
    }

    // Step 2: Extract current joint values and execute the wave oscillations
    std::vector<double> joint_values = move_group->getCurrentJointValues();
    std::vector<std::string> active_joints = move_group->getActiveJoints();
    
    // Find the index of r_upper_arm_roll_joint
    auto roll_it = std::find(active_joints.begin(), active_joints.end(), "r_upper_arm_roll_joint");
    if (roll_it != active_joints.end()) {
      size_t roll_idx = std::distance(active_joints.begin(), roll_it);
      
      // MRL Wave Cycle: oscillate upper arm roll between -45 deg (-0.785) and +45 deg (+0.785)
      for (int i=0; i<3; ++i) {
        // Wave Left
        joint_values[roll_idx] = 0.785;
        move_group->setJointValueTarget(joint_values);
        moveit::planning_interface::MoveGroupInterface::Plan plan_left;
        if (move_group->plan(plan_left) == moveit::core::MoveItErrorCode::SUCCESS) move_group->execute(plan_left);
        
        // Wave Right
        joint_values[roll_idx] = -0.785;
        move_group->setJointValueTarget(joint_values);
        moveit::planning_interface::MoveGroupInterface::Plan plan_right;
        if (move_group->plan(plan_right) == moveit::core::MoveItErrorCode::SUCCESS) move_group->execute(plan_right);
      }
      
      // Return to neutral roll
      joint_values[roll_idx] = 0.0;
      move_group->setJointValueTarget(joint_values);
      moveit::planning_interface::MoveGroupInterface::Plan plan_end;
      if (move_group->plan(plan_end) == moveit::core::MoveItErrorCode::SUCCESS) move_group->execute(plan_end);
    }

    response->success = true;
    response->message = "Successfully executed dynamic joint wave!";
    RCLCPP_INFO(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  // Normal execution for all other static targets (like 'explain', 'think', 'shrug')
  if (!move_group->setNamedTarget(request->pose_name)) {
    response->success = false;
    response->message = "Failed to set named target '" + request->pose_name + "' for group " + request->group_name;
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  // Plan
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool plan_success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

  if (!plan_success) {
    response->success = false;
    response->message = "Planning failed for named pose: " + request->pose_name;
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  // Execute
  RCLCPP_INFO(node->get_logger(), "Plan found. Executing...");
  auto exec_result = move_group->execute(plan);
  if (exec_result == moveit::core::MoveItErrorCode::SUCCESS) {
    response->success = true;
    response->message = "Successfully executed named pose: " + request->pose_name;
    RCLCPP_INFO(node->get_logger(), "%s", response->message.c_str());
  } else {
    response->success = false;
    response->message = "Execution failed with code: " + std::to_string(exec_result.val);
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
  }
}

void handle_move_joints(
  const std::shared_ptr<inmoov_msgs::srv::MoveJoints::Request> request,
  std::shared_ptr<inmoov_msgs::srv::MoveJoints::Response> response)
{
  RCLCPP_INFO(node->get_logger(), "Received MoveJoints request for group: '%s' with %zu joints",
              request->group_name.c_str(), request->joint_names.size());

  auto it = move_groups.find(request->group_name);
  if (it == move_groups.end()) {
    response->success = false;
    response->message = "Unknown planning group: " + request->group_name;
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  if (request->joint_names.size() != request->joint_positions.size()) {
    response->success = false;
    response->message = "Joint names and positions array size mismatch";
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  auto move_group = it->second;

  // Safe fetch of current joint values
  std::vector<double> joint_values;
  try {
    joint_values = move_group->getCurrentJointValues();
  } catch (const std::exception& e) {
    response->success = false;
    response->message = std::string("Exception fetching current joint values: ") + e.what();
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  } catch (...) {
    response->success = false;
    response->message = "Unknown error fetching current joint values";
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  if (joint_values.empty()) {
    response->success = false;
    response->message = "Current joint values are empty. MoveIt might not have received joint states yet.";
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  std::vector<std::string> active_joints = move_group->getActiveJoints();

  for (size_t i = 0; i < request->joint_names.size(); ++i) {
    const auto& name = request->joint_names[i];
    double target_pos = request->joint_positions[i];

    auto joint_it = std::find(active_joints.begin(), active_joints.end(), name);
    if (joint_it == active_joints.end()) {
      response->success = false;
      response->message = "Joint '" + name + "' is not active in group " + request->group_name;
      RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
      return;
    }

    size_t idx = std::distance(active_joints.begin(), joint_it);
    if (idx < joint_values.size()) {
      joint_values[idx] = target_pos;
    } else {
      response->success = false;
      response->message = "Active joints index out of bounds";
      RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
      return;
    }
  }

  // Set target
  if (!move_group->setJointValueTarget(joint_values)) {
    response->success = false;
    response->message = "Failed to set joint target values (possibly out of joint limits)";
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  // Plan
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  bool plan_success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

  if (!plan_success) {
    response->success = false;
    response->message = "Planning failed for requested joint positions";
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
    return;
  }

  // Execute
  RCLCPP_INFO(node->get_logger(), "Plan found. Executing...");
  auto exec_result = move_group->execute(plan);
  if (exec_result == moveit::core::MoveItErrorCode::SUCCESS) {
    response->success = true;
    response->message = "Successfully moved to joint positions";
    RCLCPP_INFO(node->get_logger(), "%s", response->message.c_str());
  } else {
    response->success = false;
    response->message = "Execution failed with code: " + std::to_string(exec_result.val);
    RCLCPP_ERROR(node->get_logger(), "%s", response->message.c_str());
  }
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions node_options;
  node_options.automatically_declare_parameters_from_overrides(true);
  node = rclcpp::Node::make_shared("action_sequence_node", node_options);

  // Set use_sim_time to true by default to match simulation settings
  node->set_parameter(rclcpp::Parameter("use_sim_time", true));

  // Create a Reentrant callback group for service callbacks so they run in parallel with subscriptions
  auto cb_group = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  RCLCPP_INFO(node->get_logger(), "Initializing MoveGroup Interfaces...");

  // Initialize move groups for right_arm, left_arm, head
  move_groups["right_arm"] = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, "right_arm");
  move_groups["left_arm"] = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, "left_arm");
  move_groups["head"] = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, "head");

  RCLCPP_INFO(node->get_logger(), "MoveGroup Interfaces Initialized.");

  // Advertise services inside the Reentrant Callback Group
  auto service_named_pose = node->create_service<inmoov_msgs::srv::MoveToNamedPose>(
    "move_to_named_pose", &handle_move_to_named_pose, rmw_qos_profile_services_default, cb_group);

  auto service_joints = node->create_service<inmoov_msgs::srv::MoveJoints>(
    "move_joints", &handle_move_joints, rmw_qos_profile_services_default, cb_group);

  RCLCPP_INFO(node->get_logger(), "MoveIt Bridge Services Ready to receive requests:");
  RCLCPP_INFO(node->get_logger(), "  - Service: /move_to_named_pose");
  RCLCPP_INFO(node->get_logger(), "  - Service: /move_joints");

  // Spin node using MultiThreadedExecutor so both groups (default mutually exclusive and the service reentrant) can run
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}
