#include "motion_planning_node.hpp"

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/planning_pipeline/planning_pipeline.h>
#include <moveit_msgs/msg/planning_scene.hpp>


using namespace std;
using namespace Eigen;

MotionPlanningNode::MotionPlanningNode(const rclcpp::NodeOptions &options) : rclcpp::Node("motion_planning_node", options)
{
    service_ = create_service<std_srvs::srv::Trigger>(
    "plan_to_pose",
    std::bind(&MotionPlanningNode::plan, this, std::placeholders::_1, std::placeholders::_2));
    cartesian_lift_service_ = create_service<std_srvs::srv::Trigger>(
    "cartesian_lift",
    std::bind(&MotionPlanningNode::cartesianLift, this, std::placeholders::_1, std::placeholders::_2));
    display_pub_ = create_publisher<moveit_msgs::msg::DisplayTrajectory>(
    "/display_planned_path", 1);
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    "/lettuce/pose_predicted",
    rclcpp::QoS(1),
    std::bind(&MotionPlanningNode::poseCallback, this, std::placeholders::_1));
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

void MotionPlanningNode::setup()
{
    string ns = get_namespace() ;

    // move_group_interface_.reset(new moveit::planning_interface::MoveGroupInterface(shared_from_this(), moveit::planning_interface::MoveGroupInterface::Options(
    //     "yumi_dual_arm", moveit::planning_interface::MoveGroupInterface::ROBOT_DESCRIPTION, ns)));
  
    // move_group_interface_->setPlannerId("RRTConnectkConfigDefault"); // default planner
    // move_group_interface_->setPlanningTime(5);
    // move_group_interface_->setGoalTolerance(0.01);
    // move_group_interface_->setMaxAccelerationScalingFactor(1);
    // move_group_interface_->setMaxVelocityScalingFactor(1);
    // move_group_interface_->setNumPlanningAttempts(10);

    planning_scene_monitor_ = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(shared_from_this(), "robot_description");
    planning_scene_monitor_->startSceneMonitor("/monitored_planning_scene");
    arms_["left"] = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), "left_arm_controller");

    arms_["right"] = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), "right_arm_controller");

    arms_["left"] = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), "left_arm_controller");
    arms_["left"]->setPlannerId("RRTConnectkConfigDefault");
    arms_["left"]->setPlanningTime(5);
    arms_["left"]->setGoalTolerance(0.01);
    arms_["left"]->setMaxAccelerationScalingFactor(1.0);
    arms_["left"]->setMaxVelocityScalingFactor(1.0);
    arms_["left"]->setNumPlanningAttempts(10);

    // Right arm
    arms_["right"] = std::make_unique<moveit::planning_interface::MoveGroupInterface>(
        shared_from_this(), "right_arm_controller");
    arms_["right"]->setPlannerId("RRTConnectkConfigDefault");
    arms_["right"]->setPlanningTime(5);
    arms_["right"]->setGoalTolerance(0.01);
    arms_["right"]->setMaxAccelerationScalingFactor(1.0);
    arms_["right"]->setMaxVelocityScalingFactor(1.0);
    arms_["right"]->setNumPlanningAttempts(10);

    RCLCPP_INFO(get_logger(), "Left arm planning frame: %s", 
            arms_["left"]->getPlanningFrame().c_str());

    RCLCPP_INFO(get_logger(), "Right arm planning frame: %s", 
                arms_["right"]->getPlanningFrame().c_str());
}

bool MotionPlanningNode::jointStateToRobotState(const sensor_msgs::msg::JointState &joint_state, moveit::core::RobotState &state)
{
    if (joint_state.name.size() != joint_state.position.size())
    {
        RCLCPP_ERROR(get_logger(), "Different number of names and positions in JointState message: %u, %u",
                     (unsigned int)joint_state.name.size(), (unsigned int)joint_state.position.size());
        return false;
    }

    std::map<std::string, double> joint_state_map;
    for (unsigned int i = 0; i < joint_state.name.size(); ++i)
        joint_state_map[joint_state.name[i]] = joint_state.position[i];

    state.setVariablePositions(joint_state_map);
    return true;
}

bool MotionPlanningNode::waitForState(
  moveit::planning_interface::MoveGroupInterface &group,
  double timeout)
{
  auto state = group.getCurrentState(timeout);
  if (!state) {
    RCLCPP_ERROR(
      get_logger(),
      "Timed out waiting for current robot state");
    return false;
  }
  return true;
}

void MotionPlanningNode::poseCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(pose_mutex_);
    latest_pose_ = *msg;
    have_pose_ = true;
}

void MotionPlanningNode::plan(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    geometry_msgs::msg::PoseStamped pose_cam;

    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        if (!have_pose_) {
            RCLCPP_WARN(get_logger(), "No target pose received yet");
            response->success = false;
            return;
        }
        pose_cam = latest_pose_;
    }

    // Use ANY arm to get planning frame (they are identical)
    const auto &ref_arm = *arms_.begin()->second;

    geometry_msgs::msg::PoseStamped pose_planning;
    try {
        pose_planning = tf_buffer_->transform(
            pose_cam,
            ref_arm.getPlanningFrame(),
            tf2::durationFromSec(0.1));
    } catch (tf2::TransformException &ex) {
        RCLCPP_ERROR(get_logger(), "TF failed: %s", ex.what());
        response->success = false;
        return;
    }

    geometry_msgs::msg::Pose target_pose;
    target_pose.position = pose_planning.pose.position;

    tf2::Quaternion q;
    q.setRPY(-M_PI / 2.0, 0.0, 0.0);
    q.normalize();
    target_pose.orientation = tf2::toMsg(q);

    std::vector<ArmCandidate> candidates;
    if (target_pose.position.y < 0.0) {
        candidates.push_back({"left_arm_controller", "left"});
        candidates.push_back({"right_arm_controller", "right"});
    } else {
        candidates.push_back({"right_arm_controller", "right"});
        candidates.push_back({"left_arm_controller", "left"});
    }

    for (const auto &arm : candidates)
    {
        auto &arm_group = *arms_.at(arm.arm_id);
        if (!waitForState(arm_group)) {
        response->success = false;
        response->message = "No current robot state";
        return;
        }

        arm_group.setStartStateToCurrentState();
        arm_group.setPoseTarget(target_pose);

        moveit::planning_interface::MoveGroupInterface::Plan plan;
        auto result = arm_group.plan(plan);

        if (result == moveit::core::MoveItErrorCode::SUCCESS)
        {
            last_chosen_arm_ = arm.arm_id;
            response->success = true;
            response->message = arm.arm_id;

            moveit_msgs::msg::DisplayTrajectory msg;
            msg.model_id = arm_group.getRobotModel()->getName();
            moveit::core::robotStateToRobotStateMsg(
                *arm_group.getCurrentState(), msg.trajectory_start);
            msg.trajectory.push_back(plan.trajectory_);

            display_pub_->publish(msg);
            return;
        }

        arm_group.clearPoseTargets();
    }

    response->success = false;
}

// void MotionPlanningNode::cartesianLift(
//     const std::shared_ptr<std_srvs::srv::Trigger::Request>,
//     std::shared_ptr<std_srvs::srv::Trigger::Response> response)
// {
//     if (last_chosen_arm_.empty()) {
//         RCLCPP_WARN(get_logger(), "No arm selected from previous plan.");
//         response->success = false;
//         response->message = "No arm selected";
//         return;
//     }

//     move_group_interface_->setStartStateToCurrentState();
//     move_group_interface_->setJointModelGroup(last_chosen_arm_);

//     // Current end-effector pose
//     geometry_msgs::msg::PoseStamped ee_pose = move_group_interface_->getCurrentPose();

//     // Lift along world Z axis by 0.05 m (example)
//     ee_pose.pose.position.z += 0.05;

//     // Disable collisions for gripper temporarily
//     // (MoveIt collision objects update would go here if needed)
//     move_group_interface_->setPoseTarget(ee_pose);

//     moveit::planning_interface::MoveGroupInterface::Plan plan;
//     auto result = move_group_interface_->plan(plan);

//     if (result == moveit::planning_interface::MoveItErrorCode::SUCCESS) {
//         response->success = true;
//         response->message = last_chosen_arm_;

//         // Publish trajectory for RViz
//         moveit_msgs::msg::DisplayTrajectory display_msg;
//         display_msg.model_id = move_group_interface_->getRobotModel()->getName();
//         display_msg.trajectory_start = plan.start_state_;
//         display_msg.trajectory.push_back(plan.trajectory_);
//         display_pub_->publish(display_msg);

//         // Optional: execute later
//         // move_group_interface_->execute(plan);
//     } else {
//         response->success = false;
//         response->message = "Cartesian lift plan failed";
//     }

//     // Clear target for next request
//     move_group_interface_->clearPoseTargets();
// }

// void MotionPlanningNode::cartesianLift(
//     const std::shared_ptr<std_srvs::srv::Trigger::Request>,
//     std::shared_ptr<std_srvs::srv::Trigger::Response> response)
// {
//     if (last_chosen_arm_.empty()) {
//         RCLCPP_WARN(get_logger(), "No arm selected from previous plan.");
//         response->success = false;
//         response->message = "No arm selected";
//         return;
//     }

//     move_group_interface_->setStartStateToCurrentState();
//     move_group_interface_->setJointModelGroup(last_chosen_arm_);

//     // Current end-effector pose
//     geometry_msgs::msg::PoseStamped ee_pose = move_group_interface_->getCurrentPose();

//     // Build waypoints for Cartesian lift
//     std::vector<geometry_msgs::msg::Pose> waypoints;
//     waypoints.push_back(ee_pose.pose);  // start at current EE pose

//     geometry_msgs::msg::Pose lift_pose = ee_pose.pose;
//     lift_pose.position.z += 0.05;       // lift by 5 cm
//     waypoints.push_back(lift_pose);

//     // Compute Cartesian path
//     moveit_msgs::msg::RobotTrajectory trajectory;
//     const double eef_step = 0.01;      // 1 cm interpolation
//     const double jump_threshold = 0.1; // no jumps allowed
//     double fraction = move_group_interface_->computeCartesianPath(
//         waypoints, eef_step, jump_threshold, trajectory);

//    collision_detection::AllowedCollisionMatrix &acm =
//     planning_scene_monitor_->getPlanningScene()->getAllowedCollisionMatrixNonConst();

//     for (const auto &link : finger_links) {
//         acm.setEntry(link, "octomap", true);  // use dot, not arrow
//     }

//     if (fraction > 0.99) {
//         response->success = true;
//         response->message = last_chosen_arm_;

//         // Publish trajectory for RViz
//         moveit_msgs::msg::DisplayTrajectory display_msg;
//         display_msg.model_id = move_group_interface_->getRobotModel()->getName();
//         robotStateToRobotStateMsg(*move_group_interface_->getCurrentState(), display_msg.trajectory_start);
//         display_msg.trajectory.push_back(trajectory);
//         display_pub_->publish(display_msg);
//         // Optional: execute later
//         // move_group_interface_->execute(trajectory);
//     } else {
//         RCLCPP_WARN(get_logger(), "Cartesian lift failed: fraction = %.2f", fraction);
//         response->success = false;
//         response->message = "Cartesian lift plan failed";
//     }
// }

void MotionPlanningNode::cartesianLift(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
    if (last_chosen_arm_.empty()) {
        RCLCPP_WARN(get_logger(), "No arm selected from previous plan.");
        response->success = false;
        response->message = "No arm selected";
        return;
    }

    // Select the right arm MoveGroupInterface
    auto &arm_group = *arms_[last_chosen_arm_];

    // Start from current state
    arm_group.setStartStateToCurrentState();

    // Current end-effector pose
    geometry_msgs::msg::PoseStamped ee_pose = arm_group.getCurrentPose();

    // Build waypoints for Cartesian lift
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(ee_pose.pose);

    geometry_msgs::msg::Pose lift_pose = ee_pose.pose;
    lift_pose.position.z += 0.05; // lift by 5 cm
    waypoints.push_back(lift_pose);

    // Compute Cartesian path
    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.01;      // 1 cm interpolation
    const double jump_threshold = 0.1; // no jumps allowed
    double fraction = arm_group.computeCartesianPath(waypoints, eef_step, jump_threshold, trajectory);

    // Disable collisions for gripper temporarily
    std::vector<std::string> finger_links = {
        "gripper_r_finger_r", "gripper_r_finger_l",
        "gripper_l_finger_l", "gripper_l_finger_r"
    };

    collision_detection::AllowedCollisionMatrix &acm =
        planning_scene_monitor_->getPlanningScene()->getAllowedCollisionMatrixNonConst();

    for (const auto &link : finger_links) {
        acm.setEntry(link, "octomap", true); // dot, not arrow
    }

    if (fraction > 0.99) {
        response->success = true;
        response->message = last_chosen_arm_;

        // Publish trajectory for RViz
        moveit_msgs::msg::DisplayTrajectory display_msg;
        display_msg.model_id = arm_group.getRobotModel()->getName();
        moveit::core::robotStateToRobotStateMsg(*arm_group.getCurrentState(), display_msg.trajectory_start);
        display_msg.trajectory.push_back(trajectory);

        display_pub_->publish(display_msg);
        // Optional: execute later
        // arm_group.execute(trajectory);
    } else {
        RCLCPP_WARN(get_logger(), "Cartesian lift failed: fraction = %.2f", fraction);
        response->success = false;
        response->message = "Cartesian lift plan failed";
    }
}

void MotionPlanningNode::publishTrajectory(
  const moveit::planning_interface::MoveGroupInterface::Plan &plan)
{
    moveit_msgs::msg::DisplayTrajectory msg;

    msg.model_id = move_group_interface_->getRobotModel()->getName();
    msg.trajectory.push_back(plan.trajectory_);
    msg.trajectory_start = plan.start_state_;

    display_pub_->publish(msg);
}