#pragma once

#include <rclcpp/node.hpp>
#include "moveit_ik.hpp"
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit_msgs/msg/display_robot_state.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <std_srvs/srv/trigger.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit/robot_state/conversions.h>
#include <moveit/common_planning_interface_objects/common_objects.h>
#include <unordered_map>


class MotionPlanningNode: public rclcpp::Node {
public:
    MotionPlanningNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions()) ;

    void setup() ;

private:

    // using MotionPlanningSrv = grasp_planner_msgs::srv::MotionPlanning ;
    rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_pub_;


private:
    struct ArmCandidate
    {
        std::string group_name;
        std::string arm_id;
    };
    std::map<std::string, std::unique_ptr<moveit::planning_interface::MoveGroupInterface>> arms_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    // void computeMotionPlan(const std::vector<double> &lp, const std::vector<double> &rp, MotionPlanningSrv::Response &response) ;
    bool jointStateToRobotState(const sensor_msgs::msg::JointState &joint_state, moveit::core::RobotState &state);
    // void publishTrajectory(
    // const moveit::planning_interface::MoveGroupInterface::Plan &plan);
    void publishTrajectory(const moveit::planning_interface::MoveGroupInterface::Plan &plan);
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;

    // Cached pose
    geometry_msgs::msg::PoseStamped latest_pose_;
    bool have_pose_{false};
    std::mutex pose_mutex_;

    // Callback
    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_ ;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cartesian_lift_service_;

    // Store the last chosen arm from Service 1
    std::string last_chosen_arm_;
    void plan(const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    void cartesianLift(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
    bool waitForState(
  moveit::planning_interface::MoveGroupInterface &group,
  double timeout = 1.0);
    
    planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
    std::shared_ptr<rclcpp::Publisher<moveit_msgs::msg::DisplayRobotState>> robot_state_publisher_ ;
    std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface_ ;
};
