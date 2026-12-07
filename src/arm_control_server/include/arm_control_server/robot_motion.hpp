#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "moveit_msgs/action/execute_trajectory.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"
#include "moveit_msgs/msg/robot_trajectory.hpp"
#include "moveit_msgs/srv/apply_planning_scene.hpp"
#include "moveit_msgs/srv/get_cartesian_path.hpp"
#include "moveit_msgs/srv/get_motion_plan.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace planning_scene
{
class PlanningScene;
}

namespace moveit::planning_interface
{
class MoveGroupInterface;
}

namespace arm_control_server
{

// These callbacks belong to one goal. Motion code does not own its Action handle.
struct ExecutionContext
{
  std::function<bool()> stop_requested;
  std::function<void(const std::string &)> publish_feedback;
  std::function<void(const planning_scene::PlanningScene &)> verify_scene;
  std::function<void()> before_trajectory;

  void check_active() const;
  void feedback(const std::string & status) const;
};

class RobotMotion
{
public:
  explicit RobotMotion(rclcpp::Node & node);
  ~RobotMotion();

  // Called after the workcell parameters have passed validation.
  void connect(rclcpp::Node & node);
  rclcpp::Node::SharedPtr model_node() const;
  const std::string & base_frame() const;
  const std::string & tool_link() const;
  bool execution_pending() const;

  std::vector<double> current_joints(const ExecutionContext & context);
  void move_joints(const std::vector<double> & joints, const std::string & status,
    const ExecutionContext & context, bool wrist_only = false);
  void move_pose(const geometry_msgs::msg::Pose & pose, const std::string & status,
    const ExecutionContext & context);
  void cartesian(const std::vector<geometry_msgs::msg::Pose> & waypoints,
    const std::string & status, const ExecutionContext & context);

  moveit_msgs::msg::PlanningScene read_scene(uint32_t components);
  std::shared_ptr<planning_scene::PlanningScene> reconstruct_scene(
    const moveit_msgs::msg::PlanningScene & message) const;
  void apply_scene(const moveit_msgs::msg::PlanningScene & diff);

private:
  using ExecuteTrajectory = moveit_msgs::action::ExecuteTrajectory;

  void verify_robot_kinematics(const std::string & publisher, const std::string & moveit_description);
  void plan(const std::string & status, const ExecutionContext & context, bool wrist_only = false);
  void validate_trajectory(const moveit_msgs::msg::RobotTrajectory & trajectory,
    const planning_scene::PlanningScene & scene, const ExecutionContext & context) const;
  void execute(const moveit_msgs::msg::RobotTrajectory & trajectory, const ExecutionContext & context);

  // Accessed only by the goal worker, from dispatch until a definite outcome.
  bool execution_pending_{false};
  const std::string base_, link_, group_;
  const double speed_, step_, max_joint_step_, execution_timeout_;
  rclcpp::Node::SharedPtr model_node_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_;
  rclcpp::Client<moveit_msgs::srv::GetPlanningScene>::SharedPtr get_scene_;
  rclcpp::Client<moveit_msgs::srv::ApplyPlanningScene>::SharedPtr apply_scene_;
  rclcpp::Client<moveit_msgs::srv::GetMotionPlan>::SharedPtr plan_path_;
  rclcpp::Client<moveit_msgs::srv::GetCartesianPath>::SharedPtr cartesian_path_;
  rclcpp_action::Client<ExecuteTrajectory>::SharedPtr executor_;
};

}  // namespace arm_control_server
