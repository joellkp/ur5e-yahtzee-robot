#pragma once

#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose.hpp"
#include "moveit_msgs/msg/collision_object.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ur_msgs/srv/set_io.hpp"

namespace planning_scene
{
class PlanningScene;
}

namespace arm_control_server
{

class RobotMotion;
struct ExecutionContext;

class DiceOperations
{
public:
  DiceOperations(rclcpp::Node & node, RobotMotion & motion, bool calibration_mode);

  bool valid_pick_position(const geometry_msgs::msg::Pose & pose) const;
  void prepare_scene(const ExecutionContext & context);

  void verify_scene(const planning_scene::PlanningScene & scene) const;
  void observe(const ExecutionContext & context);
  void calibration_ready(const ExecutionContext & context);
  void calibration_pose(const geometry_msgs::msg::Pose & pose, const ExecutionContext & context);
  void pick_die(const geometry_msgs::msg::Pose & detected, const ExecutionContext & context);
  void roll(const ExecutionContext & context);

private:
  geometry_msgs::msg::Pose wrist_pose(const geometry_msgs::msg::Pose & tip) const;
  void set_suction(bool on, const ExecutionContext & context);
  moveit_msgs::msg::CollisionObject in_tool_frame(moveit_msgs::msg::CollisionObject object,
    const geometry_msgs::msg::Pose & wrist) const;
  void apply_attachment(moveit_msgs::msg::CollisionObject object, bool attach);
  void configure_game(rclcpp::Node & node);
  void allow_cup_contact(bool allow);

  RobotMotion & motion_;
  rclcpp::Logger logger_;
  rclcpp::Client<ur_msgs::srv::SetIO>::SharedPtr suction_;
  bool scene_ready_{false};

  std::vector<double> observe_, watch_cup_, calibration_, bounds_min_, bounds_max_;
  Eigen::Vector3d tcp_, cup_center_, cup_retreat_;
  Eigen::Quaterniond pick_rotation_;
  geometry_msgs::msg::Pose cup_contact_, pour_tip_;
  double die_size_, top_z_, top_tolerance_, approach_;
  double suction_settle_, cup_lift_, drop_clearance_, pour_rotation_, cup_height_, cup_transfer_z_;
  int suction_pin_;

  moveit_msgs::msg::CollisionObject cup_, tool_;
  std::vector<moveit_msgs::msg::CollisionObject> world_;
  std::optional<moveit_msgs::msg::CollisionObject> held_payload_;
  bool cup_contact_allowed_{false};
};

}  // namespace arm_control_server
