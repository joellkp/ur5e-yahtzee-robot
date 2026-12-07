#pragma once

#include <atomic>
#include <memory>
#include <thread>

#include "arm_control_interface/action/arm_control.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace arm_control_server
{

class DiceOperations;
class RobotMotion;

class ArmControlServer : public rclcpp::Node
{
public:
  explicit ArmControlServer(const std::atomic<bool> & stopping);
  ~ArmControlServer() override;

  rclcpp::Node::SharedPtr model_node() const;
  bool busy() const;

private:
  using ArmControl = arm_control_interface::action::ArmControl;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ArmControl>;

  bool valid_goal(const ArmControl::Goal & goal) const;
  void run(const std::shared_ptr<GoalHandle> & goal);

  const std::atomic<bool> & stopping_;
  bool calibration_mode_{false};
  double max_pick_age_{0.0};
  std::atomic<bool> needs_inspection_{false};
  std::atomic<bool> busy_{false};
  std::unique_ptr<RobotMotion> motion_;
  std::unique_ptr<DiceOperations> operations_;
  rclcpp_action::Server<ArmControl>::SharedPtr server_;
  std::thread worker_;
};

}  // namespace arm_control_server
