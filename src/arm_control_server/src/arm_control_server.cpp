#include "arm_control_server/arm_control_server.hpp"

#include <exception>
#include <string>

#include "arm_control_server/dice_operations.hpp"
#include "arm_control_server/robot_motion.hpp"
#include "arm_control_server/support.hpp"

namespace arm_control_server
{

ArmControlServer::ArmControlServer(const std::atomic<bool> & stopping)
: Node("arm_control_ur"), stopping_(stopping)
{
  const bool enabled = read_parameter(*this, "motion_enabled", false);
  const bool verified = read_parameter(*this, "hardware_verified", false);
  const auto mode = read_parameter<std::string>(*this, "operating_mode", "game");
  require(mode == "game" || mode == "calibration", "Unknown arm operating mode.");
  calibration_mode_ = mode == "calibration";
  if (enabled && verified) {
    if (!calibration_mode_) {
      max_pick_age_ = read_positive(*this, "max_pick_age_s", 8.0, 30.0);
    }
    motion_ = std::make_unique<RobotMotion>(*this);
    operations_ = std::make_unique<DiceOperations>(*this, *motion_, calibration_mode_);
    motion_->connect(*this);
    RCLCPP_INFO(get_logger(), "Motion enabled. Waiting for an explicit goal.");
  } else {
    RCLCPP_INFO(get_logger(), "Motion disabled. Both startup flags must be enabled.");
  }

  server_ = rclcpp_action::create_server<ArmControl>(
    this, "arm_control",
    [this](const rclcpp_action::GoalUUID &, const std::shared_ptr<const ArmControl::Goal> goal) {
      if (stopping_ || !motion_ || needs_inspection_ || !valid_goal(*goal) || busy_.exchange(true)) {
        RCLCPP_WARN(get_logger(), "Rejected arm goal %s (disabled, busy, invalid or recovery required).",
          goal->action.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      }
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [this](const std::shared_ptr<GoalHandle> goal) {
      if (worker_.joinable()) {
        worker_.join();
      }
      worker_ = std::thread([this, goal]() {run(goal);});
    });
}

ArmControlServer::~ArmControlServer()
{
  if (worker_.joinable()) {
    worker_.join();
  }
}

rclcpp::Node::SharedPtr ArmControlServer::model_node() const
{
  return motion_ ? motion_->model_node() : nullptr;
}

bool ArmControlServer::busy() const
{
  return busy_;
}

bool ArmControlServer::valid_goal(const ArmControl::Goal & goal) const
{
  if (calibration_mode_) {
    return goal.action == "calibration_ready" ||
      (goal.action == "calibration_pose" && goal.goal.header.frame_id == motion_->base_frame() &&
      valid_pose(goal.goal.pose));
  }
  if (goal.action == "observe" || goal.action == "roll") {
    return true;
  }
  if (goal.goal.header.frame_id != motion_->base_frame()) {
    return false;
  }
  const auto & msg = goal.goal.header.stamp;
  if (goal.action != "pick_die" || msg.sec < 0 || msg.nanosec >= 1000000000U) {
    return false;
  }
  const auto current = now();
  const rclcpp::Time stamp(msg, current.get_clock_type());
  const double age = (current - stamp).seconds();
  return stamp.nanoseconds() > 0 && age >= 0 && age <= max_pick_age_ &&
    operations_->valid_pick_position(goal.goal.pose);
}

void ArmControlServer::run(const std::shared_ptr<GoalHandle> & goal)
{
  const ExecutionContext context{
    [this, &goal]() {return stopping_ || !rclcpp::ok() || goal->is_canceling();},
    [&goal](const std::string & status) {
      auto message = std::make_shared<ArmControl::Feedback>();
      message->status = status;
      goal->publish_feedback(message);
    },
    [this](const planning_scene::PlanningScene & scene) {operations_->verify_scene(scene);},
    [this, &goal, dispatched = false]() mutable {
      if (!dispatched) {
        require(valid_goal(*goal->get_goal()), "The pick target expired during planning.");
        dispatched = true;
      }
    },
  };
  auto result = std::make_shared<ArmControl::Result>();
  try {
    context.check_active();
    operations_->prepare_scene(context);
    const auto request = goal->get_goal();
    require(valid_goal(*request), "The goal expired before motion could start.");
    if (request->action == "roll") {
      operations_->roll(context);
    } else if (request->action == "pick_die") {
      operations_->pick_die(request->goal.pose, context);
    } else if (request->action == "calibration_pose") {
      operations_->calibration_pose(request->goal.pose, context);
    } else if (request->action == "calibration_ready") {
      operations_->calibration_ready(context);
    } else {
      operations_->observe(context);
    }
    context.check_active();
    result->success = true;
    result->status = "Motion sequence completed.";
    goal->succeed(result);
  } catch (const std::exception & error) {
    needs_inspection_ = true;
    result->success = false;
    result->status = error.what();
    if (motion_->execution_pending()) {
      result->status += " Trajectory execution state unknown.";
    }
    result->status += " Inspect the workcell before restarting.";
    RCLCPP_ERROR(get_logger(), "%s", result->status.c_str());
    if (rclcpp::ok()) {
      if (goal->is_canceling() && !motion_->execution_pending()) {
        goal->canceled(result);
      } else {
        goal->abort(result);
      }
    }
  }
  busy_ = false;
}

}  // namespace arm_control_server
