#include "arm_control_server/robot_motion.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <stdexcept>

#include "joint_trajectory_controller/trajectory.hpp"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit/move_group_interface/move_group_interface.h"
#include "moveit/robot_trajectory/robot_trajectory.h"
#include "moveit/trajectory_processing/iterative_time_parameterization.h"
#include "moveit_msgs/msg/move_it_error_codes.hpp"
#include "rclcpp/parameter_client.hpp"
#include "urdf/model.h"
#include "arm_control_server/support.hpp"

namespace arm_control_server
{

using namespace std::chrono_literals;
using MoveGroup = moveit::planning_interface::MoveGroupInterface;

namespace
{
bool valid_joint_point(const trajectory_msgs::msg::JointTrajectoryPoint & point, std::size_t count)
{
  const auto finite = [](const Vector & values) {
      return std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);});
    };
  return point.positions.size() == count && finite(point.positions) &&
    (point.velocities.empty() || point.velocities.size() == count) && finite(point.velocities) &&
    (point.accelerations.empty() || point.accelerations.size() == point.velocities.size()) &&
    finite(point.accelerations) && point.effort.empty() && point.time_from_start.sec >= 0 &&
    point.time_from_start.nanosec < 1000000000U;
}

bool same_collision_environment(const moveit_msgs::msg::PlanningScene & a,
  const moveit_msgs::msg::PlanningScene & b)
{
  return a.robot_model_name == b.robot_model_name && a.world == b.world &&
    a.robot_state.attached_collision_objects == b.robot_state.attached_collision_objects &&
    a.allowed_collision_matrix == b.allowed_collision_matrix && a.link_padding == b.link_padding &&
    a.link_scale == b.link_scale && a.fixed_frame_transforms == b.fixed_frame_transforms;
}

bool same_joint_kinematics(const urdf::Joint & a, const urdf::Joint & b)
{
  const auto xyz = [](const urdf::Vector3 & p) {return Eigen::Vector3d(p.x, p.y, p.z);};
  const auto quaternion = [](const urdf::Rotation & q) {
      return Eigen::Quaterniond(q.w, q.x, q.y, q.z);
    };
  const auto & a_origin = a.parent_to_joint_origin_transform;
  const auto & b_origin = b.parent_to_joint_origin_transform;
  return a.name == b.name && a.type == b.type && a.parent_link_name == b.parent_link_name &&
    a.child_link_name == b.child_link_name && xyz(a.axis).isApprox(xyz(b.axis), 1e-8) &&
    (xyz(a_origin.position) - xyz(b_origin.position)).norm() < 1e-8 &&
    quaternion(a_origin.rotation).angularDistance(quaternion(b_origin.rotation)) < 1e-8;
}
}  // namespace

void ExecutionContext::check_active() const
{
  require(!stop_requested(), "Motion canceled or ROS shut down.");
}

void ExecutionContext::feedback(const std::string & status) const
{
  check_active();
  publish_feedback(status);
}

RobotMotion::RobotMotion(rclcpp::Node & node)
: base_(read_parameter<std::string>(node, "base_frame", "base_link")),
  link_(read_parameter<std::string>(node, "ee_link", "wrist_3_link")),
  group_(read_parameter<std::string>(node, "planning_group", "ur_manipulator")),
  speed_(read_positive(node, "speed_scale", 0.1, 1.0)),
  step_(read_positive(node, "cartesian_step_m", 0.005, 0.02)),
  max_joint_step_(read_positive(node, "max_cartesian_joint_step_rad", 0.15, 0.5)),
  execution_timeout_(read_positive(node, "execution_timeout_s", 60.0, 300.0))
{
}

RobotMotion::~RobotMotion() = default;

void RobotMotion::connect(rclcpp::Node & node)
{
  // Use the robot model loaded by the official UR MoveIt launch.
  const auto move_group_node = read_parameter<std::string>(node, "move_group_node", "/move_group");
  auto model_options = rclcpp::NodeOptions().use_global_arguments(false);
  model_options.append_parameter_override("use_sim_time", node.get_parameter("use_sim_time").as_bool());
  model_node_ = std::make_shared<rclcpp::Node>("dice_moveit_client", model_options);
  rclcpp::SyncParametersClient parameters(model_node_, move_group_node);
  require(parameters.wait_for_service(10s), "Start the official UR MoveIt launch first.");
  const auto descriptions = parameters.get_parameters(
    {"robot_description", "robot_description_semantic"}, 5s);
  require(descriptions.size() == 2, "MoveIt URDF and SRDF are required.");
  for (const auto & description : descriptions) {
    require(description.get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
      !description.as_string().empty(), "Missing MoveIt description: " + description.get_name());
    model_node_->declare_parameter(description.get_name(), description.get_parameter_value());
  }
  const auto names = parameters.list_parameters(
    {"robot_description_planning", "robot_description_kinematics"}, 0, 5s).names;
  const auto settings = parameters.get_parameters(names, 5s);
  require(settings.size() == names.size(), "Could not read the MoveIt model settings.");
  for (const auto & setting : settings) {
    if (setting.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
      model_node_->declare_parameter(setting.get_name(), setting.get_parameter_value());
    }
  }
  const auto publisher = read_parameter<std::string>(
    node, "robot_state_publisher_node", "/robot_state_publisher");
  verify_robot_kinematics(publisher, model_node_->get_parameter("robot_description").as_string());

  move_ = std::make_unique<MoveGroup>(model_node_, group_, nullptr, rclcpp::Duration::from_seconds(10));
  const auto & joint_names = move_->getJointNames();
  require(joint_names.size() == 6 && joint_names.back() == "wrist_3_joint" &&
    move_->setEndEffectorLink(link_) && move_->getRobotModel()->hasLinkModel(base_),
    "The configured MoveIt group, wrist joint, end-effector or base frame is incompatible.");
  move_->setPoseReferenceFrame(base_);
  move_->setMaxVelocityScalingFactor(speed_);
  move_->setMaxAccelerationScalingFactor(speed_);
  move_->setPlanningTime(8.0);
  move_->setNumPlanningAttempts(2);

  get_scene_ = node.create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
  apply_scene_ = node.create_client<moveit_msgs::srv::ApplyPlanningScene>("apply_planning_scene");
  plan_path_ = node.create_client<moveit_msgs::srv::GetMotionPlan>("plan_kinematic_path");
  cartesian_path_ = node.create_client<moveit_msgs::srv::GetCartesianPath>("compute_cartesian_path");
  executor_ = rclcpp_action::create_client<ExecuteTrajectory>(&node, "execute_trajectory");
}

rclcpp::Node::SharedPtr RobotMotion::model_node() const
{
  return model_node_;
}

bool RobotMotion::execution_pending() const
{
  return execution_pending_;
}

const std::string & RobotMotion::base_frame() const
{
  return base_;
}

const std::string & RobotMotion::tool_link() const
{
  return link_;
}

void RobotMotion::verify_robot_kinematics(
  const std::string & publisher, const std::string & moveit_description)
{
  rclcpp::SyncParametersClient robot_parameters(model_node_, publisher);
  require(robot_parameters.wait_for_service(10s), "Robot state publisher is unavailable.");
  const auto descriptions = robot_parameters.get_parameters({"robot_description"}, 5s);
  require(descriptions.size() == 1 &&
    descriptions.front().get_type() == rclcpp::ParameterType::PARAMETER_STRING,
    "Robot state publisher has no URDF.");

  urdf::Model driver_model, planning_model;
  require(driver_model.initString(descriptions.front().as_string()) &&
    planning_model.initString(moveit_description), "Unable to parse the two robot descriptions.");
  auto driver_link = driver_model.getLink(link_);
  auto planning_link = planning_model.getLink(link_);
  while (driver_link && planning_link) {
    require(driver_link->name == planning_link->name, "Driver and MoveIt link names differ.");
    if (driver_link->name == base_) {
      return;
    }
    require(driver_link->parent_joint && planning_link->parent_joint &&
      same_joint_kinematics(*driver_link->parent_joint, *planning_link->parent_joint),
      "Driver and MoveIt kinematics differ at " + driver_link->name +
      ". Start MoveIt with the calibrated driver URDF.");
    driver_link = driver_link->getParent();
    planning_link = planning_link->getParent();
  }
  throw std::runtime_error("Unable to find the configured base-to-tool chain in both URDFs.");
}

Vector RobotMotion::current_joints(const ExecutionContext & context)
{
  context.check_active();
  const auto state = move_->getCurrentState(2.0);
  require(static_cast<bool>(state), "No current robot state.");
  Vector joints;
  state->copyJointGroupPositions(group_, joints);
  require(joints.size() == 6, "Unexpected UR joint state.");
  return joints;
}

void RobotMotion::move_joints(const Vector & joints, const std::string & status,
  const ExecutionContext & context, bool wrist_only)
{
  const auto current = current_joints(context);
  if (std::equal(joints.begin(), joints.end(), current.begin(),
      [](double a, double b) {return std::abs(a - b) < 0.001;}))
  {
    return;
  }
  move_->clearPoseTargets();
  require(move_->setJointValueTarget(joints), "Joint target outside MoveIt limits.");
  plan(status, context, wrist_only);
}

void RobotMotion::move_pose(const Pose & pose, const std::string & status,
  const ExecutionContext & context)
{
  current_joints(context);
  require(move_->setPoseTarget(pose, link_), "Invalid Cartesian target for " + status);
  plan(status, context);
}

void RobotMotion::cartesian(const std::vector<Pose> & waypoints, const std::string & status,
  const ExecutionContext & context)
{
  context.feedback(status);
  auto current = move_->getCurrentState(2.0);
  require(static_cast<bool>(current), "No current robot state for Cartesian motion.");
  auto request = std::make_shared<moveit_msgs::srv::GetCartesianPath::Request>();
  request->header.frame_id = base_;
  request->start_state.is_diff = true;  // Preserve the attached tool and payload.
  request->waypoints = waypoints;
  request->group_name = group_;
  request->link_name = link_;
  request->max_step = step_;
  request->jump_threshold = 2.0;
  request->avoid_collisions = true;
  require(cartesian_path_->wait_for_service(2s), "MoveIt Cartesian planner unavailable.");
  auto future = cartesian_path_->async_send_request(request);
  if (future.wait_for(12s) != std::future_status::ready) {
    cartesian_path_->remove_pending_request(future);
    throw std::runtime_error("MoveIt Cartesian planning timed out for " + status);
  }
  const auto response = future.get();
  auto trajectory = response->solution;
  const auto & points = trajectory.joint_trajectory.points;
  require(response->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS &&
    response->fraction >= 1.0 &&
    points.size() >= 2, "Incomplete Cartesian path for " + status);
  require(trajectory.joint_trajectory.joint_names == move_->getJointNames() &&
    trajectory.multi_dof_joint_trajectory.points.empty(), "Unexpected Cartesian trajectory joints.");
  for (const auto & point : points) {
    require(valid_joint_point(point, trajectory.joint_trajectory.joint_names.size()),
      "Invalid Cartesian joint point.");
  }
  for (std::size_t i = 1; i < points.size(); ++i) {
    for (std::size_t j = 0; j < points[i].positions.size(); ++j) {
      require(std::abs(points[i].positions[j] - points[i - 1].positions[j]) <= max_joint_step_,
        "Joint jump detected in Cartesian path.");
    }
  }

  // The Humble Cartesian service may resample the IK path. Validate the final spline in execute().
  robot_trajectory::RobotTrajectory timed(move_->getRobotModel(), group_);
  timed.setRobotTrajectoryMsg(*current, trajectory);
  trajectory_processing::IterativeParabolicTimeParameterization retime;
  require(retime.computeTimeStamps(timed, speed_, speed_), "Could not time the Cartesian path.");
  timed.getRobotTrajectoryMsg(trajectory);
  execute(trajectory, context);
}

void RobotMotion::plan(
  const std::string & status, const ExecutionContext & context, bool wrist_only)
{
  context.feedback(status);
  move_->setStartStateToCurrentState();
  auto request = std::make_shared<moveit_msgs::srv::GetMotionPlan::Request>();
  move_->constructMotionPlanRequest(request->motion_plan_request);
  require(plan_path_->wait_for_service(2s), "MoveIt motion planner unavailable.");
  auto future = plan_path_->async_send_request(request);
  if (future.wait_for(12s) != std::future_status::ready) {
    plan_path_->remove_pending_request(future);
    throw std::runtime_error("MoveIt planning timed out for " + status);
  }
  const auto outcome = future.get();
  const auto & response = outcome->motion_plan_response;
  require(response.error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS,
    "MoveIt planning failed for " + status);
  if (wrist_only) {
    const auto & joints = response.trajectory.joint_trajectory;
    const auto wrist = std::find(joints.joint_names.begin(), joints.joint_names.end(), "wrist_3_joint");
    require(wrist != joints.joint_names.end() && !joints.points.empty(), "Invalid wrist trajectory.");
    const auto & start = joints.points.front().positions;
    require(start.size() == joints.joint_names.size(), "Invalid wrist trajectory start.");
    for (const auto & point : joints.points) {
      require(point.positions.size() == start.size(), "Invalid wrist trajectory point.");
      for (std::size_t j = 0; j < start.size(); ++j) {
        if (joints.joint_names[j] != "wrist_3_joint") {
          require(std::abs(point.positions[j] - start[j]) <= 0.02,
            "Pouring trajectory moves joints other than the wrist.");
        }
      }
    }
  }
  execute(response.trajectory, context);
}

void RobotMotion::validate_trajectory(const moveit_msgs::msg::RobotTrajectory & trajectory,
  const planning_scene::PlanningScene & scene, const ExecutionContext & context) const
{
  const auto & joints = trajectory.joint_trajectory;
  const auto & points = joints.points;
  require(joints.joint_names == move_->getJointNames() &&
    trajectory.multi_dof_joint_trajectory.points.empty(), "Unexpected trajectory joints.");
  constexpr int64_t sample_period_ns = 2'000'000;
  int64_t previous_time = -1;
  for (const auto & point : points) {
    const auto time = rclcpp::Duration(point.time_from_start);
    require(time.nanoseconds() > previous_time && time.seconds() < execution_timeout_ &&
      valid_joint_point(point, joints.joint_names.size()),
      "Invalid joint trajectory point or duration.");
    previous_time = time.nanoseconds();
  }
  require(rclcpp::Duration(points.front().time_from_start).nanoseconds() == 0,
    "Cannot validate an implicit lead-in to the first point.");
  moveit::core::RobotState state(scene.getCurrentState());
  const auto * group = state.getJointModelGroup(group_);
  Vector previous;
  state.copyJointGroupPositions(group, previous);
  auto check_sample = [&](const Vector & positions) {
      for (std::size_t j = 0; j < positions.size(); ++j) {
        require(std::isfinite(positions[j]) && std::abs(previous[j] - positions[j]) <= 0.01,
          "Trajectory start mismatch or insufficient joint-space sampling.");
      }
      state.setJointGroupPositions(group, positions);
      state.update();
      require(state.satisfiesBounds(group) && scene.isStateValid(state),
        "The final trajectory violates joint limits or collides with the current scene.");
      previous = positions;
    };
  check_sample(points.front().positions);

  // Use the Humble trajectory controller's spline, including the final derivatives.
  // Limit both sample time (2 ms) and accepted joint spacing (0.01 rad).
  joint_trajectory_controller::Trajectory spline;
  trajectory_msgs::msg::JointTrajectoryPoint sample;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const auto & a = points[i - 1];
    const auto & b = points[i];
    const auto begin = rclcpp::Duration(a.time_from_start).nanoseconds();
    const auto end = rclcpp::Duration(b.time_from_start).nanoseconds();
    const int64_t steps = std::max<int64_t>(2, (end - begin + sample_period_ns - 1) / sample_period_ns);
    for (int64_t j = 1; j < steps; ++j) {
      context.check_active();
      const rclcpp::Time time(begin + (end - begin) * j / steps);
      spline.interpolate_between_points(rclcpp::Time(begin), a, rclcpp::Time(end), b, time, sample);
      check_sample(sample.positions);
    }
    check_sample(b.positions);
  }
}

void RobotMotion::execute(
  const moveit_msgs::msg::RobotTrajectory & trajectory, const ExecutionContext & context)
{
  const auto & points = trajectory.joint_trajectory.points;
  require(points.size() >= 2, "MoveIt returned an empty or stationary trajectory.");
  require(executor_->wait_for_action_server(2s), "MoveIt trajectory execution is unavailable.");
  context.check_active();
  const auto source = read_scene(0);
  const auto scene = reconstruct_scene(source);
  context.verify_scene(*scene);
  validate_trajectory(trajectory, *scene, context);
  const auto latest = read_scene(0);
  require(same_collision_environment(source, latest),
    "Planning scene changed during trajectory validation.");
  const auto & joint_state = latest.robot_state.joint_state;
  const auto & names = trajectory.joint_trajectory.joint_names;
  require(joint_state.name.size() == joint_state.position.size(), "Incomplete current joint state.");
  for (std::size_t j = 0; j < names.size(); ++j) {
    const auto found = std::find(joint_state.name.begin(), joint_state.name.end(), names[j]);
    require(found != joint_state.name.end() &&
      std::abs(joint_state.position[found - joint_state.name.begin()] - points.front().positions[j]) <= 0.01,
      "Robot no longer at the validated trajectory start.");
  }
  context.check_active();
  context.before_trajectory();
  ExecuteTrajectory::Goal request;
  request.trajectory = trajectory;
  auto expired = std::make_shared<std::atomic<bool>>(false);
  rclcpp_action::Client<ExecuteTrajectory>::SendGoalOptions options;
  // The goal may already be executing when its acknowledgment times out.
  // Either the worker or the executor callback handles a late reply, once.
  const auto cancel_late = [client = std::weak_ptr(executor_), expired](const auto & handle) {
      auto action = client.lock();
      if (handle && action && expired->exchange(false) && rclcpp::ok()) {
        try {
          action->async_cancel_goal(handle);
        } catch (const std::exception & error) {
          RCLCPP_ERROR(rclcpp::get_logger("arm_control_ur"), "Late trajectory cancel: %s", error.what());
        }
      }
    };
  options.goal_response_callback = cancel_late;
  execution_pending_ = true;
  auto pending = executor_->async_send_goal(request, options);
  if (pending.wait_for(3s) != std::future_status::ready) {
    *expired = true;
    move_->stop();
    if (pending.wait_for(3s) == std::future_status::ready) {
      const auto late = pending.get();
      if (late) {
        cancel_late(late);
        auto result = executor_->async_get_result(late);
        if (result.wait_for(3s) == std::future_status::ready) {
          execution_pending_ = result.get().code == rclcpp_action::ResultCode::UNKNOWN;
        }
      } else {
        execution_pending_ = false;
      }
    }
    throw std::runtime_error("MoveIt trajectory acknowledgment timed out.");
  }
  const auto handle = pending.get();
  if (!handle) {
    execution_pending_ = false;
    throw std::runtime_error("MoveIt rejected trajectory execution.");
  }
  auto result = executor_->async_get_result(handle);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(execution_timeout_);
  while (result.wait_for(50ms) != std::future_status::ready) {
    if (context.stop_requested() || std::chrono::steady_clock::now() >= deadline) {
      if (rclcpp::ok()) {
        move_->stop();
        executor_->async_cancel_goal(handle);
        if (result.wait_for(3s) == std::future_status::ready) {
          execution_pending_ = result.get().code == rclcpp_action::ResultCode::UNKNOWN;
        }
      }
      throw std::runtime_error("Trajectory interrupted.");
    }
  }
  const auto outcome = result.get();
  execution_pending_ = outcome.code == rclcpp_action::ResultCode::UNKNOWN;
  require(outcome.code == rclcpp_action::ResultCode::SUCCEEDED && outcome.result &&
    outcome.result->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS,
    "MoveIt reported unsuccessful execution.");
  context.check_active();
}

moveit_msgs::msg::PlanningScene RobotMotion::read_scene(uint32_t components)
{
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = components;
  require(get_scene_->wait_for_service(2s), "Planning scene service unavailable.");
  auto future = get_scene_->async_send_request(request);
  if (future.wait_for(2s) != std::future_status::ready) {
    get_scene_->remove_pending_request(future);
    throw std::runtime_error("Planning scene request timed out.");
  }
  return future.get()->scene;
}

std::shared_ptr<planning_scene::PlanningScene> RobotMotion::reconstruct_scene(
  const moveit_msgs::msg::PlanningScene & message) const
{
  require(!message.is_diff && message.robot_model_name == move_->getRobotModel()->getName() &&
    !message.robot_state.joint_state.name.empty(), "MoveIt returned an incomplete planning scene.");
  auto scene = std::make_shared<planning_scene::PlanningScene>(move_->getRobotModel());
  require(scene->setPlanningSceneMsg(message), "Could not reconstruct the current planning scene.");
  return scene;
}

void RobotMotion::apply_scene(const moveit_msgs::msg::PlanningScene & diff)
{
  require(apply_scene_->wait_for_service(2s), "MoveIt scene updates are unavailable.");
  auto request = std::make_shared<moveit_msgs::srv::ApplyPlanningScene::Request>();
  request->scene = diff;
  request->scene.is_diff = true;
  auto future = apply_scene_->async_send_request(request);
  if (future.wait_for(2s) != std::future_status::ready) {
    apply_scene_->remove_pending_request(future);
    throw std::runtime_error("Planning scene update timed out.");
  }
  require(future.get()->success, "MoveIt rejected a planning scene update.");
}

}  // namespace arm_control_server
