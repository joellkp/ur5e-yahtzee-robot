#include "arm_control_server/dice_operations.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <future>
#include <thread>
#include <utility>

#include "arm_control_server/robot_motion.hpp"
#include "moveit/planning_scene/planning_scene.h"
#include "moveit_msgs/msg/attached_collision_object.hpp"
#include "moveit_msgs/msg/planning_scene_components.hpp"
#include "shape_msgs/msg/solid_primitive.hpp"
#include "arm_control_server/support.hpp"

namespace arm_control_server
{

using namespace std::chrono_literals;
using Object = moveit_msgs::msg::CollisionObject;
using Primitive = shape_msgs::msg::SolidPrimitive;

namespace
{
constexpr char tool_id[] = "dice_robot_tool";
constexpr char board_tool_id[] = "dice_robot_chessboard";
constexpr char cup_id[] = "dice_robot_cup";
constexpr char die_id[] = "dice_robot_held_die";

Pose read_pose(rclcpp::Node & node, const std::string & name)
{
  const auto p = read_numbers(node, name, 7);
  const auto pose = make_pose({p[0], p[1], p[2]}, {p[6], p[3], p[4], p[5]});
  require(valid_pose(pose), "Set the measured pose and unit quaternion for " + name);
  return pose;
}

Object primitive_object(const std::string & id, const std::string & frame,
  uint8_t type, const Vector & dimensions, const Pose & pose)
{
  Object object;
  object.id = id;
  object.header.frame_id = frame;
  object.operation = Object::ADD;
  object.pose.orientation.w = 1.0;
  Primitive primitive;
  primitive.type = type;
  primitive.dimensions = dimensions;
  object.primitives.push_back(primitive);
  object.primitive_poses.push_back(pose);
  return object;
}
Eigen::Isometry3d primitive_transform(const planning_scene::PlanningScene & scene, const Object & object)
{
  require(scene.knowsFrameTransform(object.header.frame_id), "Unknown collision frame.");
  Eigen::Isometry3d transform = scene.getFrameTransform(object.header.frame_id);
  for (const auto & pose : {object.pose, object.primitive_poses.front()}) {
    require(valid_pose(pose), "Invalid collision geometry pose.");
    transform.translate(position(pose));
    transform.rotate(rotation(pose));
  }
  return transform;
}

void verify_object(const planning_scene::PlanningScene & scene, const Object & expected, bool attached)
{
  Object actual;
  if (attached) {
    moveit_msgs::msg::AttachedCollisionObject body;
    require(scene.getAttachedCollisionObjectMsg(body, expected.id) &&
      body.link_name == expected.header.frame_id, "Missing attachment: " + expected.id);
    require(std::all_of(body.touch_links.begin(), body.touch_links.end(),
        [&](const auto & link) {return link == expected.header.frame_id;}),
      "Unexpected touch links: " + expected.id);
    actual = std::move(body.object);
  } else {
    require(scene.getCollisionObjectMsg(actual, expected.id), "Missing obstacle: " + expected.id);
  }
  require(actual.primitives == expected.primitives && actual.primitive_poses.size() == 1 &&
    actual.meshes.empty() && actual.planes.empty(), "Changed collision shape: " + expected.id);
  // MoveIt can serialize the same shape relative to a different object or header frame.
  require(primitive_transform(scene, expected).matrix().isApprox(
      primitive_transform(scene, actual).matrix(), 1e-6), "Changed collision pose: " + expected.id);
}
}  // namespace

DiceOperations::DiceOperations(rclcpp::Node & node, RobotMotion & motion, bool calibration_mode)
: motion_(motion), logger_(node.get_logger())
{
  const auto center = read_numbers(node, "cup_center_m", 3);
  cup_center_ = Eigen::Vector3d(center[0], center[1], center[2]);
  const double cup_radius = read_positive(node, "cup_radius_m", 0.0425, 0.15);
  cup_height_ = read_positive(node, "cup_height_m", 0.11, 0.4);
  cup_ = primitive_object(cup_id, motion_.base_frame(), Primitive::CYLINDER,
    {cup_height_, cup_radius}, make_pose(cup_center_));

  if (calibration_mode) {
    calibration_ = read_numbers(node, "calibration_joints", 6);
  } else {
    configure_game(node);
  }
  const std::string box_prefix = calibration_mode ? "chessboard_box" : "tool_box";
  const auto tool_size = read_numbers(node, box_prefix + "_size_m", 3);
  const auto tool_center = read_numbers(node, box_prefix + "_center_m", 3);
  require(*std::min_element(tool_size.begin(), tool_size.end()) > 0,
    "Configure measured tool collision dimensions.");
  tool_ = primitive_object(calibration_mode ? board_tool_id : tool_id, motion_.tool_link(),
    Primitive::BOX, tool_size, make_pose({tool_center[0], tool_center[1], tool_center[2]}));

  for (const std::string name : {"table", "wall", "board_front", "board_back",
    "board_left", "board_right", "camera"})
  {
    const auto box = read_numbers(node, name + "_box", 6);
    require(*std::min_element(box.begin() + 3, box.end()) > 0, "Invalid " + name + " dimensions.");
    world_.push_back(primitive_object("dice_robot_" + name, motion_.base_frame(), Primitive::BOX,
      {box[3], box[4], box[5]}, make_pose({box[0], box[1], box[2]})));
  }
  const auto holder = read_numbers(node, "camera_holder", 5);
  require(holder[3] > 0 && holder[4] > 0, "Invalid camera holder dimensions.");
  world_.push_back(primitive_object("dice_robot_camera_holder", motion_.base_frame(), Primitive::CYLINDER,
    {holder[3], holder[4]}, make_pose({holder[0], holder[1], holder[2]})));
  world_.push_back(cup_);
}

void DiceOperations::configure_game(rclcpp::Node & node)
{
  observe_ = read_numbers(node, "observe_joints", 6);
  watch_cup_ = read_numbers(node, "watch_cup_joints", 6);
  bounds_min_ = read_numbers(node, "board_min_xy", 2);
  bounds_max_ = read_numbers(node, "board_max_xy", 2);
  die_size_ = read_positive(node, "die_size", 0.022, 0.1);
  top_z_ = read_parameter(node, "board_surface_z", 0.0) + die_size_;
  top_tolerance_ = read_positive(node, "top_tolerance", 0.005, die_size_ / 2);
  require(std::isfinite(top_z_) && top_tolerance_ < die_size_ / 2 &&
    bounds_min_[0] < bounds_max_[0] && bounds_min_[1] < bounds_max_[1],
    "Invalid board geometry.");
  approach_ = read_positive(node, "approach_distance_m", 0.08, 0.3);
  suction_settle_ = read_positive(node, "suction_settle_s", 3.0, 10.0);
  suction_pin_ = read_parameter<int>(node, "suction_pin", 0);
  require(suction_pin_ >= 0 && suction_pin_ <= 7, "Choose a standard UR digital output (0–7).");

  const auto tcp = read_numbers(node, "tcp_offset_m", 3);
  tcp_ = Eigen::Vector3d(tcp[0], tcp[1], tcp[2]);
  const auto q = read_numbers(node, "pick_quaternion", 4);
  pick_rotation_ = Eigen::Quaterniond(q[3], q[0], q[1], q[2]);
  require(tcp_.norm() > 0 && tcp_.norm() < 0.4 &&
    std::abs(pick_rotation_.norm() - 1.0) < 1e-4, "Measure the tool offset and pick orientation.");

  cup_contact_ = read_pose(node, "cup_contact");
  pour_tip_ = read_pose(node, "pour_tip");
  cup_lift_ = read_positive(node, "cup_lift_m", 0.08, 0.3);
  cup_transfer_z_ = read_positive(node, "cup_transfer_tip_z_m", 0.0, 1.0);
  require(cup_transfer_z_ > position(cup_contact_).z() + cup_lift_ &&
    cup_transfer_z_ > position(pour_tip_).z() + 0.005 &&
    rotation(cup_contact_).angularDistance(rotation(pour_tip_)) < 0.01,
    "Verify the transfer height and use the same upright orientation at pickup and pour.");
  drop_clearance_ = read_positive(node, "drop_clearance_m", 0.04, 0.3);
  pour_rotation_ = read_parameter(node, "pour_rotation_rad", -2.513274);
  require(std::abs(pour_rotation_) >= 2.0 && std::abs(pour_rotation_) <= 3.5,
    "Invalid wrist rotation for pouring.");
  const double cup_radius = cup_.primitives.front().dimensions[Primitive::CYLINDER_RADIUS];
  const auto retreat = read_numbers(node, "cup_side_retreat_m", 2);
  cup_retreat_ = Eigen::Vector3d(retreat[0], retreat[1], 0);
  const Eigen::Vector3d side = position(cup_contact_) - cup_center_;
  require(cup_retreat_.norm() >= 0.02 && cup_retreat_.norm() <= 0.3 &&
    side.dot(cup_retreat_) >= 0.9 * side.head<2>().norm() * cup_retreat_.norm() &&
    std::abs(side.head<2>().norm() - cup_radius) <= 0.01 &&
    std::abs(side.z()) < cup_height_ / 2, "Verify the cup side contact and outward retreat vector.");
  suction_ = node.create_client<ur_msgs::srv::SetIO>(
    read_parameter<std::string>(node, "suction_service", "/io_and_status_controller/set_io"));
}

bool DiceOperations::valid_pick_position(const Pose & pose) const
{
  const auto p = position(pose);
  return p.allFinite() &&
    p.x() >= bounds_min_[0] && p.x() <= bounds_max_[0] &&
    p.y() >= bounds_min_[1] && p.y() <= bounds_max_[1] &&
    std::abs(p.z() - top_z_) <= top_tolerance_;
}

void DiceOperations::observe(const ExecutionContext & context)
{
  motion_.move_joints(observe_, "Clear the camera view", context);
}

void DiceOperations::calibration_ready(const ExecutionContext & context)
{
  motion_.move_joints(calibration_, "Move to historical calibration approach", context);
}

void DiceOperations::calibration_pose(const Pose & pose, const ExecutionContext & context)
{
  motion_.move_pose(pose, "Move to requested calibration pose", context);
}

void DiceOperations::prepare_scene(const ExecutionContext & context)
{
  if (!scene_ready_) {
    using Components = moveit_msgs::msg::PlanningSceneComponents;
    const auto initial = motion_.read_scene(Components::ROBOT_STATE_ATTACHED_OBJECTS);
    for (const auto & attached : initial.robot_state.attached_collision_objects) {
      require(attached.link_name != motion_.tool_link() && attached.object.id != tool_id &&
        attached.object.id != board_tool_id && attached.object.id != cup_id &&
        attached.object.id != die_id, "Clear previous attachments before setting up the tool.");
    }
    context.check_active();
    moveit_msgs::msg::PlanningScene diff;
    diff.world.collision_objects = world_;
    motion_.apply_scene(diff);
    apply_attachment(tool_, true);
    scene_ready_ = true;
  }
  verify_scene(*motion_.reconstruct_scene(motion_.read_scene(0)));
}

void DiceOperations::verify_scene(const planning_scene::PlanningScene & scene) const
{
  for (const auto & obstacle : world_) {
    if (!held_payload_ || obstacle.id != held_payload_->id) {
      verify_object(scene, obstacle, false);
    }
  }
  verify_object(scene, tool_, true);
  if (held_payload_) {
    verify_object(scene, *held_payload_, true);
  }
  std::vector<const moveit::core::AttachedBody *> bodies;
  scene.getCurrentState().getAttachedBodies(bodies);
  for (const auto * body : bodies) {
    if (body->getName() != tool_.id && (!held_payload_ || body->getName() != held_payload_->id)) {
      require(body->getAttachedLink()->getName() != motion_.tool_link() &&
        body->getName() != cup_id && body->getName() != die_id &&
        body->getName() != tool_id && body->getName() != board_tool_id,
        "Unexpected attached body: " + body->getName());
    }
  }
  collision_detection::AllowedCollision::Type rule = collision_detection::AllowedCollision::NEVER;
  scene.getAllowedCollisionMatrix().getAllowedCollision(tool_.id, cup_id, rule);
  require(rule == (cup_contact_allowed_ ? collision_detection::AllowedCollision::ALWAYS :
    collision_detection::AllowedCollision::NEVER), "Unexpected tool/cup contact rule.");
}

void DiceOperations::apply_attachment(Object object, bool attach)
{
  moveit_msgs::msg::PlanningScene diff;
  diff.is_diff = true;
  diff.robot_state.is_diff = true;
  moveit_msgs::msg::AttachedCollisionObject payload;
  payload.link_name = motion_.tool_link();
  payload.touch_links = {motion_.tool_link()};
  payload.object = std::move(object);
  payload.object.operation = attach ? Object::ADD : Object::REMOVE;
  if (!attach) {
    auto world_object = payload.object.id == cup_id ? cup_ : payload.object;
    world_object.header.frame_id = motion_.base_frame();
    world_object.operation = payload.object.id == cup_id ? Object::ADD : Object::REMOVE;
    diff.world.collision_objects.push_back(world_object);
  }
  diff.robot_state.attached_collision_objects.push_back(payload);
  motion_.apply_scene(diff);
  // MoveIt removes a same-ID world object when attaching. Verify that the
  // expected link attachment is present (or gone) before further movement.
  const auto state = motion_.read_scene(
    moveit_msgs::msg::PlanningSceneComponents::ROBOT_STATE_ATTACHED_OBJECTS);
  const auto & attached = state.robot_state.attached_collision_objects;
  const auto found = std::find_if(attached.begin(), attached.end(), [&](const auto & candidate) {
      return candidate.object.id == payload.object.id;
    });
  require(attach ? found != attached.end() && found->link_name == motion_.tool_link() : found == attached.end(),
    "Unexpected attachment state for " + payload.object.id);
  if (payload.object.id != tool_.id) {
    if (attach) {
      held_payload_ = payload.object;
    } else {
      held_payload_.reset();
    }
  }
}

void DiceOperations::allow_cup_contact(bool allow)
{
  using Components = moveit_msgs::msg::PlanningSceneComponents;
  const auto scene = motion_.read_scene(Components::ALLOWED_COLLISION_MATRIX);
  collision_detection::AllowedCollisionMatrix matrix(scene.allowed_collision_matrix);
  // Only the tool may touch the seated cup during the side approach and retreat.
  collision_detection::AllowedCollision::Type previous = collision_detection::AllowedCollision::NEVER;
  matrix.getAllowedCollision(tool_id, cup_id, previous);
  if (allow) {
    require(previous == collision_detection::AllowedCollision::NEVER,
      "Cannot grant contact: the tool/cup pair must initially be collision-checked.");
    // An ApplyPlanningScene timeout may occur after MoveIt has applied the diff.
    cup_contact_allowed_ = true;
  }
  if (!allow && previous == collision_detection::AllowedCollision::NEVER) {
    cup_contact_allowed_ = false;
    return;
  }
  matrix.setEntry(tool_id, cup_id, allow);
  moveit_msgs::msg::PlanningScene diff;
  diff.is_diff = true;
  matrix.getMessage(diff.allowed_collision_matrix);
  motion_.apply_scene(diff);
  cup_contact_allowed_ = allow;
  verify_scene(*motion_.reconstruct_scene(motion_.read_scene(0)));
}

Pose DiceOperations::wrist_pose(const Pose & tip) const
{
  const auto q = rotation(tip).normalized();
  return make_pose(position(tip) - q * tcp_, q);
}

void DiceOperations::set_suction(bool on, const ExecutionContext & context)
{
  context.feedback(on ? "Enabling suction" : "Releasing suction");
  require(suction_->wait_for_service(2s), "UR digital output service is unavailable.");
  context.check_active();
  auto request = std::make_shared<ur_msgs::srv::SetIO::Request>();
  request->fun = ur_msgs::srv::SetIO::Request::FUN_SET_DIGITAL_OUT;
  request->pin = suction_pin_;
  request->state = on ? 1.0f : 0.0f;
  auto future = suction_->async_send_request(request);
  if (future.wait_for(2s) != std::future_status::ready) {
    suction_->remove_pending_request(future);
    throw std::runtime_error("UR digital output acknowledgement timed out.");
  }
  require(future.get()->success, "UR controller did not acknowledge the suction output.");
  const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(suction_settle_);
  while (std::chrono::steady_clock::now() < end) {
    context.check_active();
    std::this_thread::sleep_for(50ms);
  }
}

Object DiceOperations::in_tool_frame(Object object, const Pose & wrist) const
{
  const auto inverse = rotation(wrist).conjugate();
  const auto world = object.primitive_poses.front();
  object.header.frame_id = motion_.tool_link();
  object.primitive_poses.front() = make_pose(
    inverse * (position(world) - position(wrist)), inverse * rotation(world));
  return object;
}

void DiceOperations::pick_die(const Pose & detected, const ExecutionContext & context)
{
  const Eigen::Vector3d top = position(detected);
  const auto contact = wrist_pose(make_pose(top, pick_rotation_));
  const auto approach = wrist_pose(make_pose(top + approach_ * Eigen::Vector3d::UnitZ(), pick_rotation_));
  motion_.move_pose(approach, "Approach die from above", context);
  motion_.cartesian({contact}, "Descend to the die top", context);
  set_suction(true, context);
  // Model the die on the known board when attaching it. The contact remains
  // the measured top center, with only the configured tool offset applied.
  const auto die = primitive_object(die_id, motion_.base_frame(), Primitive::CYLINDER,
    {die_size_, die_size_ / std::sqrt(2.0)},
    make_pose({top.x(), top.y(), top_z_ - die_size_ / 2}));
  apply_attachment(in_tool_frame(die, contact), true);
  motion_.cartesian({approach}, "Lift die vertically", context);
  const auto drop = wrist_pose(make_pose({cup_center_.x(), cup_center_.y(),
    cup_center_.z() + cup_height_ / 2 + die_size_ + drop_clearance_}, pick_rotation_));
  motion_.move_pose(drop, "Transport die above cup", context);
  set_suction(false, context);
  apply_attachment(die, false);
  observe(context);
}

void DiceOperations::roll(const ExecutionContext & context)
{
  const auto q = rotation(cup_contact_);
  const Eigen::Vector3d point = position(cup_contact_);
  const auto side = wrist_pose(make_pose(point + cup_retreat_, q));
  const auto contact = wrist_pose(cup_contact_);
  const auto lifted = wrist_pose(make_pose(point + cup_lift_ * Eigen::Vector3d::UnitZ(), q));
  motion_.move_joints(watch_cup_, "Move to cup observation pose", context);
  motion_.move_pose(side, "Approach cup from the side", context);
  try {
    allow_cup_contact(true);
    motion_.cartesian({contact}, "Move to the cup side", context);
    set_suction(true, context);
    apply_attachment(in_tool_frame(cup_, contact), true);
    auto over_holder = position(cup_contact_);
    auto over_board = position(pour_tip_);
    over_holder.z() = over_board.z() = cup_transfer_z_;
    const auto near_cup = wrist_pose(make_pose(over_holder, q));
    const auto near_board = wrist_pose(make_pose(over_board, q));
    const auto pour = wrist_pose(pour_tip_);
    motion_.cartesian({near_cup, near_board, pour}, "Lift and transport cup upright", context);
    const auto upright = motion_.current_joints(context);
    auto inverted = upright;
    inverted.back() += pour_rotation_;
    motion_.move_joints(inverted, "Rotate the wrist to pour the dice", context, true);
    // Briefly keep the cup tipped so the dice can fall freely.
    for (int i = 0; i < 10; ++i) {
      context.check_active();
      std::this_thread::sleep_for(50ms);
    }
    motion_.move_joints(upright, "Rotate the cup back upright", context, true);
    motion_.cartesian({near_board, near_cup, lifted, contact}, "Return the cup upright to its holder", context);
    set_suction(false, context);
    apply_attachment(cup_, false);
    motion_.cartesian({side}, "Withdraw from the cup", context);
  } catch (...) {
    if (cup_contact_allowed_ && rclcpp::ok()) {
      try {
        allow_cup_contact(false);
      } catch (const std::exception & error) {
        RCLCPP_ERROR(logger_, "Restoring the cup collision rule failed: %s", error.what());
      }
    }
    throw;
  }
  allow_cup_contact(false);
  observe(context);
}

}  // namespace arm_control_server
