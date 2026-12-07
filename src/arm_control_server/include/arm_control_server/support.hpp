#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include "geometry_msgs/msg/pose.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"

namespace arm_control_server
{

using Pose = geometry_msgs::msg::Pose;
using Vector = std::vector<double>;

inline void require(bool condition, const std::string & message)
{
  if (!condition) {
    throw std::runtime_error(message);
  }
}

inline Eigen::Vector3d position(const Pose & p)
{
  return {p.position.x, p.position.y, p.position.z};
}

inline Eigen::Quaterniond rotation(const Pose & p)
{
  return {p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z};
}

inline Pose make_pose(const Eigen::Vector3d & p, const Eigen::Quaterniond & q = Eigen::Quaterniond::Identity())
{
  Pose pose;
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

inline bool valid_pose(const Pose & pose)
{
  return position(pose).allFinite() && std::abs(rotation(pose).norm() - 1.0) < 1e-4;
}

template<typename T>
T read_parameter(rclcpp::Node & node, const std::string & name, const T & initial)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return node.declare_parameter<T>(name, initial, descriptor);
}

inline Vector read_numbers(rclcpp::Node & node, const std::string & name, std::size_t size)
{
  auto values = read_parameter(node, name, Vector(size, 0.0));
  require(values.size() == size &&
    std::all_of(values.begin(), values.end(), [](double x) {return std::isfinite(x);}),
    "Invalid vector parameter " + name);
  return values;
}

inline double read_positive(rclcpp::Node & node, const std::string & name, double value,
  double maximum)
{
  const auto result = read_parameter(node, name, value);
  require(result > 0 && result <= maximum, "Invalid parameter " + name);
  return result;
}

}  // namespace arm_control_server
