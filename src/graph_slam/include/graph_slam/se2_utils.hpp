#ifndef GRAPH_SLAM__SE2_UTILS_HPP_
#define GRAPH_SLAM__SE2_UTILS_HPP_

#include <cmath>
#include <Eigen/Dense>
#include <geometry_msgs/msg/quaternion.hpp>

namespace graph_slam
{

/// Normalize an angle to [-pi, pi).
inline double normalize_angle(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle < 0.0) {
	angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

/// Extract planar yaw from a quaternion using the full rotation-matrix
/// decomposition (robust against non-planar orientations).
inline double yaw_from_quaternion(double qx, double qy, double qz, double qw)
{
  return std::atan2(
	2.0 * (qw * qz + qx * qy),
	1.0 - 2.0 * (qy * qy + qz * qz));
}

inline double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return yaw_from_quaternion(q.x, q.y, q.z, q.w);
}

inline Eigen::Quaterniond quaternion_from_yaw(double yaw)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
}

/// Relative motion of (to) expressed in the frame of (from), i.e. from^-1 * to.
/// pose = (x, y, theta)
inline Eigen::Vector3d se2_relative(const Eigen::Vector3d & from, const Eigen::Vector3d & to)
{
  const double dx = to.x() - from.x();
  const double dy = to.y() - from.y();
  const double c = std::cos(from.z());
  const double s = std::sin(from.z());
  return Eigen::Vector3d(
	c * dx + s * dy,
	-s * dx + c * dy,
	normalize_angle(to.z() - from.z()));
}

/// Compose two SE2 poses: a * b (b expressed in the frame of a).
inline Eigen::Vector3d se2_compose(const Eigen::Vector3d & a, const Eigen::Vector3d & b)
{
  const double c = std::cos(a.z());
  const double s = std::sin(a.z());
  return Eigen::Vector3d(
	a.x() + c * b.x() - s * b.y(),
	a.y() + s * b.x() + c * b.y(),
	normalize_angle(a.z() + b.z()));
}

/// Inverse of an SE2 pose.
inline Eigen::Vector3d se2_inverse(const Eigen::Vector3d & p)
{
  const double c = std::cos(p.z());
  const double s = std::sin(p.z());
  return Eigen::Vector3d(-c * p.x() - s * p.y(), s * p.x() - c * p.y(), normalize_angle(-p.z()));
}

}  // namespace graph_slam

#endif  // GRAPH_SLAM__SE2_UTILS_HPP_
