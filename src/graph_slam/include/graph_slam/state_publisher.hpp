#ifndef GRAPH_SLAM__STATE_PUBLISHER_HPP_
#define GRAPH_SLAM__STATE_PUBLISHER_HPP_

#include <memory>
#include <string>

#include <Eigen/Dense>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "graph_slam/landmark_manager.hpp"
#include "graph_slam/pose_graph.hpp"

namespace graph_slam
{

/// Publishes the current SLAM state (optimized pose, path, TF, RViz
/// markers) on behalf of GraphSlamNode.
///
/// TF follows REP-105: this broadcaster sends the correction transform
/// map -> odom (SLAM estimate composed with the inverse of the raw
/// odometry pose) plus the pass-through transform odom -> base_link.
class StatePublisher
{
public:
  struct Params
  {
	std::string map_frame = "map";
	std::string odom_frame = "odom";
	std::string base_frame = "base_link";
  };

  StatePublisher(rclcpp::Node & node, const Params & params);

  void publishAll(
	const PoseGraph & graph,
	const LandmarkManager & landmarks,
	const Eigen::Vector3d & raw_odom_pose);  // x, y, yaw of latest raw odom

private:
  void publishPose(const Eigen::Vector3d & pose);
  void publishPath(const PoseGraph & graph);
  void publishTf(
	const Eigen::Vector3d & slam_pose, const Eigen::Vector3d & raw_odom_pose);
  void publishMarkers(const PoseGraph & graph, const Eigen::Vector3d & pose);
  void publishLandmarks(const LandmarkManager & landmarks);

  rclcpp::Node & node_;
  Params params_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr landmark_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  nav_msgs::msg::Path path_;
};

}  // namespace graph_slam

#endif  // GRAPH_SLAM__STATE_PUBLISHER_HPP_
