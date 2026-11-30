#include "graph_slam/state_publisher.hpp"

#include <utility>

#include "geometry_msgs/msg/transform_stamped.hpp"

#include "graph_slam/se2_utils.hpp"

namespace graph_slam
{

StatePublisher::StatePublisher(rclcpp::Node & node, const Params & params)
: node_(node), params_(params)
{
  pose_pub_ = node_.create_publisher<geometry_msgs::msg::PoseStamped>("pose", 10);
  path_pub_ = node_.create_publisher<nav_msgs::msg::Path>("path", 10);
  marker_pub_ =
	node_.create_publisher<visualization_msgs::msg::MarkerArray>(
	"visualization/markers", 10);
  landmark_pub_ =
	node_.create_publisher<visualization_msgs::msg::MarkerArray>(
	"visualization/cones", 10);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);

  path_.header.frame_id = params_.map_frame;
}

void StatePublisher::publishAll(
  const PoseGraph & graph,
  const LandmarkManager & landmarks,
  const Eigen::Vector3d & raw_odom_pose)
{
  if (graph.empty()) {
	return;
  }

  const Eigen::Vector3d slam_pose = graph.latestPoseEstimate();

  publishPose(slam_pose);
  publishPath(graph);
  publishTf(slam_pose, raw_odom_pose);
  publishMarkers(graph, slam_pose);
  publishLandmarks(landmarks);
}

void StatePublisher::publishPose(const Eigen::Vector3d & pose)
{
  auto pose_msg = std::make_unique<geometry_msgs::msg::PoseStamped>();
  pose_msg->header.stamp = node_.now();
  pose_msg->header.frame_id = params_.map_frame;

  pose_msg->pose.position.x = pose.x();
  pose_msg->pose.position.y = pose.y();
  pose_msg->pose.position.z = 0.0;

  const Eigen::Quaterniond q = quaternion_from_yaw(pose.z());
  pose_msg->pose.orientation.x = q.x();
  pose_msg->pose.orientation.y = q.y();
  pose_msg->pose.orientation.z = q.z();
  pose_msg->pose.orientation.w = q.w();

  pose_pub_->publish(std::move(pose_msg));
}

void StatePublisher::publishPath(const PoseGraph & graph)
{
  // Rebuild the path from the current (optimized) graph poses
  path_.poses.clear();
  path_.header.stamp = node_.now();

  for (int vid : graph.poseVertexIds()) {
	const Eigen::Vector3d est = graph.poseEstimate(vid);

	geometry_msgs::msg::PoseStamped pose_stamped;
	pose_stamped.header.stamp = path_.header.stamp;
	pose_stamped.header.frame_id = params_.map_frame;
	pose_stamped.pose.position.x = est.x();
	pose_stamped.pose.position.y = est.y();
	pose_stamped.pose.position.z = 0.0;
	const Eigen::Quaterniond q = quaternion_from_yaw(est.z());
	pose_stamped.pose.orientation.x = q.x();
	pose_stamped.pose.orientation.y = q.y();
	pose_stamped.pose.orientation.z = q.z();
	pose_stamped.pose.orientation.w = q.w();

	path_.poses.push_back(pose_stamped);
  }

  path_pub_->publish(path_);
}

void StatePublisher::publishTf(
  const Eigen::Vector3d & slam_pose, const Eigen::Vector3d & raw_odom_pose)
{
  const rclcpp::Time now = node_.now();

  // REP-105: the SLAM node publishes the correction map -> odom.
  // correction = slam_pose * raw_odom_pose^-1
  const Eigen::Vector3d correction = se2_compose(slam_pose, se2_inverse(raw_odom_pose));

  geometry_msgs::msg::TransformStamped map_to_odom;
  map_to_odom.header.stamp = now;
  map_to_odom.header.frame_id = params_.map_frame;
  map_to_odom.child_frame_id = params_.odom_frame;
  map_to_odom.transform.translation.x = correction.x();
  map_to_odom.transform.translation.y = correction.y();
  map_to_odom.transform.translation.z = 0.0;
  const Eigen::Quaterniond q_corr = quaternion_from_yaw(correction.z());
  map_to_odom.transform.rotation.x = q_corr.x();
  map_to_odom.transform.rotation.y = q_corr.y();
  map_to_odom.transform.rotation.z = q_corr.z();
  map_to_odom.transform.rotation.w = q_corr.w();
  tf_broadcaster_->sendTransform(map_to_odom);

  // Pass-through odom -> base_link from the raw odometry
  geometry_msgs::msg::TransformStamped odom_to_base;
  odom_to_base.header.stamp = now;
  odom_to_base.header.frame_id = params_.odom_frame;
  odom_to_base.child_frame_id = params_.base_frame;
  odom_to_base.transform.translation.x = raw_odom_pose.x();
  odom_to_base.transform.translation.y = raw_odom_pose.y();
  odom_to_base.transform.translation.z = 0.0;
  const Eigen::Quaterniond q_raw = quaternion_from_yaw(raw_odom_pose.z());
  odom_to_base.transform.rotation.x = q_raw.x();
  odom_to_base.transform.rotation.y = q_raw.y();
  odom_to_base.transform.rotation.z = q_raw.z();
  odom_to_base.transform.rotation.w = q_raw.w();
  tf_broadcaster_->sendTransform(odom_to_base);
}

void StatePublisher::publishMarkers(const PoseGraph & graph, const Eigen::Vector3d & pose)
{
  auto marker_array = std::make_unique<visualization_msgs::msg::MarkerArray>();

  // 1. Optimized trajectory as a green line strip (sourced from the graph,
  //    consistent with the published path)
  visualization_msgs::msg::Marker line;
  line.header.frame_id = params_.map_frame;
  line.header.stamp = node_.now();
  line.ns = "path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.1;  // width
  line.color.g = 1.0;  // green
  line.color.a = 1.0;

  for (int vid : graph.poseVertexIds()) {
	const Eigen::Vector3d est = graph.poseEstimate(vid);
	geometry_msgs::msg::Point point;
	point.x = est.x();
	point.y = est.y();
	point.z = 0.0;
	line.points.push_back(point);
  }
  marker_array->markers.push_back(line);

  // 2. Current pose as a red sphere
  visualization_msgs::msg::Marker sphere;
  sphere.header.frame_id = params_.map_frame;
  sphere.header.stamp = node_.now();
  sphere.ns = "pose";
  sphere.id = 1;
  sphere.type = visualization_msgs::msg::Marker::SPHERE;
  sphere.action = visualization_msgs::msg::Marker::ADD;
  sphere.pose.position.x = pose.x();
  sphere.pose.position.y = pose.y();
  sphere.pose.position.z = 0.0;
  const Eigen::Quaterniond q = quaternion_from_yaw(pose.z());
  sphere.pose.orientation.x = q.x();
  sphere.pose.orientation.y = q.y();
  sphere.pose.orientation.z = q.z();
  sphere.pose.orientation.w = q.w();
  sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.3;
  sphere.color.r = 1.0;  // red
  sphere.color.a = 1.0;
  marker_array->markers.push_back(sphere);

  marker_pub_->publish(std::move(marker_array));
}

void StatePublisher::publishLandmarks(const LandmarkManager & landmarks)
{
  auto array = std::make_unique<visualization_msgs::msg::MarkerArray>();

  int id = 0;
  for (const auto & lm : landmarks.landmarks()) {
	visualization_msgs::msg::Marker m;
	m.header.frame_id = params_.map_frame;
	m.header.stamp = node_.now();
	m.ns = "slam_cones/" + lm.cls;
	m.id = id++;
	m.type = visualization_msgs::msg::Marker::CYLINDER;
	m.action = visualization_msgs::msg::Marker::ADD;
	m.pose.position.x = lm.position.x();
	m.pose.position.y = lm.position.y();
	m.pose.position.z = 0.15;
	m.pose.orientation.w = 1.0;
	m.scale.x = 0.22;
	m.scale.y = 0.22;
	m.scale.z = 0.45;
	// SLAM estimates: red-ish, semi-transparent so GT overlap is visible
	m.color.r = 1.0;
	m.color.g = 0.1;
	m.color.b = 0.6;
	m.color.a = 0.7;
	array->markers.push_back(m);
  }

  landmark_pub_->publish(std::move(array));
}

}  // namespace graph_slam
