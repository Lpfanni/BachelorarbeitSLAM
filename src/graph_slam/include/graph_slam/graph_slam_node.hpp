#ifndef GRAPH_SLAM__GRAPH_SLAM_NODE_HPP_
#define GRAPH_SLAM__GRAPH_SLAM_NODE_HPP_

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "graph_slam/cone_tracker.hpp"
#include "graph_slam/landmark_manager.hpp"
#include "graph_slam/pose_graph.hpp"
#include "graph_slam/state_publisher.hpp"

namespace graph_slam
{

/// ROS 2 node wiring the SLAM core (PoseGraph + LandmarkManager) to topics
/// and timers. All graph and association logic lives in the ROS-free core
/// classes; this node only converts messages and delegates.
class GraphSlamNode : public rclcpp::Node
{
public:
  GraphSlamNode();
  ~GraphSlamNode();

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void cone_callback(const visualization_msgs::msg::MarkerArray::SharedPtr msg);
  void process_measurement();

  // SLAM core
  std::unique_ptr<PoseGraph> graph_;
  std::unique_ptr<LandmarkManager> landmarks_;
  std::unique_ptr<StatePublisher> publisher_;
  // Tracking stage: smoothed cone measurements in the robot frame before
  // they enter association/graph (raw detections scatter 0.2-0.4 m/frame)
  std::unique_ptr<ConeTracker> tracker_;

  // Subscribers
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr cone_sub_;

  // Timer for main loop
  rclcpp::TimerBase::SharedPtr timer_;

  // Debug heartbeat (temporaer, zur Crash-Diagnose)
  rclcpp::TimerBase::SharedPtr debug_tick_timer_;

  // Latest raw odometry state (map frame of the odom source)
  Eigen::Vector3d last_raw_pose_{0.0, 0.0, 0.0};  // x, y, yaw
  rclcpp::Time last_odom_stamp_;
  bool have_last_odom_stamp_ = false;

  int pending_poses_since_opt_ = 0;
  bool loop_closure_pending_ = false;

  // Ego-motion reference for the tracker (previous cone callback)
  Eigen::Vector3d prev_cone_raw_pose_{0.0, 0.0, 0.0};
  double prev_cone_stamp_s_ = 0.0;
  bool have_prev_cone_ = false;

  // Periodischer Graph-Dump zur Offline-Analyse (g2o-Textformat +
  // Landmarken-CSV; 0 = aus)
  double dump_interval_s_ = 0.0;
  std::string dump_path_ = "/tmp/graph_dump";
  double last_dump_s_ = 0.0;

  bool initialized_ = false;
  bool received_odom_ = false;

  // Parameters
  int publish_rate_;
  int optimize_every_n_;
  int debug_timing_first_n_ = 0;  // [timing]-Log fuer die ersten N Posen (0 = aus)
};

}  // namespace graph_slam

#endif  // GRAPH_SLAM__GRAPH_SLAM_NODE_HPP_
