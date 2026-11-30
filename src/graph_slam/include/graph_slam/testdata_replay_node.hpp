#ifndef GRAPH_SLAM__TESTDATA_REPLAY_NODE_HPP_
#define GRAPH_SLAM__TESTDATA_REPLAY_NODE_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace graph_slam
{

/// Replays synthetic CSV test data or converts recorded real detections
/// into the SLAM ROS 2 topics at runtime.
///
/// Topics:
///   /odom               nav_msgs/Odometry      noisy odometry (SLAM input)
///   /gt/odom            nav_msgs/Odometry      ground-truth odometry
///   /gt/markers         visualization_msgs/MarkerArray
///                        GT cones (class-colored cylinders, frame "map")
///                        + GT trajectory line
///   /slam/input/cones   visualization_msgs/MarkerArray
///                        noisy cone observations in frame "base_link_gt";
///                        encoding: pose.position = (x_rel, y_rel, 0),
///                        ns = cone class, id = cone_id,
///                        scale.y = u_px, scale.z = v_px
///
/// TF: map -> base_link_gt (ground-truth vehicle pose, synthetic mode only)
class TestdataReplayNode : public rclcpp::Node
{
public:
  TestdataReplayNode();
  ~TestdataReplayNode();

private:
  struct OdomSample
  {
	double t;
	double x, y, z;
	double qx, qy, qz, qw;
	double vx, yaw_rate;
  };

  struct ConeGT
  {
	int id;
	double x, y, z;
	std::string cls;
  };

  struct Observation
  {
	double t;
	int cone_id;
	std::string cls;
	double u, v;
	double distance, bearing;
	double x_rel, y_rel;
  };

  // CSV loading
  std::vector<OdomSample> load_odometry_csv(const std::string & path);
  std::vector<ConeGT> load_cones_csv(const std::string & path);
  std::vector<Observation> load_observations_csv(const std::string & path);
  void load_real_data_csv(const std::string & path);

  // Timer callback: publishes everything scheduled for the current index
  void playback_step();

  void publish_odometry(const OdomSample & sample);
  void publish_gt_odometry(const OdomSample & sample);
  void publish_gt_tf(const OdomSample & sample);
  void publish_gt_markers();
  void publish_observations(double t);

  // Inverse der Linsenverzerrung auf normalisierte Bildkoordinaten
  // (Fixpunkt-Iteration des OpenCV Rational-/Thin-Prism-Modells)
  void undistortPoint(double & x, double & y) const;

  // Color helper for cone classes
  static void set_cone_color(visualization_msgs::msg::Marker & marker,
							 const std::string & cls);

  // Publishers
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr gt_odom_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr gt_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obs_marker_pub_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr timer_;

  // Zeitanker: CSV-Zeit wird auf die ROS-Zeitachse abgebildet, damit
  // header.stamp die echten Aufnahme-Zeitabstaende traegt.
  rclcpp::Time rosTimeFor(double data_time) const;
  rclcpp::Time replay_start_time_;

  // Data
  std::vector<OdomSample> odom_noisy_;
  std::vector<OdomSample> odom_gt_;
  std::vector<ConeGT> cones_gt_;
  std::vector<Observation> observations_;

  // Observation index grouped by timestamp for fast lookup
  std::map<double, std::vector<size_t>> obs_by_time_;

  // Playback state
  size_t current_index_;
  bool finished_;

  // Parameters
  std::string odom_csv_;
  std::string odom_gt_csv_;
  std::string observations_csv_;
  std::string cones_gt_csv_;
  double playback_rate_;
  bool loop_;
  std::string map_frame_;
  std::string gt_base_frame_;
  bool publish_ground_truth_;
  bool real_data_mode_;
  double camera_fx_;
  double camera_fy_;
  double camera_cx_;
  double camera_cy_;
  double real_min_confidence_;
  double real_max_depth_m_;
  double real_wheelbase_m_;
  double real_speed_scale_;
  double real_steering_to_road_ratio_;  // rohe Grade pro Grad Radlenkwinkel (<0)
  double real_steering_zero_deg_;
  double real_steering_min_deg_;
  double real_steering_max_deg_;
  double data_start_time_ = 0.0;

  // Kamera-Extrinsik relativ zu base_link (Fahrzeugmontage).
  // Konvention: yaw > 0 = nach links gedreht, pitch > 0 = nach unten geneigt.
  double camera_offset_x_;
  double camera_offset_y_;
  double camera_height_;
  double camera_yaw_rad_;
  double camera_pitch_rad_;
  double camera_roll_rad_;
  bool depth_is_range_;
  bool camera_undistort_;
  // k1, k2, p1, p2, k3, k4, k5, k6, s1..s4, taux, tauy
  std::vector<double> camera_distortion_;
};

}  // namespace graph_slam

#endif  // GRAPH_SLAM__TESTDATA_REPLAY_NODE_HPP_
