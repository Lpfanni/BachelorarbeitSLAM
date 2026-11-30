#include "graph_slam/graph_slam_node.hpp"

#include <chrono>
#include <fstream>
#include <memory>
#include <string>

#include "graph_slam/se2_utils.hpp"

namespace graph_slam
{

namespace
{

PoseGraph::RobustKernel robust_kernel_from_string(const std::string & name)
{
  if (name == "none") {
	return PoseGraph::RobustKernel::NONE;
  }
  if (name == "dcs") {
	return PoseGraph::RobustKernel::DCS;  // defekt in dieser g2o-Version
  }
  return PoseGraph::RobustKernel::HUBER;  // default
}

}  // namespace

GraphSlamNode::GraphSlamNode()
: Node("graph_slam")
{
  // Temporaere Konstruktions-Meilensteine (DEBUG), um SIGSEGV vor der
  // ersten INFO-Zeile einzugrenzen. Nach der Diagnose entfernen.
  RCLCPP_DEBUG(get_logger(), "ctor: declaring parameters");
  // --- Parameters -----------------------------------------------------------
  const std::string map_frame = declare_parameter<std::string>("map_frame", "map");
  const std::string odom_frame = declare_parameter<std::string>("odom_frame", "odom");
  const std::string base_frame = declare_parameter<std::string>("base_frame", "base_link");

  publish_rate_ = declare_parameter<int>("publish_rate", 10);
  optimize_every_n_ = declare_parameter<int>("optimize_every_n", 10);
  debug_timing_first_n_ = declare_parameter<int>("debug_timing_first_n", 0);
  dump_interval_s_ = declare_parameter<double>("dump_graph_interval_s", 0.0);
  dump_path_ = declare_parameter<std::string>("dump_graph_path", "/tmp/graph_dump");


  const std::string cone_topic =
	declare_parameter<std::string>("cone_topic", "/slam/input/cones");

  // Distanzabhaengiges Messrauschen, geteilt zwischen Graph (Kanten-
  // Information) und Association (Mahalanobis-Gate)
  MeasurementNoiseParams meas_noise;
  meas_noise.sigma_longitudinal_base_m =
	declare_parameter<double>("meas_sigma_longitudinal_base_m", 0.15);
  meas_noise.sigma_longitudinal_per_m =
	declare_parameter<double>("meas_sigma_longitudinal_per_m", 0.025);
  meas_noise.sigma_lateral_base_m =
	declare_parameter<double>("meas_sigma_lateral_base_m", 0.10);
  meas_noise.sigma_lateral_per_m =
	declare_parameter<double>("meas_sigma_lateral_per_m", 0.015);

  PoseGraph::Params graph_params;
  graph_params.odom_info_pos = declare_parameter<double>("odom_info_pos", 500.0);
  graph_params.odom_info_yaw = declare_parameter<double>("odom_info_yaw", 500.0);
  graph_params.yaw_rate_info = declare_parameter<double>("yaw_rate_info", 100.0);
  graph_params.measurement_noise = meas_noise;
  graph_params.optimization_iterations =
	declare_parameter<int>("optimization_iterations", 20);
  const std::string robust_kernel =
	declare_parameter<std::string>("robust_kernel", "huber");
  graph_params.landmark_kernel = robust_kernel_from_string(robust_kernel);
  graph_params.robust_delta = declare_parameter<double>("robust_delta", 3.0);
  graph_params.stabilization_updates =
    declare_parameter<int>("stabilization_updates", 5);
  graph_params.stabilization_info_scale =
    declare_parameter<double>("stabilization_info_scale", 0.3);
  // Der Odometrie-Prior friert die Drift ein statt sie durch Loop Closures
  // korrigieren zu lassen (jede Pose an ihre driftende Rohposition gepinnt) -
  // konzeptionell falsch fuer SLAM. Deaktiviert (0); addOdometryPrior wird
  // nicht mehr aufgerufen.
  graph_params.odom_prior_info =
    declare_parameter<double>("odom_prior_info", 0.0);

  ConeTracker::Params tracker_params;
  tracker_params.process_noise =
	declare_parameter<double>("tracker_process_noise", 0.1);
  tracker_params.measurement_noise =
	declare_parameter<double>("tracker_measurement_noise", 0.2);
  tracker_params.association_gate_m =
	declare_parameter<double>("tracker_association_gate_m", 1.2);
  tracker_params.merge_distance_m =
	declare_parameter<double>("tracker_merge_distance_m", 0.4);
  tracker_params.max_missed =
	declare_parameter<int>("tracker_max_missed", 10);
  tracker_params.min_seen =
	declare_parameter<int>("tracker_min_seen", 3);

  LandmarkManager::Params landmark_params;
  landmark_params.association_gate_m =
	declare_parameter<double>("association_gate_m", 1.0);
  landmark_params.mahalanobis_gate =
	declare_parameter<double>("mahalanobis_gate", 5.99);
  landmark_params.measurement_noise = meas_noise;
  landmark_params.min_observations_for_loop =
	declare_parameter<int>("min_observations_for_loop", 5);
  landmark_params.loop_min_gap_s =
	declare_parameter<double>("loop_min_gap_s", 2.0);
  landmark_params.filter_forward_min_m =
	declare_parameter<double>("filter_forward_min_m", 0.5);
  landmark_params.filter_forward_max_m =
	declare_parameter<double>("filter_forward_max_m", 18.0);
  landmark_params.filter_lateral_max_abs_m =
	declare_parameter<double>("filter_lateral_max_abs_m", 8.0);
  landmark_params.min_observations_to_confirm =
	declare_parameter<int>("min_observations_to_confirm", 3);
  landmark_params.pending_confirm_radius_m =
	declare_parameter<double>("pending_confirm_radius_m", 0.75);
  landmark_params.pending_max_age_s =
	declare_parameter<double>("pending_max_age_s", 0.6);
  landmark_params.duplicate_suppression_m =
	declare_parameter<double>("duplicate_suppression_m", 0.4);
  landmark_params.edge_min_translation_m =
	declare_parameter<double>("edge_min_translation_m", 0.3);
  landmark_params.edge_min_rotation_rad =
	declare_parameter<double>("edge_min_rotation_rad", 0.087);
  landmark_params.far_range_m =
	declare_parameter<double>("far_range_m", 14.0);

  StatePublisher::Params publisher_params;
  publisher_params.map_frame = map_frame;
  publisher_params.odom_frame = odom_frame;
  publisher_params.base_frame = base_frame;

  // --- SLAM core ------------------------------------------------------------
  RCLCPP_DEBUG(get_logger(), "ctor: constructing PoseGraph (g2o optimizer setup)");
  graph_ = std::make_unique<PoseGraph>(graph_params);
  RCLCPP_DEBUG(get_logger(), "ctor: PoseGraph OK, constructing LandmarkManager");
  landmarks_ = std::make_unique<LandmarkManager>(landmark_params);
  tracker_ = std::make_unique<ConeTracker>(tracker_params);
  publisher_ = std::make_unique<StatePublisher>(*this, publisher_params);
  RCLCPP_DEBUG(get_logger(), "ctor: StatePublisher OK, wiring ROS interfaces");

  // --- ROS wiring -----------------------------------------------------------
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
	"odom", 10,
	std::bind(&GraphSlamNode::odom_callback, this, std::placeholders::_1));
  cone_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
	cone_topic, 10,
	std::bind(&GraphSlamNode::cone_callback, this, std::placeholders::_1));

  timer_ = create_wall_timer(
	std::chrono::milliseconds(1000 / publish_rate_),
	std::bind(&GraphSlamNode::process_measurement, this));

  // Sekuendlicher Fortschritts-Log: zeigt bei leisem Crash (z. B. in einem
  // g2o-Algorithmus-Thread), bis wohin der Node fehlerfrei gelaufen ist.
  debug_tick_timer_ = create_wall_timer(
	std::chrono::seconds(1),
	[this]() {
	  RCLCPP_DEBUG(
		get_logger(), "tick: poses=%zu edges=%zu initialized=%d",
		graph_->numPoses(), graph_->numEdges(), static_cast<int>(initialized_));
	});

  RCLCPP_INFO(
	get_logger(),
	"Graph SLAM node started (kernel=%s, cone_topic=%s, frames %s->%s->%s)",
	robust_kernel.c_str(), cone_topic.c_str(),
	map_frame.c_str(), odom_frame.c_str(), base_frame.c_str());
}

GraphSlamNode::~GraphSlamNode() = default;

void GraphSlamNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const double x = msg->pose.pose.position.x;
  const double y = msg->pose.pose.position.y;
  const double yaw = yaw_from_quaternion(msg->pose.pose.orientation);
  const double yaw_rate = msg->twist.twist.angular.z;

  const rclcpp::Time stamp(msg->header.stamp);
  double dt = 0.0;
  if (have_last_odom_stamp_) {
	dt = (stamp - last_odom_stamp_).seconds();
  }
  last_odom_stamp_ = stamp;
  have_last_odom_stamp_ = true;

  const double prev_yaw = last_raw_pose_.z();
  last_raw_pose_ = Eigen::Vector3d(x, y, yaw);
  received_odom_ = true;

  if (!initialized_) {
	graph_->addPose(x, y, yaw, 0.0, 0.0);
	initialized_ = true;
	return;
  }

  // Jede Odometrie-Nachricht bekommt eine Pose. (Die fruehere Pose-
  // Drosselung hat den Graphen um 57 % der Pfadlaenge beschnitten und war
  // der eigentliche Derailment-Fehler.)
  graph_->addPose(x, y, yaw, yaw_rate, dt);
  ++pending_poses_since_opt_;

  // Verifikation: Stempel-dt und beide Yaw-Quellen nebeneinander.
  // dtheta_odom und yaw_rate*dt muessen bis auf Diskretisierung und
  // Lenkwinkelaenderung zwischen zwei Frames uebereinstimmen.
  if (static_cast<int>(graph_->numPoses()) <= debug_timing_first_n_) {
	const double dtheta_odom = normalize_angle(yaw - prev_yaw);
	RCLCPP_INFO(get_logger(),
	  "[timing] pose=%zu stamp_dt=%.4f s | dtheta_odom=%+.5f yaw_rate*dt=%+.5f diff=%+.6f rad",
	  graph_->numPoses(), dt, dtheta_odom, yaw_rate * dt,
	  dtheta_odom - yaw_rate * dt);
  }
}

void GraphSlamNode::cone_callback(
  const visualization_msgs::msg::MarkerArray::SharedPtr msg)
{
  if (!initialized_) {
	return;
  }

  // MarkerArray hat keinen eigenen Header; der Stempel kommt vom ersten
  // Marker, leere Frames vom letzten Callback (Tracks muessen altern).
  const double now_s = msg->markers.empty()
	? prev_cone_stamp_s_
	: rclcpp::Time(msg->markers.front().header.stamp).seconds();

  // Tracking-Stufe (Referenz: cone_tracking): Ego-Motion-Kompensation mit
  // der rohen Odometrie, dann 2D-Kalman ueber die Frames. Erst bestaetigte,
  // geglaettete Tracks gehen als Messung in die Assoziation - Rohdetektionen
  // streuen 0.2-0.4 m pro Frame und wuerden das Assoziations-Gate sprengen.
  const Eigen::Vector3d rel = have_prev_cone_
	? se2_relative(prev_cone_raw_pose_, last_raw_pose_)
	: Eigen::Vector3d::Zero();
  const double dt = have_prev_cone_
	? std::max(1e-3, now_s - prev_cone_stamp_s_) : 1.0 / 30.0;
  prev_cone_raw_pose_ = last_raw_pose_;
  prev_cone_stamp_s_ = now_s;
  have_prev_cone_ = true;

  std::vector<ConeTracker::Observation> observations;
  observations.reserve(msg->markers.size());
  for (const auto & marker : msg->markers) {
	observations.push_back(
	  ConeTracker::Observation{marker.pose.position.x, marker.pose.position.y,
		marker.ns});
  }
  tracker_->update(observations, rel, dt);

  const Eigen::Vector3d pose = graph_->latestPoseEstimate();
  // Frame-weite, gegenseitige 1:1-Assoziation des ganzen Track-Satzes
  // (kein per-Messung-Nearest-Neighbor, das bei Drift Attraktoren bildet).
  std::vector<ConeTracker::Observation> tracks;
  for (const auto & t : tracker_->confirmedCurrent()) {
	tracks.push_back(ConeTracker::Observation{t.x, t.y, t.cls});
  }
  loop_closure_pending_ =
	loop_closure_pending_ || landmarks_->processFrame(*graph_, pose, tracks, now_s);
}

void GraphSlamNode::process_measurement()
{
  if (!initialized_ || !received_odom_) {
	return;
  }

  const bool optimize_now =
	pending_poses_since_opt_ >= optimize_every_n_ || loop_closure_pending_;
  if (optimize_now) {
	RCLCPP_WARN(
		get_logger(),
		"optimize start: poses=%zu landmarks=%zu edges=%zu pending=%d loop=%d",
		graph_->numPoses(), landmarks_->size(), graph_->numEdges(),
		pending_poses_since_opt_, static_cast<int>(loop_closure_pending_));

	if (graph_->optimize()) {
		graph_->computeLandmarkMarginals();
		landmarks_->syncFromGraph(*graph_);
	}
	pending_poses_since_opt_ = 0;
	loop_closure_pending_ = false;

	double res_median = 0.0;
	double res_p95 = 0.0;
	graph_->landmarkResidualStats(res_median, res_p95);
	RCLCPP_WARN(
	  get_logger(),
	  "optimize done: poses=%zu landmarks=%zu edges=%zu chi2=%.1f "
	  "lm-residual median=%.3f p95=%.3f m",
	  graph_->numPoses(), landmarks_->size(), graph_->numEdges(),
	  graph_->chi2(), res_median, res_p95);

	// Periodischer Dump des optimierten Graphen zur Offline-Analyse
	if (dump_interval_s_ > 0.0) {
	  const double now_s = this->now().seconds();
	  if (now_s - last_dump_s_ >= dump_interval_s_) {
		last_dump_s_ = now_s;
		graph_->save(dump_path_ + ".g2o");
		std::ofstream lm_file(dump_path_ + "_landmarks.csv");
		lm_file << "vertex_id,x,y,class,count\n";
		for (const auto & lm : landmarks_->landmarks()) {
		  lm_file << lm.vertex_id << ',' << lm.position.x() << ','
			  << lm.position.y() << ',' << lm.cls << ',' << lm.count << '\n';
		}
		RCLCPP_WARN(get_logger(), "graph dumped to %s.g2o", dump_path_.c_str());
	  }
	}
  }

  publisher_->publishAll(*graph_, *landmarks_, last_raw_pose_);
}

}  // namespace graph_slam
