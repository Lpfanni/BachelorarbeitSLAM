#include "graph_slam/testdata_replay_node.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#include <Eigen/Dense>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace graph_slam
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

std::vector<std::string> split_csv_line(const std::string & line)
{
  std::vector<std::string> tokens;
  std::stringstream ss(line);
  std::string token;
  while (std::getline(ss, token, ',')) {
	// CRLF-Dateien: std::getline(..., '\n') laesst '\r' am letzten Token
	if (!token.empty() && token.back() == '\r') {
	  token.pop_back();
	}
	tokens.push_back(token);
  }
  return tokens;
}

}  // namespace

TestdataReplayNode::TestdataReplayNode()
: rclcpp::Node("testdata_replay_node"),
  current_index_(0),
  finished_(false)
{
  // Parameters
  this->declare_parameter("odom_csv", "data/testdata/generated/odometry_noisy.csv");
  this->declare_parameter("odom_gt_csv", "data/testdata/generated/odometry_gt.csv");
  this->declare_parameter("observations_csv",
	"data/testdata/generated/cone_observations_noisy.csv");
  this->declare_parameter("cones_gt_csv", "data/testdata/generated/cones_gt.csv");
  this->declare_parameter("playback_rate", 30.0);
  this->declare_parameter("loop", false);
  this->declare_parameter("map_frame", "map");
  this->declare_parameter("gt_base_frame", "base_link_gt");
  this->declare_parameter("publish_ground_truth", true);
  this->declare_parameter("real_data_mode", false);
  this->declare_parameter("real_data_csv", "");
  // OAK-D RGB camera socket 0, NATIVE 1920x1200 intrinsics (calibration.json).
  // Die Detektions-CSV liegt im nativen Pixelmassstab vor (1280x720-
  // Center-Crop des nativen Bildes), bewiesen ueber die physikalische
  // Kegelhoehe: blue/yellow = 0.226/0.238 m gemessen vs. 0.228 m FS-Spec
  // (mit der skalierten Intrinsik waeren es 0.376/0.397 m - 63% zu gross).
  // Crop-Offset: cx = 939.799 - 320, cy = 598.797 - 240.
  this->declare_parameter("camera_fx", 1136.2860107421875);
  this->declare_parameter("camera_fy", 1135.8873291015625);
  this->declare_parameter("camera_cx", 619.7989501953125);
  this->declare_parameter("camera_cy", 358.797119140625);
  // Kamera-Extrinsik relativ zu base_link (Fahrzeugmontage).
 
  this->declare_parameter("camera_offset_x", 0.0);
  this->declare_parameter("camera_offset_y", 0.0);
  this->declare_parameter("camera_height", 0.9);
  this->declare_parameter("camera_yaw_deg", 0.0);
  this->declare_parameter("camera_pitch_deg", 5.0);
  this->declare_parameter("camera_roll_deg", 0.0);
  // false: depth ist die optische Tiefe Z (depthai-Standard);
  // true: euklidische Distanz entlang des Kamerastrahls.
  this->declare_parameter("depth_is_range", false);
  // Linsenverzerrung der RGB-Kamera (calibration.json, Socket 0).
  // Aufloesungsunabhaengig, da auf normalisierte Bildkoordinaten angewendet
  // (setzt Skalierung statt Crop der 1280x720-Frames voraus).
  // Reihenfolge: k1, k2, p1, p2, k3, k4, k5, k6, s1..s4, taux, tauy.
  this->declare_parameter("camera_undistort", true);
  this->declare_parameter("camera_distortion", std::vector<double>{
    3.2553460597991943, -2.4573545455932617,
    0.00024375430075451732, 0.00030318248900584877,
    2.2984695434570312, 3.2052032947540283,
    -2.402387857437134, 2.33620548248291,
    0.0, 0.0, 0.0, 0.0,
    -0.006059580482542515, 0.0006590645643882453});
  this->declare_parameter("real_min_confidence", 0.5);
  this->declare_parameter("real_max_depth_m", 30.0);
  this->declare_parameter("real_wheelbase_m", 1.55);
  // Skalenkorrektur fuer das Speedometer (Raddrehzahl-Sensor). Der
  // Annaeherungstest auf den Detektionen (Kegel-Tracking mit Ego-Motion
  // aus speed+gyro) zeigte ~2.2 % zu hohe speed_mps-Werte; die
  // Stereo-Tiefe ist dagegen per Kegelhoehe validiert. 1.0 = aus.
  this->declare_parameter("real_speed_scale", 1.0);
  // Radlenkwinkel = (raw - zero) / ratio. Die Kameramessung der Drehrate
  // (Bildrotation statischer Kegel, slope ~2000 px/rad ~ 2.75 x fx) zeigt:
  // Die CSV-Spalte steering_deg verhaelt sich wie Lenkradgrad (Ratio 3.5 aus
  // dv_config steering.yaml), nicht wie Motorgrad (9.625). Das negative
  // Vorzeichen folgt der dokumentierten Konvention (Motornegativ = links),
  // die im Log offenbar auch auf dieser Stufe gilt.
  this->declare_parameter("real_steering_to_road_ratio", -3.5);
  this->declare_parameter("real_steering_zero_deg", 0.0);
  this->declare_parameter("real_steering_min_deg", -31.0);
  this->declare_parameter("real_steering_max_deg", 31.0);
  // Gyro-Verarbeitung (wenn die CSV eine Gyro-Spalte traegt):
  // Standstill-Bias-Schaetzung wie im Referenz-Stack (gagbox_odometry).
  this->declare_parameter("gyro_standstill_mps", 0.1);
  this->declare_parameter("gyro_bias_alpha", 0.02);

  odom_csv_ = this->get_parameter("odom_csv").as_string();
  odom_gt_csv_ = this->get_parameter("odom_gt_csv").as_string();
  observations_csv_ = this->get_parameter("observations_csv").as_string();
  cones_gt_csv_ = this->get_parameter("cones_gt_csv").as_string();
  playback_rate_ = this->get_parameter("playback_rate").as_double();
  loop_ = this->get_parameter("loop").as_bool();
  map_frame_ = this->get_parameter("map_frame").as_string();
  gt_base_frame_ = this->get_parameter("gt_base_frame").as_string();
  publish_ground_truth_ = this->get_parameter("publish_ground_truth").as_bool();
  real_data_mode_ = this->get_parameter("real_data_mode").as_bool();
  camera_fx_ = this->get_parameter("camera_fx").as_double();
  camera_fy_ = this->get_parameter("camera_fy").as_double();
  camera_cx_ = this->get_parameter("camera_cx").as_double();
  camera_cy_ = this->get_parameter("camera_cy").as_double();
  camera_offset_x_ = this->get_parameter("camera_offset_x").as_double();
  camera_offset_y_ = this->get_parameter("camera_offset_y").as_double();
  camera_height_ = this->get_parameter("camera_height").as_double();
  camera_yaw_rad_ = this->get_parameter("camera_yaw_deg").as_double() * kPi / 180.0;
  camera_pitch_rad_ = this->get_parameter("camera_pitch_deg").as_double() * kPi / 180.0;
  camera_roll_rad_ = this->get_parameter("camera_roll_deg").as_double() * kPi / 180.0;
  depth_is_range_ = this->get_parameter("depth_is_range").as_bool();
  camera_undistort_ = this->get_parameter("camera_undistort").as_bool();
  camera_distortion_ = this->get_parameter("camera_distortion").as_double_array();
  real_min_confidence_ = this->get_parameter("real_min_confidence").as_double();
  real_max_depth_m_ = this->get_parameter("real_max_depth_m").as_double();
  real_wheelbase_m_ = this->get_parameter("real_wheelbase_m").as_double();
  real_speed_scale_ = this->get_parameter("real_speed_scale").as_double();
  real_steering_to_road_ratio_ =
    this->get_parameter("real_steering_to_road_ratio").as_double();
  real_steering_zero_deg_ = this->get_parameter("real_steering_zero_deg").as_double();
  real_steering_min_deg_ = this->get_parameter("real_steering_min_deg").as_double();
  real_steering_max_deg_ = this->get_parameter("real_steering_max_deg").as_double();

  RCLCPP_INFO(this->get_logger(), "Loading test data ...");
  RCLCPP_INFO(this->get_logger(), "  odom (noisy):  %s", odom_csv_.c_str());
  RCLCPP_INFO(this->get_logger(), "  odom (GT):     %s", odom_gt_csv_.c_str());
  RCLCPP_INFO(this->get_logger(), "  observations:  %s", observations_csv_.c_str());
  RCLCPP_INFO(this->get_logger(), "  cones (GT):    %s", cones_gt_csv_.c_str());

  if (real_data_mode_) {
	const std::string real_data_csv = this->get_parameter("real_data_csv").as_string();
	if (real_data_csv.empty()) {
	  throw std::runtime_error("real_data_mode requires the real_data_csv parameter");
	}
	publish_ground_truth_ = false;
	load_real_data_csv(real_data_csv);
  } else {
	odom_noisy_ = load_odometry_csv(odom_csv_);
	if (publish_ground_truth_) {
	  odom_gt_ = load_odometry_csv(odom_gt_csv_);
	  cones_gt_ = load_cones_csv(cones_gt_csv_);
	}
	observations_ = load_observations_csv(observations_csv_);
  }

  if (odom_noisy_.empty() || (publish_ground_truth_ && odom_gt_.empty())) {
	throw std::runtime_error("Required odometry CSV is empty");
  }
  if (publish_ground_truth_ && odom_noisy_.size() != odom_gt_.size()) {
	RCLCPP_WARN(this->get_logger(),
	  "Noisy (%zu) and GT (%zu) odometry lengths differ - replaying the "
	  "shorter one.", odom_noisy_.size(), odom_gt_.size());
  }

  // Index observations by timestamp
  for (size_t i = 0; i < observations_.size(); ++i) {
	obs_by_time_[observations_[i].t].push_back(i);
  }

  RCLCPP_INFO(this->get_logger(),
	"Loaded %zu odom, %zu GT odom, %zu GT cones, %zu observations%s",
	odom_noisy_.size(), odom_gt_.size(), cones_gt_.size(),
	observations_.size(), publish_ground_truth_ ? "" : " (GT disabled)");

  replay_start_time_ = this->now();
  if (!odom_noisy_.empty()) {
	  data_start_time_ = odom_noisy_.front().t;
  }
  // Publishers
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  gt_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/gt/odom", 10);
  gt_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
	"/gt/markers", 10);
  obs_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
	"/slam/input/cones", 10);

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  // Playback timer
  auto period = std::chrono::duration<double>(1.0 / playback_rate_);
  timer_ = this->create_wall_timer(
	std::chrono::duration_cast<std::chrono::nanoseconds>(period),
	std::bind(&TestdataReplayNode::playback_step, this));

  RCLCPP_INFO(this->get_logger(),
	"Replay started at %.1f Hz%s", playback_rate_,
	loop_ ? " (looping)" : "");
}

TestdataReplayNode::~TestdataReplayNode()
{
  RCLCPP_INFO(this->get_logger(), "Replay node shutting down");
}

// ----------------------------------------------------------------------------
// CSV loading
// ----------------------------------------------------------------------------

rclcpp::Time TestdataReplayNode::rosTimeFor(double data_time) const
{
	const double offset_s = data_time - data_start_time_;
	return replay_start_time_ +
		rclcpp::Duration::from_nanoseconds(
			static_cast<int64_t>(offset_s * 1e9));
}

std::vector<TestdataReplayNode::OdomSample>
TestdataReplayNode::load_odometry_csv(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
	throw std::runtime_error("Cannot open " + path);
  }
  std::vector<OdomSample> samples;
  std::string line;
  std::getline(file, line);  // header
  while (std::getline(file, line)) {
	if (line.empty()) {
	  continue;
	}
	auto f = split_csv_line(line);
	if (f.size() < 10) {
	  continue;
	}
	OdomSample s;
	s.t = std::stod(f[0]);
	s.x = std::stod(f[1]);
	s.y = std::stod(f[2]);
	s.z = std::stod(f[3]);
	s.qx = std::stod(f[4]);
	s.qy = std::stod(f[5]);
	s.qz = std::stod(f[6]);
	s.qw = std::stod(f[7]);
	s.vx = std::stod(f[8]);
	s.yaw_rate = std::stod(f[9]);
	samples.push_back(s);
  }
  return samples;
}

std::vector<TestdataReplayNode::ConeGT>
TestdataReplayNode::load_cones_csv(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
	throw std::runtime_error("Cannot open " + path);
  }
  std::vector<ConeGT> cones;
  std::string line;
  std::getline(file, line);  // header
  while (std::getline(file, line)) {
	if (line.empty()) {
	  continue;
	}
	auto f = split_csv_line(line);
	if (f.size() < 5) {
	  continue;
	}
	ConeGT c;
	c.id = std::stoi(f[0]);
	c.x = std::stod(f[1]);
	c.y = std::stod(f[2]);
	c.z = std::stod(f[3]);
	c.cls = f[4];
	cones.push_back(c);
  }
  return cones;
}

std::vector<TestdataReplayNode::Observation>
TestdataReplayNode::load_observations_csv(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
	throw std::runtime_error("Cannot open " + path);
  }
  std::vector<Observation> observations;
  std::string line;
  std::getline(file, line);  // header
  while (std::getline(file, line)) {
	if (line.empty()) {
	  continue;
	}
	auto f = split_csv_line(line);
	if (f.size() < 9) {
	  continue;
	}
	Observation o;
	o.t = std::stod(f[0]);
	o.cone_id = std::stoi(f[1]);
	o.cls = f[2];
	o.u = std::stod(f[3]);
	o.v = std::stod(f[4]);
	o.distance = std::stod(f[5]);
	o.bearing = std::stod(f[6]);
	o.x_rel = std::stod(f[7]);
	o.y_rel = std::stod(f[8]);
	observations.push_back(o);
  }
  return observations;
}

void TestdataReplayNode::load_real_data_csv(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
	throw std::runtime_error("Cannot open " + path);
  }
  RCLCPP_INFO(this->get_logger(),
	"Real data config: undistort=%s, depth_is_range=%s, "
	"camera offset=(%.3f, %.3f, %.3f) m, rpy=(%.2f, %.2f, %.2f) deg",
	camera_undistort_ ? "on" : "off", depth_is_range_ ? "true" : "false",
	camera_offset_x_, camera_offset_y_, camera_height_,
	camera_yaw_rad_ * 180.0 / kPi, camera_pitch_rad_ * 180.0 / kPi,
	camera_roll_rad_ * 180.0 / kPi);

  std::string line;
  if (!std::getline(file, line)) {
	throw std::runtime_error("Real-data CSV has no header: " + path);
  }
  auto header = split_csv_line(line);
  if (!header.empty() && header[0].size() >= 3 &&
    static_cast<unsigned char>(header[0][0]) == 0xEF &&
    static_cast<unsigned char>(header[0][1]) == 0xBB &&
    static_cast<unsigned char>(header[0][2]) == 0xBF) {
    header[0].erase(0, 3);
  }
  std::unordered_map<std::string, size_t> column;
  for (size_t i = 0; i < header.size(); ++i) {
	column[header[i]] = i;
  }

  const auto index_of = [&column](const std::string & name) -> size_t {
	const auto it = column.find(name);
	return it == column.end() ? std::numeric_limits<size_t>::max() : it->second;
  };
  const size_t frame_col = index_of("frame_index");
  const size_t time_col = index_of("timestamp_sec");
  const size_t class_col = index_of("class_name");
  const size_t confidence_col = index_of("confidence");
  const size_t u_col = index_of("cx");
  const size_t v_col = index_of("cy");
  const size_t roi_depth_col = index_of("depth_roi_median_m");
  const size_t center_depth_col = index_of("depth_center_m");
  const size_t speed_col = index_of("speed_mps");
  const size_t steering_col = index_of("steering_deg");
  // Yaw-Quellen in absteigender Prioritaet: gyro (GagBox, deg/s) schlaegt
  // den Lenkwinkel-Fallback deutlich in der Drift (Referenz:
  // gagbox_odometry_node integriert ausschliesslich die Gyro-Rate)
  size_t yaw_rate_col = index_of("yaw_rate_rad_s");
  bool yaw_rate_is_deg_s = false;
  if (yaw_rate_col == std::numeric_limits<size_t>::max()) {
	yaw_rate_col = index_of("gyro_rate_z");
	yaw_rate_is_deg_s = yaw_rate_col != std::numeric_limits<size_t>::max();
  }
  RCLCPP_INFO(this->get_logger(), "Real data yaw source: %s",
	yaw_rate_col != std::numeric_limits<size_t>::max()
	  ? (yaw_rate_is_deg_s ? "gyro_rate_z [deg/s]" : "yaw_rate_rad_s [rad/s]")
	  : "steering_deg -> bicycle fallback (hohe Drift!)");

  if (frame_col == std::numeric_limits<size_t>::max() ||
	time_col == std::numeric_limits<size_t>::max() ||
	class_col == std::numeric_limits<size_t>::max() ||
	confidence_col == std::numeric_limits<size_t>::max() ||
	u_col == std::numeric_limits<size_t>::max() ||
	v_col == std::numeric_limits<size_t>::max()) {
	throw std::runtime_error("Real-data CSV is missing required detection columns");
  }
  if (camera_fx_ <= 0.0 || camera_fy_ <= 0.0 || real_max_depth_m_ <= 0.0) {
	throw std::runtime_error("Invalid real-data camera or depth parameters");
  }

  auto value = [](const std::vector<std::string> & fields, size_t index,
				  double fallback) {
	if (index == std::numeric_limits<size_t>::max() || index >= fields.size() ||
	  fields[index].empty()) {
	  return fallback;
	}
	try {
	  return std::stod(fields[index]);
	} catch (const std::exception &) {
	  return fallback;
	}
  };
  auto normalized_class = [](std::string cls) {
	const std::string suffix = "_cone";
	if (cls.size() >= suffix.size() &&
	  cls.compare(cls.size() - suffix.size(), suffix.size(), suffix) == 0) {
	  cls.erase(cls.size() - suffix.size());
	}
	if (cls == "large_orange") {
	  return std::string("orange");
	}
	if (cls == "blue" || cls == "yellow" || cls == "orange") {
	  return cls;
	}
	return std::string("unknown");
  };

  int previous_frame = -1;
  double previous_time = 0.0;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  int observation_id = 0;
  bool warned_about_steering = false;
  int first_frame = -1;  // fuer den Erster-Frame-Verifikationsdump
  double gyro_bias_rad_s = 0.0;
  const double gyro_standstill_mps =
    this->get_parameter("gyro_standstill_mps").as_double();
  const double gyro_bias_alpha =
    this->get_parameter("gyro_bias_alpha").as_double();

  while (std::getline(file, line)) {
	if (line.empty()) {
	  continue;
	}
	const auto fields = split_csv_line(line);
	if (frame_col >= fields.size() || time_col >= fields.size() ||
	  class_col >= fields.size() || confidence_col >= fields.size() ||
	  u_col >= fields.size() || v_col >= fields.size()) {
	  continue;
	}

	const int frame = static_cast<int>(value(fields, frame_col, -1.0));
	const double timestamp = value(fields, time_col, 0.0);
	if (frame < 0 || !std::isfinite(timestamp)) {
	  continue;
	}

	if (frame != previous_frame) {
	  const double dt = previous_frame < 0 ? 0.0 : std::max(0.0, timestamp - previous_time);
	  const double speed = value(fields, speed_col, 0.0) * real_speed_scale_;
	  double yaw_rate = value(fields, yaw_rate_col, std::numeric_limits<double>::quiet_NaN());
	  if (std::isfinite(yaw_rate)) {
		if (yaw_rate_is_deg_s) {
		  yaw_rate *= kPi / 180.0;
		}
		// Standstill-Bias-Schaetzung (Referenz: gagbox_odometry_node): im
		// Stand rotiert das Fahrzeug nicht, die gemessene Rate ist reiner Bias
		if (speed < gyro_standstill_mps) {
		  gyro_bias_rad_s += gyro_bias_alpha * (yaw_rate - gyro_bias_rad_s);
		}
		yaw_rate -= gyro_bias_rad_s;
	  } else {
		// Log-Einheit -> Radlenkwinkel (das Vorzeichen steckt im negativen
		// ratio), danach kinematisches Bicycle-Modell (REP-103: +links).
		const double raw_steering_deg = value(fields, steering_col, 0.0);
		const double road_wheel_deg = std::clamp(
		  (raw_steering_deg - real_steering_zero_deg_) / real_steering_to_road_ratio_,
		  real_steering_min_deg_, real_steering_max_deg_);
		if (real_wheelbase_m_ > 1e-6) {
		  yaw_rate = speed *
			std::tan(road_wheel_deg * kPi / 180.0) / real_wheelbase_m_;
		} else {
		  yaw_rate = 0.0;
		  if (!warned_about_steering) {
			RCLCPP_WARN(get_logger(),
			  "No yaw-rate column or wheelbase configured; real odometry yaw stays zero");
			warned_about_steering = true;
		  }
		}
	  }
	  const double mid_yaw = yaw + 0.5 * yaw_rate * dt;
	  x += speed * std::cos(mid_yaw) * dt;
	  y += speed * std::sin(mid_yaw) * dt;
	  yaw += yaw_rate * dt;

	  OdomSample odom{};
	  odom.t = timestamp;
	  odom.x = x;
	  odom.y = y;
	  odom.z = 0.0;
	  odom.qx = 0.0;
	  odom.qy = 0.0;
	  odom.qz = std::sin(yaw * 0.5);
	  odom.qw = std::cos(yaw * 0.5);
	  odom.vx = speed;
	  odom.yaw_rate = yaw_rate;
	  odom_noisy_.push_back(odom);
	  previous_frame = frame;
	  previous_time = timestamp;
	  observation_id = 0;
	  if (first_frame < 0) {
		first_frame = frame;
		RCLCPP_INFO(get_logger(),
		  "[frame %d] odom: speed=%.5f m/s (scale %.3f)  yaw=%.4f rad  yaw_rate=%+.5f rad/s  dt=%.4f s",
		  frame, speed, real_speed_scale_, yaw, yaw_rate, dt);
	  }
	}

	const double confidence = value(fields, confidence_col, 0.0);
	if (confidence < real_min_confidence_) {
	  if (frame == first_frame) {
		RCLCPP_INFO(get_logger(),
		  "[frame %d] det: verworfen (confidence %.3f < %.2f)",
		  frame, confidence, real_min_confidence_);
	  }
	  continue;
	}
	double depth = value(fields, roi_depth_col, std::numeric_limits<double>::quiet_NaN());
	if (!std::isfinite(depth) || depth <= 0.0) {
	  depth = value(fields, center_depth_col, std::numeric_limits<double>::quiet_NaN());
	}
	const double u = value(fields, u_col, std::numeric_limits<double>::quiet_NaN());
	const double v = value(fields, v_col, std::numeric_limits<double>::quiet_NaN());
	if (!std::isfinite(depth) || depth <= 0.0 || depth > real_max_depth_m_ ||
	  !std::isfinite(u) || !std::isfinite(v)) {
	  if (frame == first_frame) {
		RCLCPP_INFO(get_logger(),
		  "[frame %d] det: u=%.2f v=%.2f depth=%.3f -> verworfen (Tiefe/Filter)",
		  frame, u, v, depth);
	  }
	  continue;
	}

	Observation observation{};
	observation.t = timestamp;
	observation.cone_id = frame * 1000 + observation_id++;
	observation.cls = normalized_class(fields[class_col]);
	observation.u = u;
	observation.v = v;

	// 1) Verzerrte Pixel -> normalisierte Bildkoordinaten -> Entzerrung
	double nx = (u - camera_cx_) / camera_fx_;
	double ny = (v - camera_cy_) / camera_fy_;
	if (camera_undistort_) {
	  undistortPoint(nx, ny);
	}

	// 2) 3D-Punkt im Optical-Frame (x rechts, y unten, z vorne)
	double z_optical = depth;
	if (depth_is_range_) {
	  // Strahldistanz auf die optische Tiefe umrechnen
	  z_optical = depth / std::sqrt(nx * nx + ny * ny + 1.0);
	}
	const Eigen::Vector3d p_optical(nx * z_optical, ny * z_optical, z_optical);

	// 3) Optical -> Kameraframe (x vorwaerts, y links, z oben)
	const Eigen::Vector3d p_cam(p_optical.z(), -p_optical.x(), -p_optical.y());

	// 4) Kamera -> base_link ueber die Montage-Extrinsik
	const Eigen::Matrix3d r_cam_base =
	  (Eigen::AngleAxisd(camera_yaw_rad_, Eigen::Vector3d::UnitZ()) *
	   Eigen::AngleAxisd(camera_pitch_rad_, Eigen::Vector3d::UnitY()) *
	   Eigen::AngleAxisd(camera_roll_rad_, Eigen::Vector3d::UnitX()))
		.toRotationMatrix();
	const Eigen::Vector3d p_base =
	  r_cam_base * p_cam +
	  Eigen::Vector3d(camera_offset_x_, camera_offset_y_, camera_height_);

	// 5) 2D-Projektion: Kegel stehen senkrecht, z entfaellt
	observation.x_rel = p_base.x();
	observation.y_rel = p_base.y();
	observation.distance = std::hypot(observation.x_rel, observation.y_rel);
	observation.bearing = std::atan2(observation.y_rel, observation.x_rel);
	observations_.push_back(observation);
	if (frame == first_frame) {
	  RCLCPP_INFO(get_logger(),
		"[frame %d] det %s: u=%.2f v=%.2f depth=%.3f -> x_rel=%.3f y_rel=%.3f",
		frame, observation.cls.c_str(), u, v, depth,
		observation.x_rel, observation.y_rel);
	}
  }

  // Verifikation der Zeitbasis: dt-Statistik der geladenen Aufnahme
  if (odom_noisy_.size() > 2) {
	std::vector<double> dts;
	dts.reserve(odom_noisy_.size() - 1);
	for (size_t i = 1; i < odom_noisy_.size(); ++i) {
	  dts.push_back(odom_noisy_[i].t - odom_noisy_[i - 1].t);
	}
	std::sort(dts.begin(), dts.end());
	RCLCPP_INFO(get_logger(),
	  "CSV timing: %zu odom samples, span %.2f s, dt median=%.4f min=%.4f max=%.4f s",
	  odom_noisy_.size(), odom_noisy_.back().t - odom_noisy_.front().t,
	  dts[dts.size() / 2], dts.front(), dts.back());
  }
}

void TestdataReplayNode::undistortPoint(double & x, double & y) const
{
  // Inverse des OpenCV Rational-/Thin-Prism-Modells (k1..k6, p1, p2, s1..s4)
  // per Fixpunkt-Iteration auf normalisierten Bildkoordinaten.
  // Die Tilt-Terme (taux, tauy) werden weggelassen: |tau| < 0.007, der
  // Einfluss liegt unter einem Zehntelpixel.
  if (camera_distortion_.size() < 12) {
	return;
  }
  const double k1 = camera_distortion_[0];
  const double k2 = camera_distortion_[1];
  const double p1 = camera_distortion_[2];
  const double p2 = camera_distortion_[3];
  const double k3 = camera_distortion_[4];
  const double k4 = camera_distortion_[5];
  const double k5 = camera_distortion_[6];
  const double k6 = camera_distortion_[7];
  const double s1 = camera_distortion_[8];
  const double s2 = camera_distortion_[9];
  const double s3 = camera_distortion_[10];
  const double s4 = camera_distortion_[11];

  const double xd = x;
  const double yd = y;
  for (int i = 0; i < 8; ++i) {
	const double r2 = x * x + y * y;
	const double r4 = r2 * r2;
	const double r6 = r4 * r2;
	const double radial =
	  (1.0 + k1 * r2 + k2 * r4 + k3 * r6) /
	  (1.0 + k4 * r2 + k5 * r4 + k6 * r6);
	const double dx =
	  2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x) + s1 * r2 + s2 * r4;
	const double dy =
	  p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y + s3 * r2 + s4 * r4;
	x = (xd - dx) / radial;
	y = (yd - dy) / radial;
  }
}

// ----------------------------------------------------------------------------
// Playback
// ----------------------------------------------------------------------------

void TestdataReplayNode::playback_step()
{
  if (finished_) {
	return;
  }

  const size_t n = publish_ground_truth_ ?
	std::min(odom_noisy_.size(), odom_gt_.size()) : odom_noisy_.size();
  if (current_index_ >= n) {
	if (loop_) {
	  current_index_ = 0;
	  RCLCPP_INFO(this->get_logger(), "Looping test data");
	} else {
	  finished_ = true;
	  RCLCPP_INFO(this->get_logger(), "Replay finished");
	  return;
	}
  }

  const auto & noisy = odom_noisy_[current_index_];
  const auto & timestamp_sample = publish_ground_truth_ ?
    odom_gt_[current_index_] : noisy;

  publish_odometry(noisy);
  if (publish_ground_truth_) {
    publish_gt_odometry(timestamp_sample);
    publish_gt_tf(timestamp_sample);
    publish_gt_markers();
  }
  publish_observations(timestamp_sample.t);

  ++current_index_;
}

void TestdataReplayNode::publish_odometry(const OdomSample & sample)
{
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = rosTimeFor(sample.t);
  msg.header.frame_id = map_frame_;
  msg.child_frame_id = "base_link";
  msg.pose.pose.position.x = sample.x;
  msg.pose.pose.position.y = sample.y;
  msg.pose.pose.position.z = sample.z;
  msg.pose.pose.orientation.x = sample.qx;
  msg.pose.pose.orientation.y = sample.qy;
  msg.pose.pose.orientation.z = sample.qz;
  msg.pose.pose.orientation.w = sample.qw;
  msg.twist.twist.linear.x = sample.vx;
  msg.twist.twist.angular.z = sample.yaw_rate;
  odom_pub_->publish(msg);
}

void TestdataReplayNode::publish_gt_odometry(const OdomSample & sample)
{
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = rosTimeFor(sample.t);
  msg.header.frame_id = map_frame_;
  msg.child_frame_id = gt_base_frame_;
  msg.pose.pose.position.x = sample.x;
  msg.pose.pose.position.y = sample.y;
  msg.pose.pose.position.z = sample.z;
  msg.pose.pose.orientation.x = sample.qx;
  msg.pose.pose.orientation.y = sample.qy;
  msg.pose.pose.orientation.z = sample.qz;
  msg.pose.pose.orientation.w = sample.qw;
  msg.twist.twist.linear.x = sample.vx;
  msg.twist.twist.angular.z = sample.yaw_rate;
  gt_odom_pub_->publish(msg);
}

void TestdataReplayNode::publish_gt_tf(const OdomSample & sample)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = rosTimeFor(sample.t);
  t.header.frame_id = map_frame_;
  t.child_frame_id = gt_base_frame_;
  t.transform.translation.x = sample.x;
  t.transform.translation.y = sample.y;
  t.transform.translation.z = sample.z;
  t.transform.rotation.x = sample.qx;
  t.transform.rotation.y = sample.qy;
  t.transform.rotation.z = sample.qz;
  t.transform.rotation.w = sample.qw;
  tf_broadcaster_->sendTransform(t);
}

void TestdataReplayNode::set_cone_color(
  visualization_msgs::msg::Marker & marker, const std::string & cls)
{
  marker.color.a = 1.0;
  if (cls == "blue") {
	marker.color.r = 0.1; marker.color.g = 0.3; marker.color.b = 1.0;
  } else if (cls == "yellow") {
	marker.color.r = 1.0; marker.color.g = 0.9; marker.color.b = 0.0;
  } else if (cls == "orange") {
	marker.color.r = 1.0; marker.color.g = 0.5; marker.color.b = 0.0;
  } else {
	// unknown
	marker.color.r = 0.6; marker.color.g = 0.6; marker.color.b = 0.6;
  }
}

void TestdataReplayNode::publish_gt_markers()
{
  visualization_msgs::msg::MarkerArray array;

  // GT cones as small cylinders in the map frame
  for (const auto & cone : cones_gt_) {
	visualization_msgs::msg::Marker m;
	m.header.frame_id = map_frame_;
	m.header.stamp = this->now();
	m.ns = "gt_cones/" + cone.cls;
	m.id = cone.id;
	m.type = visualization_msgs::msg::Marker::CYLINDER;
	m.action = visualization_msgs::msg::Marker::ADD;
	m.pose.position.x = cone.x;
	m.pose.position.y = cone.y;
	m.pose.position.z = cone.z + 0.15;
	m.pose.orientation.w = 1.0;
	m.scale.x = 0.25;
	m.scale.y = 0.25;
	m.scale.z = 0.3;
	set_cone_color(m, cone.cls);
	array.markers.push_back(m);
  }

  // GT trajectory as a green line strip
  visualization_msgs::msg::Marker line;
  line.header.frame_id = map_frame_;
  line.header.stamp = this->now();
  line.ns = "gt_path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.scale.x = 0.08;
  line.color.g = 1.0;
  line.color.a = 0.9;
  for (const auto & s : odom_gt_) {
	geometry_msgs::msg::Point p;
	p.x = s.x;
	p.y = s.y;
	p.z = 0.02;
	line.points.push_back(p);
  }
  array.markers.push_back(line);

  gt_marker_pub_->publish(array);
}

void TestdataReplayNode::publish_observations(double t)
{
  visualization_msgs::msg::MarkerArray array;

  auto it = obs_by_time_.lower_bound(t - 1e-4);
  if (it != obs_by_time_.end() && std::fabs(it->first - t) < 1e-3) {
	// Im Realdaten-Modus existiert kein GT-Frame (kein TF): die Marker
	// tragen dann base_link, damit RViz sie aufloesen kann. Der SLAM liest
	// die Positionen ohnehin frame-unabhaengig.
	const std::string & obs_frame =
	  publish_ground_truth_ ? gt_base_frame_ : std::string("base_link");
	for (size_t idx : it->second) {
	  const auto & o = observations_[idx];
	  visualization_msgs::msg::Marker m;
	  m.header.frame_id = obs_frame;
	  m.header.stamp = rosTimeFor(t);
	  m.ns = o.cls;
	  m.id = o.cone_id;
	  m.type = visualization_msgs::msg::Marker::CUBE;
	  m.action = visualization_msgs::msg::Marker::ADD;
	  // Relative cone position in the vehicle frame
	  m.pose.position.x = o.x_rel;
	  m.pose.position.y = o.y_rel;
	  m.pose.position.z = 0.0;
	  m.pose.orientation.w = 1.0;
	  // Encoding convention: scale.x = cone size [m],
	  // scale.y = u_px, scale.z = v_px (pixel coordinates)
	  m.scale.x = 0.3;
	  m.scale.y = o.u;
	  m.scale.z = o.v;
	  set_cone_color(m, o.cls);
	  // Slightly transparent to distinguish from GT cones
	  m.color.a = 0.8;
	  array.markers.push_back(m);
	}
  }

  obs_marker_pub_->publish(array);
}

}  // namespace graph_slam
