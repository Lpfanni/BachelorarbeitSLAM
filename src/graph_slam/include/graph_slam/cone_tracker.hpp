#ifndef GRAPH_SLAM__CONE_TRACKER_HPP_
#define GRAPH_SLAM__CONE_TRACKER_HPP_

#include <string>
#include <vector>

#include <Eigen/Dense>

namespace graph_slam
{

/// Frame-level multi-object tracking of cone detections in the robot frame,
/// smoothing the raw per-frame measurements before they enter the SLAM
/// graph (reference architecture: cone_tracking CvKalman + ego-motion
/// compensation).
///
/// Rationale: raw projected detections of a static cone scatter 0.2-0.4 m
/// per frame (median) with outliers beyond 1.5 m at mid range. Feeding them
/// raw makes any tight association gate produce duplicate landmarks. Tracks
/// live in the CURRENT robot frame; between frames they are compensated by
/// the robot's relative motion, then a 2D Kalman update fuses detections.
class ConeTracker
{
public:
  struct Params
  {
	double process_noise = 0.1;      // position variance rate [m^2/s]
	double measurement_noise = 0.2;  // detection stddev [m]
	double association_gate_m = 1.2; // track <-> detection gate
	double merge_distance_m = 0.4;   // merge tracks closer than this
	int max_missed = 10;             // drop track after N unobserved frames
	int min_seen = 3;                // confirmation before graph output
  };

  struct Observation
  {
	double x, y;  // robot frame
	std::string cls;
  };

  struct TrackedCone
  {
	int track_id;
	double x, y;  // robot frame, filtered
	std::string cls;
	double confidence;
	int seen_count;
  };

  explicit ConeTracker(const Params & params);

  /// Fuse one frame of detections.
  /// rel_motion: relative SE2 motion (dx, dy, dyaw) of the robot since the
  /// previous update, expressed in the previous robot frame.
  /// dt: time since the previous update [s] (process noise scaling).
  void update(
	const std::vector<Observation> & observations,
	const Eigen::Vector3d & rel_motion, double dt);

  /// Confirmed tracks (seen >= min_seen) observed in the latest update.
  std::vector<TrackedCone> confirmedCurrent() const;
  std::size_t size() const { return tracks_.size(); }

private:
  struct Track
  {
	int id;
	Eigen::Vector2d pos;
	Eigen::Matrix2d cov;
	std::string cls;
	double confidence;
	int seen;
	int missed;
	bool updated;
	Eigen::Vector2d last_meas{0.0, 0.0};  // letzte Rohmessung (kein Lag)
  };

  static bool colorsCompatible(const std::string & a, const std::string & b);
  void mergeTracks();

  Params params_;
  std::vector<Track> tracks_;
  int next_track_id_ = 1;
};

}  // namespace graph_slam

#endif  // GRAPH_SLAM__CONE_TRACKER_HPP_
