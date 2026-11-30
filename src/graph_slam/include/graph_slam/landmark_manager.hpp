#ifndef GRAPH_SLAM__LANDMARK_MANAGER_HPP_
#define GRAPH_SLAM__LANDMARK_MANAGER_HPP_

#include <string>
#include <vector>

#include <Eigen/Dense>

#include "graph_slam/cone_tracker.hpp"
#include "graph_slam/pose_graph.hpp"

namespace graph_slam
{

/// ROS-free landmark bookkeeping and data association.
///
/// Two-stage lifecycle: an observation that matches no confirmed landmark
/// first becomes a pending candidate (tentative); only after
/// min_observations_to_confirm consistent observations is a graph vertex
/// created, with all collected measurements inserted as edges to the poses
/// they were taken from. Pending candidates expire after pending_max_age_s
/// without a re-observation.
///
/// Association to confirmed landmarks is nearest-neighbor with a
/// Mahalanobis gate (landmark marginal + rotated, distance-dependent
/// measurement covariance) and a Euclidean fallback while no marginals
/// exist. An acceptance filter in the robot frame rejects physically
/// implausible measurements up front.
class LandmarkManager
{
public:
  struct Landmark
  {
	int vertex_id;
	Eigen::Vector2d position;
	std::string cls;
	size_t count;
	double last_seen_s = 0.0;        // Stempel der letzten Beobachtung
	Eigen::Vector3d last_edge_pose{0.0, 0.0, 0.0};  // Pose der letzten Kante
	bool has_edge = false;           // ob diese Landmarke schon eine Kante hat
  };

  struct Params
  {
	// Assoziations-Gate im ROBOTERFRAME [m]: |landmarke_relativ - messung|.
	// Kern des Systems: beide Seiten werden mit derselben (driftenden) Pose
	// transformiert, der Fehler ist dadurch drift-unabhaengig. Muss den
	// Mess-/Tiefenfehler abdecken (Stereo ~0.3-0.7 m), aber kleiner als der
	// halbe Kegelabstand bleiben.
	double association_gate_m = 1.0;
	MeasurementNoiseParams measurement_noise;

	// Mahalanobis-Gate (chi2-Quantil, 2 Freiheitsgrade; 5.99 = 95 %).
	// Wird verwendet, sobald Marginal-Kovarianzen verfuegbar sind: es
	// beruecksichtigt die anisotrope Messunsicherheit (Tiefe vs. lateral),
	// die Landmarke-Kovarianz und die aktuelle Pose-Kovarianz inklusive
	// Yaw-Hebel. Sonst gilt der euklidische association_gate_m-Fallback.
	double mahalanobis_gate = 5.99;

	// Kanten-Drosselung (Tote Zone): eine Landmarke bekommt nur dann eine
	// neue Kante, wenn sich die Pose seit ihrer letzten Kante um mindestens
	// edge_min_translation_m bewegt ODER edge_min_rotation_rad gedreht hat.
	// Im Stillstand sammelt eine Landmarke sonst hunderte fast identischer
	// Kanten und wird zum Super-Node, der die Optimierung dominiert.
	double edge_min_translation_m = 0.3;
	double edge_min_rotation_rad = 0.087;  // ~5 deg

	// Loop Closure = Wiederbeobachtung einer bekannten Landmarke (>=
	// min_observations_for_loop Beobachtungen) nach mindestens so langer
	// Abwesenheit [s]
	int min_observations_for_loop = 5;
	double loop_min_gap_s = 2.0;

	// Akzeptanzfilter im Roboterframe (Kamera-Sichtfeld/-Reichweite)
	double filter_forward_min_m = 0.5;
	double filter_forward_max_m = 18.0;
	double filter_lateral_max_abs_m = 8.0;

	// Kein neuer Pending-Kandidat innerhalb dieses Radius um eine bestehende
	// Landmarke (klassenuebergreifend: wahrscheinlich dieselbe physische
	// Kegel, ggf. falsch klassifiziert)
	double duplicate_suppression_m = 0.4;

	// Kanten nur bis zu dieser Entfernung; darueber laeuft die Assoziation
	// weiter (Tracking/Loop-Erkennung), aber es wird keine Kante eingefuegt
	// (ferne Stereotiefe ist systematisch verzerrt).
	double far_range_m = 14.0;

	// Tentative Landmarken: erst ab so vielen konsistenten Beobachtungen
	// wird ein Graph-Vertex angelegt (Referenz: cone_landmark_slam)
	int min_observations_to_confirm = 3;
	double pending_confirm_radius_m = 0.75;
	double pending_max_age_s = 0.6;
  };

  explicit LandmarkManager(const Params & params);

  struct AssociationResult
  {
	int landmark_index = -1;  // index into landmarks()
	bool is_new = false;
	bool loop_closure = false;
  };

  /// Associate one observation (rel_x/rel_y in the robot frame) with a
  /// confirmed landmark, a pending candidate, or start a new candidate.
  /// The robot pose estimate (x, y, yaw) lifts the observation into the map
  /// frame; now_s (stamp of the observation) drives candidate expiry.
  AssociationResult processObservation(
	PoseGraph & graph,
	const Eigen::Vector3d & robot_pose,
	double rel_x, double rel_y,
	const std::string & cls,
	double now_s);

  /// Frame-weite Assoziation eines ganzen Beobachtungssatzes (alle
  /// getrackten Kegel eines Frames, Roboterframe). Macht eine globale,
  /// gegenseitige 1:1-Zuordnung (greedy nach Fehler): jede Landmarke nimmt
  /// pro Frame hoechstens eine Beobachtung, und eine Messung wird nur
  /// assoziiert, wenn sie zugleich die naechste zur Landmarke ist UND
  /// umgekehrt. Das bricht die Rueckkopplung, bei der ein Attraktor viele
  /// Messungen eines Frames sammelt. Gibt true zurueck, wenn mindestens
  /// eine Zuordnung eine Loop Closure ausgeloest hat.
  bool processFrame(
	PoseGraph & graph,
	const Eigen::Vector3d & robot_pose,
	const std::vector<ConeTracker::Observation> & observations,
	double now_s);

  /// Pull optimized landmark positions back from the graph.
  void syncFromGraph(const PoseGraph & graph);

  const std::vector<Landmark> & landmarks() const { return landmarks_; }
  std::size_t size() const { return landmarks_.size(); }
  std::size_t pendingSize() const { return pending_.size(); }

private:
  /// Drop pending candidates that were not re-observed in time.
  void prunePending(double now_s);

  struct PendingCandidate
  {
	Eigen::Vector2d position{0.0, 0.0};  // map frame, running mean
	std::string cls;
	int count = 0;
	double last_seen_s = 0.0;
	// Collected measurements (pose id + robot-frame measurement), inserted
	// as graph edges when the candidate is confirmed
	std::vector<int> pose_vertex_ids;
	std::vector<Eigen::Vector2d> rel_measurements;
  };

  Params params_;
  std::vector<Landmark> landmarks_;
  std::vector<PendingCandidate> pending_;
};

}  // namespace graph_slam

#endif  // GRAPH_SLAM__LANDMARK_MANAGER_HPP_
