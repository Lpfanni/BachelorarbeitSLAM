#ifndef GRAPH_SLAM__POSE_GRAPH_HPP_
#define GRAPH_SLAM__POSE_GRAPH_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/types/slam2d/types_slam2d.h"

namespace graph_slam
{

/// Distanzabhaengiges Rauschmodell einer Kegelbeobachtung im Roboterframe
/// (x = vorwaerts/laengs, y = lateral). sigma waechst linear mit der
/// Entfernung (Referenzwerte: cone_landmark_slam, depth_camera-Profil).
struct MeasurementNoiseParams
{
  double sigma_longitudinal_base_m = 0.30;
  double sigma_longitudinal_per_m = 0.03;
  double sigma_lateral_base_m = 0.15;
  double sigma_lateral_per_m = 0.02;

  /// Diagonale Messkovarianz (x/y) fuer eine Messung in Entfernung range_m.
  Eigen::Matrix2d covariance(double range_m) const;
};

/// ROS-free wrapper around a g2o SE2 pose graph with XY landmarks.
///
/// Vertices: g2o::VertexSE2 (robot poses) and g2o::VertexPointXY (landmarks).
/// Edges: g2o::EdgeSE2 (odometry, with fused yaw-rate information) and
/// g2o::EdgeSE2PointXY (landmark observations, optionally robustified).
///
/// Solver: g2o::BlockSolverX (dynamische Blockgroessen: Posen dim 3 und
/// Landmarken dim 2 in einer Partition, dadurch funktionieren die Marginalen
/// auch fuer Landmarken) mit g2o::LinearSolverCSparse (SuiteSparse, liefert
/// die Ordering-Permutation fuer computeMarginals()).
class PoseGraph
{
public:
  enum class RobustKernel
  {
	NONE,
	HUBER,
	DCS
  };

  struct Params
  {
	double odom_info_pos = 500.0;
	double odom_info_yaw = 500.0;
	double yaw_rate_info = 100.0;    // information of integrated yaw rate
	MeasurementNoiseParams measurement_noise;
	int optimization_iterations = 20;
	// DCS in der verwendeten g2o-Version nicht verwenden (negative Gewichte
	// -> indefinite Hesse-Matrix)
	RobustKernel landmark_kernel = RobustKernel::HUBER;
	double robust_delta = 3.0;       // Huber-Schwelle in sqrt(chi2)
	// Stabilisierung: frische Landmarken duerfen die Pose noch nicht formen
	int stabilization_updates = 5;
	double stabilization_info_scale = 0.3;
	// Odometrie-Anker: schwache Prior-Kante jeder Pose auf ihre rohe
	// Odometrie-Position. Verhindert, dass Landmarken-Kanten die Trajektorie
	// zwischen Loop Closures verformen (echte Closures ueberstimmen den
	// schwachen Anker). 0 = aus. sigma in [m].
	double odom_prior_info = 0.0;
  };

  explicit PoseGraph(const Params & params);

  /// Add a new pose vertex plus an odometry edge from the previous pose.
  /// The odometry measurement is the relative SE2 motion between the raw
  /// poses; if yaw_rate [rad/s] and dt [s] are plausible, the yaw-rate
  /// integral is fused into the edge's rotation component.
  /// Returns the vertex id of the new pose.
  int addPose(double x, double y, double yaw, double yaw_rate, double dt);

  /// Add a weak unary prior edge anchoring a pose to its raw odometry
  /// position. Keeps the trajectory from being deformed by landmark edges
  /// between loop closures; real closures override the weak prior.
  void addOdometryPrior(int pose_vertex_id, double x, double y, double yaw);

  /// Create a landmark vertex with the given initial map-frame estimate.
  /// Returns the vertex id.
  int addLandmarkVertex(double x, double y);

  /// Add a landmark observation edge from the latest pose vertex.
  /// If this (pose, landmark) pair already has an edge, the measurement is
  /// FUSED into it (information-weighted average) instead of adding a
  /// parallel edge - identical re-observations carry no new information.
  void addLandmarkObservation(int landmark_vertex_id, double rel_x, double rel_y);

  /// Same, but attached to a specific pose vertex. Used when a pending
  /// landmark is confirmed and its collected measurements are inserted with
  /// the poses they were taken from.
  void addLandmarkObservation(
    int pose_vertex_id, int landmark_vertex_id, double rel_x, double rel_y);

  /// Edge information scale while a landmark is still stabilizing (few
  /// observations): 1.0 once the landmark has seen enough updates.
  double landmarkInfoScale(int landmark_vertex_id) const;

  /// Run Levenberg-Marquardt optimization.
  bool optimize();

  /// Compute marginal covariances for all landmark vertices and the latest
  /// pose. Call after optimize(); required for Mahalanobis association.
  /// The pose marginal matters for loop closures: after accumulated drift
  /// it is the dominant term in the association gate.
  void computeLandmarkMarginals();

  // --- Accessors -----------------------------------------------------------

  std::size_t numPoses() const { return pose_vertex_ids_.size(); }
  bool empty() const { return pose_vertex_ids_.empty(); }

  /// Optimized SE2 estimate (x, y, theta) of a pose vertex.
  Eigen::Vector3d poseEstimate(int pose_vertex_id) const;
  /// Optimized estimate of the latest pose vertex.
  Eigen::Vector3d latestPoseEstimate() const;
  /// Optimized map-frame position of a landmark vertex.
  Eigen::Vector2d landmarkEstimate(int landmark_vertex_id) const;

  /// Marginal covariance of a landmark vertex; false if not computed yet.
  bool landmarkCovariance(int landmark_vertex_id, Eigen::Matrix2d & cov) const;

  /// Marginal 3x3 covariance (x, y, theta) of the most recent pose vertex
  /// that has a computed marginal (walks back past poses added after the
  /// last optimization); false if none exists.
  bool latestPoseCovariance(Eigen::Matrix3d & cov) const;

  /// Vertex ids of all pose vertices in insertion order.
  const std::vector<int> & poseVertexIds() const { return pose_vertex_ids_; }

  double chi2() const { return optimizer_.chi2(); }
  std::size_t numEdges() const { return optimizer_.edges().size(); }

  /// Median- und p95-Residuenbetrag der Landmark-Kanten (Diagnose).
  void landmarkResidualStats(double & median, double & p95);

  /// Serialize the graph in g2o text format (for g2o_viewer debugging).
  bool save(const std::string & filename) const;

private:
  g2o::SparseOptimizer optimizer_;
  Params params_;

  int next_vertex_id_ = 0;
  std::vector<int> pose_vertex_ids_;
  // Wie viele Beobachtungs-Kanten eine Landmarke bisher hat (fuer die
  // Stabilisierungs-Info-Skalierung)
  std::map<int, int> landmark_edge_count_;
  // Bestehende Landmark-Kanten, indiziert nach (pose_id, landmark_id),
  // damit eine erneute Beobachtung in die bestehende Kante fusioniert wird
  // statt eine Parallelkante anzulegen.
  std::map<std::pair<int, int>, g2o::EdgeSE2PointXY *> landmark_edge_lookup_;
  Eigen::Vector3d last_raw_pose_{0.0, 0.0, 0.0};  // x, y, yaw of previous odom

  /// Marginal covariance blocks over the landmark vertices (filled by
  /// computeLandmarkMarginals, indexed by hessianIndex).
  g2o::SparseBlockMatrix<Eigen::MatrixXd> marginal_cov_;
  bool marginals_valid_ = false;
};

}  // namespace graph_slam

#endif  // GRAPH_SLAM__POSE_GRAPH_HPP_
