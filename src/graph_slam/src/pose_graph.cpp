#include "graph_slam/pose_graph.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

#include "g2o/core/block_solver.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/robust_kernel_impl.h"
#include "g2o/solvers/csparse/linear_solver_csparse.h"
#include "g2o/types/slam2d/edge_se2_prior.h"

#include "graph_slam/se2_utils.hpp"

namespace graph_slam
{

Eigen::Matrix2d MeasurementNoiseParams::covariance(double range_m) const
{
  const double s_long =
    sigma_longitudinal_base_m + sigma_longitudinal_per_m * range_m;
  const double s_lat = sigma_lateral_base_m + sigma_lateral_per_m * range_m;
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  cov(0, 0) = s_long * s_long;
  cov(1, 1) = s_lat * s_lat;
  return cov;
}

PoseGraph::PoseGraph(const Params & params)
: params_(params)
{
  // BlockSolverX mit dynamischen Blockgroessen: gemischte Vertex-Dimensionen
  // (SE2 = 3, XY = 2) in einer Partition; so funktionieren die Marginalen
  // auch fuer Landmarken. CSparse liefert die Ordering-Permutation dafuer.
  auto linear_solver = std::make_unique<
	g2o::LinearSolverCSparse<g2o::BlockSolverX::PoseMatrixType>>();
  linear_solver->setBlockOrdering(true);
  auto block_solver =
	std::make_unique<g2o::BlockSolverX>(std::move(linear_solver));
  auto * algorithm = new g2o::OptimizationAlgorithmLevenberg(std::move(block_solver));
  optimizer_.setAlgorithm(algorithm);

  // Einmalige Pruefung aller Informationsmatrizen (deckt nicht-PD /
  // unsymmetrische / NaN-Matrizen auf, sonst mysterioese Cholesky-Fehler).
  optimizer_.verifyInformationMatrices(true);
}

int PoseGraph::addPose(double x, double y, double yaw, double yaw_rate, double dt)
{
	const Eigen::Vector3d raw_pose(x, y, yaw);
	const int vid = next_vertex_id_++;
	auto* v = new g2o::VertexSE2();
	v->setId(vid);

	if (pose_vertex_ids_.empty()) {
		// Erste Pose: Gauge-Anker, Startwert ist die rohe Odometrie
		v->setEstimate(g2o::SE2(x, y, yaw));
		v->setFixed(true);
		optimizer_.addVertex(v);
		pose_vertex_ids_.push_back(vid);
		last_raw_pose_ = raw_pose;
		marginals_valid_ = false;
		return vid;
	}

	// Odometrie-Messung: relative SE2-Bewegung zwischen den Roh-Posen
	g2o::SE2 rel = [](const Eigen::Vector3d& r) {
		return g2o::SE2(r.x(), r.y(), r.z());
		}(se2_relative(last_raw_pose_, raw_pose));

	Eigen::Matrix3d info = Eigen::Matrix3d::Identity();
	info(0, 0) = params_.odom_info_pos;
	info(1, 1) = params_.odom_info_pos;
	info(2, 2) = params_.odom_info_yaw;

	// Fuse the yaw-rate integral into the rotation component:
	// dtheta is estimated from two sources (odom heading delta and the
	// integrated yaw rate). Information-weighted average + combined info.
	const bool dt_plausible = dt > 1e-4 && dt < 0.5;
	if (dt_plausible && params_.yaw_rate_info > 0.0) {
		const double dtheta_odom = rel[2];
		const double dtheta_rate = normalize_angle(yaw_rate * dt);
		const double w_odom = params_.odom_info_yaw;
		const double w_rate = params_.yaw_rate_info;
		const double dtheta_fused =
			(w_odom * dtheta_odom + w_rate * dtheta_rate) / (w_odom + w_rate);
		rel = g2o::SE2(rel[0], rel[1], dtheta_fused);
		info(2, 2) = w_odom + w_rate;
	}

	// Startwert im korrigierten Map-Frame: optimierte Vorgaengerpose,
	// verkettet mit dem rohen Inkrement (statt der driftenden Roh-Odometrie).
	// latestPoseEstimate() bleibt dadurch auch zwischen Optimierungen
	// map-konsistent -> die Landmark-Assoziation arbeitet im richtigen Frame.
	const auto* prev = static_cast<const g2o::VertexSE2*>(
		optimizer_.vertex(pose_vertex_ids_.back()));
	v->setEstimate(prev->estimate() * rel);
	optimizer_.addVertex(v);

	// Odometry edge from the previous pose to this one
	auto* e = new g2o::EdgeSE2();
	e->setVertex(0, optimizer_.vertex(pose_vertex_ids_.back()));
	e->setVertex(1, v);
	e->setMeasurement(rel);
	e->setInformation(info);
	optimizer_.addEdge(e);

  pose_vertex_ids_.push_back(vid);
  last_raw_pose_ = raw_pose;
  marginals_valid_ = false;
  return vid;
}

void PoseGraph::addOdometryPrior(int pose_vertex_id, double x, double y, double yaw)
{
  if (params_.odom_prior_info <= 0.0) {
	return;
  }
  auto * e = new g2o::EdgeSE2Prior();
  e->setVertex(0, optimizer_.vertex(pose_vertex_id));
  e->setMeasurement(g2o::SE2(x, y, yaw));
  Eigen::Matrix3d info = Eigen::Matrix3d::Identity();
  info(0, 0) = params_.odom_prior_info;
  info(1, 1) = params_.odom_prior_info;
  info(2, 2) = params_.odom_prior_info;
  e->setInformation(info);
  optimizer_.addEdge(e);
  marginals_valid_ = false;
}

int PoseGraph::addLandmarkVertex(double x, double y)
{
  const int vid = next_vertex_id_++;
  auto * v = new g2o::VertexPointXY();
  v->setId(vid);
  v->setEstimate(Eigen::Vector2d(x, y));
  // Landmarken werden nicht fixiert: Das Gauge ist ueber die fixierte
  // erste Pose bereits bestimmt; hart fixierte Landmarken fuehrten mit
  // dem Sparse-Solver zu leeren Bloecken in der Faktorisierung.
  optimizer_.addVertex(v);
  marginals_valid_ = false;
  return vid;
}

void PoseGraph::addLandmarkObservation(
  int landmark_vertex_id, double rel_x, double rel_y)
{
  if (pose_vertex_ids_.empty()) {
	return;
  }
  addLandmarkObservation(pose_vertex_ids_.back(), landmark_vertex_id, rel_x, rel_y);
}

void PoseGraph::addLandmarkObservation(
  int pose_vertex_id, int landmark_vertex_id, double rel_x, double rel_y)
{
  const double range = std::hypot(rel_x, rel_y);
  const Eigen::Matrix2d new_info =
    params_.measurement_noise.covariance(range).inverse();
  const double info_scale = landmarkInfoScale(landmark_vertex_id);

  // Kanten-Fusion: Existiert von dieser Pose zu dieser Landmarke bereits
  // eine Kante, wird die neue Messung informationsgewichtet hineingemittelt
  // statt eine redundante Parallelkante anzulegen (identische Messungen
  // tragen keine neue Information, aber hunderte Parallelkanten lassen eine
  // Landmarke zum Super-Node werden, der die Optimierung dominiert).
  const auto key = std::make_pair(pose_vertex_id, landmark_vertex_id);
  if (const auto it = landmark_edge_lookup_.find(key);
    it != landmark_edge_lookup_.end()) {
    g2o::EdgeSE2PointXY * e = it->second;
    const Eigen::Matrix2d comb_info = e->information() + info_scale * new_info;
    const Eigen::Vector2d fused = comb_info.inverse() *
      (e->information() * e->measurement() +
       info_scale * new_info * Eigen::Vector2d(rel_x, rel_y));
    e->setMeasurement(fused);
    e->setInformation(comb_info);
    return;
  }

  auto * e = new g2o::EdgeSE2PointXY();
  e->setVertex(0, optimizer_.vertex(pose_vertex_id));
  e->setVertex(1, optimizer_.vertex(landmark_vertex_id));
  e->setMeasurement(Eigen::Vector2d(rel_x, rel_y));
  e->setInformation(info_scale * new_info);
  ++landmark_edge_count_[landmark_vertex_id];

  switch (params_.landmark_kernel) {
	case RobustKernel::HUBER: {
		auto rk = new g2o::RobustKernelHuber();
		rk->setDelta(params_.robust_delta);
		e->setRobustKernel(rk);
		break;
	  }
	case RobustKernel::DCS: {
		auto rk = new g2o::RobustKernelDCS();
		rk->setDelta(params_.robust_delta);
		e->setRobustKernel(rk);
		break;
	  }
	case RobustKernel::NONE:
	default:
	  break;
  }

  optimizer_.addEdge(e);
  landmark_edge_lookup_[key] = e;
}

bool PoseGraph::optimize()
{
  // Jede optimize()-Runde wird vorab validiert. Ein einziges NaN in einem
  // Schaetzwert, einer Messung, einer Information oder einem Residuum macht
  // die Hesse-Matrix unabhaengig von der Levenberg-Daempfung nicht-PD ->
  // Cholesky schlaegt bei JEDER Iteration fehl. Dann lieber sofort abbrechen.
  bool ok = true;
  auto fail = [&ok](const char * what, int id, double a, double b, double c) {
	std::fprintf(
	  stderr,
	  "[pose_graph] optimize aborted: %s (vertex/edge id=%d): "
	  "(%g, %g, %g)\n",
	  what, id, a, b, c);
	ok = false;
  };

  // Vertices: SE2-States (x, y, theta) und Landmark-States (x, y)
  for (const auto & elem : optimizer_.vertices()) {
	const int id = elem.first;
	if (const auto * v = dynamic_cast<const g2o::VertexSE2 *>(elem.second)) {
	  const g2o::SE2 est = v->estimate();
	  if (!std::isfinite(est[0]) || !std::isfinite(est[1]) ||
		!std::isfinite(est[2])) {
		fail("non-finite SE2 pose estimate", id, est[0], est[1], est[2]);
	  }
	} else if (const auto * v =
		dynamic_cast<const g2o::VertexPointXY *>(elem.second)) {
	  const Eigen::Vector2d est = v->estimate();
	  if (!std::isfinite(est.x()) || !std::isfinite(est.y())) {
		fail("non-finite landmark estimate", id, est.x(), est.y(), 0.0);
	  }
	}
  }

  // Edges: Messung, Information und Residuum (nach computeError())
  for (auto * e : optimizer_.edges()) {
	auto * edge = static_cast<g2o::OptimizableGraph::Edge *>(e);
	const int id = edge->internalId();

	if (auto * prior = dynamic_cast<g2o::EdgeSE2Prior *>(e)) {
	  const g2o::SE2 m = prior->measurement();
	  if (!std::isfinite(m[0]) || !std::isfinite(m[1]) || !std::isfinite(m[2])) {
		fail("non-finite SE2 prior measurement", id, m[0], m[1], m[2]);
	  }
	  continue;
	} else if (auto * se2 = dynamic_cast<g2o::EdgeSE2 *>(e)) {
	  const g2o::SE2 m = se2->measurement();
	  if (!std::isfinite(m[0]) || !std::isfinite(m[1]) ||
		!std::isfinite(m[2])) {
		fail("non-finite SE2 measurement", id, m[0], m[1], m[2]);
		continue;
	  }
	  if (!se2->information().allFinite()) {
		fail("non-finite SE2 information matrix", id,
		  se2->information()(0, 0), se2->information()(1, 1),
		  se2->information()(2, 2));
		continue;
	  }
	  se2->computeError();
	  const auto & err = se2->error();
	  if (!std::isfinite(err.x()) || !std::isfinite(err.y()) ||
		!std::isfinite(err.z())) {
		fail("non-finite SE2 residual", id, err.x(), err.y(), err.z());
	  }
	} else if (auto * lm = dynamic_cast<g2o::EdgeSE2PointXY *>(e)) {
	  const Eigen::Vector2d m = lm->measurement();
	  if (!std::isfinite(m.x()) || !std::isfinite(m.y())) {
		fail("non-finite landmark measurement", id, m.x(), m.y(), 0.0);
		continue;
	  }
	  if (!lm->information().allFinite()) {
		fail("non-finite landmark information matrix", id,
		  lm->information()(0, 0), lm->information()(1, 1), 0.0);
		continue;
	  }
	  lm->computeError();
	  const auto & err = lm->error();
	  if (!std::isfinite(err.x()) || !std::isfinite(err.y())) {
		fail("non-finite landmark residual", id, err.x(), err.y(), 0.0);
	  }
	}
  }

  if (!ok) {
	return false;
  }

  /* --- TEMP DEBUG: Landmark-Residuen und Konnektivitaet (nach Diagnose entfernen) ---
  std::fprintf(stderr, "[check] --- vor optimize: %zu vertices, %zu edges ---\n",
	  optimizer_.vertices().size(), optimizer_.edges().size());
  for (auto* e : optimizer_.edges()) {
	  if (auto* lm = dynamic_cast<g2o::EdgeSE2PointXY*>(e)) {
		  lm->computeError();
		  const auto* vp = static_cast<const g2o::VertexSE2*>(lm->vertex(0));
		  const auto* vl = static_cast<const g2o::VertexPointXY*>(lm->vertex(1));
		  std::fprintf(stderr,
			  "[check] edge id=%lld pose=%d lm=%d meas=(%.3f,%.3f) err=%.4f chi2=%.3f\n",
			  lm->internalId(), vp->id(), vl->id(),
			  lm->measurement().x(), lm->measurement().y(),
			  lm->error().norm(), lm->chi2());
	  }
  }
  for (const auto& elem : optimizer_.vertices()) {
	  if (auto* v = dynamic_cast<g2o::VertexPointXY*>(elem.second)) {
		  std::fprintf(stderr, "[check] lm vid=%d est=(%.3f,%.3f) edges=%zu\n",
			  v->id(), v->estimate().x(), v->estimate().y(), v->edges().size());
	  }
  }

  optimizer_.initializeOptimization();

  // TEMP DEBUG: Index-Mapping fuer debug.txt-Analyse (nach der Diagnose entfernen)
  for (const auto& elem : optimizer_.vertices()) {
	  auto* v = static_cast<g2o::OptimizableGraph::Vertex*>(elem.second);
	  std::fprintf(stderr, "[idx] vid=%d dim=%d hessianIndex=%d fixed=%d\n",
		  v->id(), v->dimension(), v->hessianIndex(), static_cast<int>(v->fixed()));
  }

  optimizer_.save("/tmp/fail_graph.g2o");   // TEMP DEBUG
  const int iters = optimizer_.optimize(params_.optimization_iterations);
  std::fprintf(stderr, "[check] optimize returned %d iters, chi2=%.3f\n",
	  iters, optimizer_.chi2());
  */// --- TEMP DEBUG ENDE ---

  optimizer_.initializeOptimization();
  optimizer_.optimize(params_.optimization_iterations);
  return true;
}

void PoseGraph::computeLandmarkMarginals()
{
  g2o::SparseOptimizer::VertexContainer vertices;
  for (const auto & elem : optimizer_.vertices()) {
	if (dynamic_cast<g2o::VertexPointXY *>(elem.second) != nullptr) {
	  vertices.push_back(static_cast<g2o::OptimizableGraph::Vertex *>(elem.second));
	}
  }
  // Die aktuelle Pose mit aufnehmen: Ihre Kovarianz geht in das
  // Assoziations-Gate ein (Loop Closure bei akkumulierter Drift).
  if (!pose_vertex_ids_.empty()) {
	if (auto * v = optimizer_.vertex(pose_vertex_ids_.back())) {
	  vertices.push_back(static_cast<g2o::OptimizableGraph::Vertex *>(v));
	}
  }
  if (vertices.empty()) {
	marginals_valid_ = false;
	return;
  }
  marginal_cov_.clear();
  marginals_valid_ = optimizer_.computeMarginals(marginal_cov_, vertices);
}

bool PoseGraph::latestPoseCovariance(Eigen::Matrix3d & cov) const
{
  if (!marginals_valid_ || pose_vertex_ids_.empty()) {
	return false;
  }
  // Neueste Pose MIT berechneter Marginale suchen: nach der letzten
  // Optimierung hinzugefuegte Posen haben noch keinen Marginal-Block. Die
  // Kovarianz der wenige Frames aelteren Pose ist fuer das Gate eine gute
  // (leicht optimistische) Naeherung.
  for (auto it = pose_vertex_ids_.rbegin(); it != pose_vertex_ids_.rend(); ++it) {
	const auto * v = dynamic_cast<const g2o::VertexSE2 *>(optimizer_.vertex(*it));
	if (!v) {
	  continue;
	}
	const int hidx = v->hessianIndex();
	if (hidx < 0) {
	  continue;
	}
	const auto * block = marginal_cov_.block(hidx, hidx);
	if (!block || block->rows() != 3 || block->cols() != 3) {
	  continue;
	}
	cov = *block;
	return true;
  }
  return false;
}

Eigen::Vector3d PoseGraph::poseEstimate(int pose_vertex_id) const
{
  const auto * v =
	dynamic_cast<const g2o::VertexSE2 *>(optimizer_.vertex(pose_vertex_id));
  if (!v) {
	return Eigen::Vector3d::Zero();
  }
  const g2o::SE2 & est = v->estimate();
  return Eigen::Vector3d(est[0], est[1], est[2]);
}

Eigen::Vector3d PoseGraph::latestPoseEstimate() const
{
  if (pose_vertex_ids_.empty()) {
	return Eigen::Vector3d::Zero();
  }
  return poseEstimate(pose_vertex_ids_.back());
}

Eigen::Vector2d PoseGraph::landmarkEstimate(int landmark_vertex_id) const
{
  const auto * v =
	dynamic_cast<const g2o::VertexPointXY *>(optimizer_.vertex(landmark_vertex_id));
  if (!v) {
	return Eigen::Vector2d::Zero();
  }
  return v->estimate();
}

bool PoseGraph::landmarkCovariance(int landmark_vertex_id, Eigen::Matrix2d & cov) const
{
  if (!marginals_valid_) {
	return false;
  }
  const auto * v =
	dynamic_cast<const g2o::VertexPointXY *>(optimizer_.vertex(landmark_vertex_id));
  if (!v) {
	return false;
  }
  const int hidx = v->hessianIndex();
  if (hidx < 0) {
	return false;
  }
  const auto * block = marginal_cov_.block(hidx, hidx);
  if (!block) {
	return false;
  }
  if (block->rows() != 2 || block->cols() != 2) {
	return false;
  }
  cov = *block;
  return true;
}

void PoseGraph::landmarkResidualStats(double & median, double & p95)
{
  std::vector<double> residuals;
  for (auto * e : optimizer_.edges()) {
    if (auto * lm = dynamic_cast<g2o::EdgeSE2PointXY *>(e)) {
      lm->computeError();
      residuals.push_back(lm->error().norm());
    }
  }
  if (residuals.empty()) {
    median = p95 = 0.0;
    return;
  }
  std::sort(residuals.begin(), residuals.end());
  median = residuals[residuals.size() / 2];
  p95 = residuals[std::min(
    residuals.size() - 1, static_cast<size_t>(0.95 * residuals.size()))];
}

double PoseGraph::landmarkInfoScale(int landmark_vertex_id) const
{
  const auto it = landmark_edge_count_.find(landmark_vertex_id);
  const int count = it == landmark_edge_count_.end() ? 0 : it->second;
  if (count >= params_.stabilization_updates) {
    return 1.0;
  }
  return params_.stabilization_info_scale;
}

bool PoseGraph::save(const std::string & filename) const
{
  return optimizer_.save(filename.c_str());
}

}  // namespace graph_slam
