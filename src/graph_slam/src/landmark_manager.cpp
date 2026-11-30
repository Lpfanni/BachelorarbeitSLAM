#include "graph_slam/landmark_manager.hpp"

#include <algorithm>
#include <cmath>

namespace graph_slam
{

LandmarkManager::LandmarkManager(const Params & params)
: params_(params)
{
}

LandmarkManager::AssociationResult LandmarkManager::processObservation(
  PoseGraph & graph,
  const Eigen::Vector3d & robot_pose,
  double rel_x, double rel_y,
  const std::string & cls,
  double now_s)
{
  AssociationResult result;

  // 1) Akzeptanzfilter im Roboterframe: nur physikalisch sinnvolle
  //    Messungen (Kamera-Sichtfeld/-Reichweite) erreichen den Graphen.
  if (rel_x < params_.filter_forward_min_m || rel_x > params_.filter_forward_max_m ||
	std::abs(rel_y) > params_.filter_lateral_max_abs_m) {
	return result;
  }
  const auto & pose_ids = graph.poseVertexIds();
  if (pose_ids.empty()) {
	return result;
  }
  const int cur_pose_id = pose_ids.back();

  // 2) Beobachtung in den Map-Frame heben (nur fuer Pending-Positionen;
  //    die Association selbst arbeitet im Roboterframe, siehe unten)
  const double cos_yaw = std::cos(robot_pose.z());
  const double sin_yaw = std::sin(robot_pose.z());
  Eigen::Vector2d obs;
  obs.x() = robot_pose.x() + cos_yaw * rel_x - sin_yaw * rel_y;
  obs.y() = robot_pose.y() + sin_yaw * rel_x + cos_yaw * rel_y;

  const double range = std::hypot(rel_x, rel_y);

  prunePending(now_s);

  // 3) Association auf bestaetigte Landmarken.
  //    Entscheidend: Die Assoziation vergleicht die Landmarke im
  //    ROBOTERFRAME mit der Messung - nicht im Map-Frame. Der Fehler
  //    |lm_rel - (rel_x, rel_y)| ist unabhaengig von der Map-Drift, weil
  //    beide Seiten mit derselben (driftenden) Pose transformiert werden.
  //    Bei einer Abzweigung liegt eine alte Landmarke im Roboterframe weit
  //    neben/hinter der Messung -> kein Match -> kein Phantom-Attraktor.
  const Eigen::Vector2d meas(rel_x, rel_y);
  int best_idx = -1;
  double best_err = params_.association_gate_m;
  for (size_t i = 0; i < landmarks_.size(); ++i) {
	if (cls != "unknown" && landmarks_[i].cls != cls) {
	  continue;
	}
	// Landmarke in den Roboterframe zurueckrechnen und DIREKT mit der
	// Messung vergleichen (drift-unabhaengig, weil beide Seiten dieselbe
	// Pose verwenden).
	const double dx = landmarks_[i].position.x() - robot_pose.x();
	const double dy = landmarks_[i].position.y() - robot_pose.y();
	const double lm_rel_x = cos_yaw * dx + sin_yaw * dy;   // R(-yaw)
	const double lm_rel_y = -sin_yaw * dx + cos_yaw * dy;
	const double err =
	  std::hypot(lm_rel_x - rel_x, lm_rel_y - rel_y);
	if (err < best_err) {
	  best_err = err;
	  best_idx = static_cast<int>(i);
	}
  }

  if (best_idx >= 0) {
	auto & lm = landmarks_[best_idx];

	// Loop closure: Wiederbeobachtung einer bekannten Landmarke nach
	// laengerer Abwesenheit (ersetzt die alte count==5-Heuristik, die fuer
	// jede neue Landmarke einmal feuerte)
	if (lm.count >= static_cast<size_t>(params_.min_observations_for_loop) &&
	  now_s - lm.last_seen_s > params_.loop_min_gap_s) {
	  result.loop_closure = true;
	}
	lm.last_seen_s = now_s;
	++lm.count;

	// Kante nur bis zur fernen Kantenreichweite; darueber nur Assoziation.
	// Zusaetzlich Tote Zone: nur eine neue Kante, wenn sich die Pose seit
	// der letzten Kante dieser Landmarke genug bewegt/gedreht hat -
	// identische Messungen tragen keine neue Information, aber hunderte
	// Parallelkanten lassen eine Landmarke die Optimierung dominieren.
	if (range <= params_.far_range_m) {
	  const double dtrans =
		std::hypot(robot_pose.x() - lm.last_edge_pose.x(),
		  robot_pose.y() - lm.last_edge_pose.y());
	  double drot = robot_pose.z() - lm.last_edge_pose.z();
	  drot = std::atan2(std::sin(drot), std::cos(drot));
	  if (!lm.has_edge ||
		dtrans >= params_.edge_min_translation_m ||
		std::abs(drot) >= params_.edge_min_rotation_rad) {
		graph.addLandmarkObservation(lm.vertex_id, rel_x, rel_y);
		lm.last_edge_pose = robot_pose;
		lm.has_edge = true;
	  }
	}
	result.landmark_index = best_idx;
	return result;
  }

  // 4) Kein Match: Pending-Kandidaten (klassenrein) pruefen
  for (size_t i = 0; i < pending_.size(); ++i) {
	auto & cand = pending_[i];
	if (cand.cls != cls) {
	  continue;
	}
	if ((cand.position - obs).norm() > params_.pending_confirm_radius_m) {
	  continue;
	}

	// Laufender Mittelwert; kantenfaehige Messung (innerhalb der Kanten-
	// Reichweite) samt Pose fuer die spaeteren Kanten merken
	cand.position =
	  (cand.position * static_cast<double>(cand.count) + obs) /
	  static_cast<double>(cand.count + 1);
	++cand.count;
	cand.last_seen_s = now_s;
	if (range <= params_.far_range_m) {
	  cand.pose_vertex_ids.push_back(cur_pose_id);
	  cand.rel_measurements.emplace_back(rel_x, rel_y);
	}

	if (cand.count < params_.min_observations_to_confirm) {
	  return result;
	}

	// Kein Confirm-Merge mehr: der Merge war die Quelle der Phantom-
	// Attraktoren (ein falscher Merge bindet hunderte Messungen und zieht
	// den Graphen kaputt). Die drift-unabhaengige Roboterframe-Assoziation
	// verhindert Attraktoren ohne Merge; Duplikate bei grosser Drift sind
	// der kleinere Fehler und werden vom Optimierer sauber getrennt.

	// Ohne kantenfaehige Messung keinen isolierten Vertex erzeugen
	if (cand.pose_vertex_ids.empty()) {
	  pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(i));
	  return result;
	}

	// Bestaetigung: Vertex anlegen und alle gesammelten Messungen als Kanten
	// zu ihren jeweiligen Posen einfuegen
	const int vid = graph.addLandmarkVertex(cand.position.x(), cand.position.y());
	for (size_t k = 0; k < cand.pose_vertex_ids.size(); ++k) {
	  graph.addLandmarkObservation(
		cand.pose_vertex_ids[k], vid,
		cand.rel_measurements[k].x(), cand.rel_measurements[k].y());
	}
	landmarks_.push_back(
	  Landmark{vid, cand.position, cand.cls, static_cast<size_t>(cand.count),
		now_s});
	pending_.erase(pending_.begin() + static_cast<std::ptrdiff_t>(i));
	result.landmark_index = static_cast<int>(landmarks_.size()) - 1;
	result.is_new = true;
	return result;
  }

  // 5) Jenseits der fernen Reichweite: nur Assoziation, keine Erzeugung
  if (range > params_.far_range_m) {
    return result;
  }

  // 6) Duplikat-Unterdrueckung: kein neuer Kandidat unmittelbar neben
  //    einer bestehenden Landmarke (klassenuebergreifend)
  for (const auto & lm : landmarks_) {
    if ((lm.position - obs).norm() <= params_.duplicate_suppression_m) {
      return result;
    }
  }

  // 7) Ganz neu: Pending-Kandidat anlegen (unknown erzeugt nichts)
  if (cls != "unknown") {
	PendingCandidate cand;
	cand.position = obs;
	cand.cls = cls;
	cand.count = 1;
	cand.last_seen_s = now_s;
	if (range <= params_.far_range_m) {
	  cand.pose_vertex_ids.push_back(cur_pose_id);
	  cand.rel_measurements.emplace_back(rel_x, rel_y);
	}
	pending_.push_back(std::move(cand));
  }
  return result;
}

bool LandmarkManager::processFrame(
  PoseGraph & graph,
  const Eigen::Vector3d & robot_pose,
  const std::vector<ConeTracker::Observation> & observations,
  double now_s)
{
  const auto & pose_ids = graph.poseVertexIds();
  if (pose_ids.empty()) {
	return false;
  }
  const double cos_yaw = std::cos(robot_pose.z());
  const double sin_yaw = std::sin(robot_pose.z());

  // 1) Akzeptanzfilter + in den Map-Frame heben (fuer Pending/Creation)
  struct Meas
  {
	Eigen::Vector2d rel;   // Roboterframe
	Eigen::Vector2d map;   // Map-Frame
	std::string cls;
	double range;
  };
  std::vector<Meas> meas;
  for (const auto & ob : observations) {
	if (ob.x < params_.filter_forward_min_m || ob.x > params_.filter_forward_max_m ||
	  std::abs(ob.y) > params_.filter_lateral_max_abs_m) {
	  continue;
	}
	Meas m;
	m.rel = Eigen::Vector2d(ob.x, ob.y);
	m.map = Eigen::Vector2d(
	  robot_pose.x() + cos_yaw * ob.x - sin_yaw * ob.y,
	  robot_pose.y() + sin_yaw * ob.x + cos_yaw * ob.y);
	m.cls = ob.cls;
	m.range = m.rel.norm();
	meas.push_back(std::move(m));
  }

  // 2) Kandidatenpaare (Messung, Landmarke) im ROBOTERFRAME bewerten.
  //    Mahalanobis, sobald Marginalen verfuegbar sind (anisotrope Mess- +
  //    Landmarke- + Pose-Kovarianz inkl. Yaw-Hebel), sonst Euklid-Fallback.
  Eigen::Matrix3d pose_cov;
  const bool have_pose_cov = graph.latestPoseCovariance(pose_cov);
  Eigen::Matrix2d pose_xy_cov = Eigen::Matrix2d::Zero();
  if (have_pose_cov) {
	pose_xy_cov = pose_cov.topLeftCorner<2, 2>();
  }
  const double sig_yaw2 = have_pose_cov ? std::max(0.0, pose_cov(2, 2)) : 0.0;
  Eigen::Matrix2d r_neg;
  r_neg << cos_yaw, sin_yaw, -sin_yaw, cos_yaw;  // R(-yaw)

  struct Cand
  {
	double score;
	size_t meas_idx;
	size_t lm_idx;
  };
  std::vector<Cand> cands;
  for (size_t j = 0; j < meas.size(); ++j) {
	const Eigen::Matrix2d meas_cov =
	  params_.measurement_noise.covariance(meas[j].range);
	for (size_t i = 0; i < landmarks_.size(); ++i) {
	  if (meas[j].cls != "unknown" && landmarks_[i].cls != meas[j].cls) {
		continue;
	  }
	  const double dx = landmarks_[i].position.x() - robot_pose.x();
	  const double dy = landmarks_[i].position.y() - robot_pose.y();
	  const double lm_rel_x = cos_yaw * dx + sin_yaw * dy;
	  const double lm_rel_y = -sin_yaw * dx + cos_yaw * dy;
	  const Eigen::Vector2d r(lm_rel_x - meas[j].rel.x(),
		lm_rel_y - meas[j].rel.y());
	  const double err = r.norm();

	  Eigen::Matrix2d lm_cov;
	  const bool have_lm_cov =
		graph.landmarkCovariance(landmarks_[i].vertex_id, lm_cov) &&
		lm_cov.allFinite();

	  bool accept;
	  double score;
	  if (have_pose_cov && have_lm_cov) {
		// Innovationskovarianz im Roboterframe:
		//   S = R(-yaw)*Sigma_lm*R(yaw) + Sigma_mess + R(-yaw)*Sigma_xy*R(yaw)
		//       + sig_yaw^2 * J_theta J_theta^T,  J_theta = (lm_rel_y, -lm_rel_x)
		Eigen::Matrix2d s = r_neg * lm_cov * r_neg.transpose() + meas_cov +
		  r_neg * pose_xy_cov * r_neg.transpose();
		const Eigen::Vector2d jt(lm_rel_y, -lm_rel_x);
		s += sig_yaw2 * (jt * jt.transpose());
		const double det = s(0, 0) * s(1, 1) - s(0, 1) * s(1, 0);
		if (det > 1e-12) {
		  const double d2 = r.transpose() * s.inverse() * r;
		  accept = std::isfinite(d2) && d2 >= 0.0 &&
			d2 < params_.mahalanobis_gate;
		  score = d2;
		} else {
		  accept = err < params_.association_gate_m;
		  score = err;
		}
	  } else {
		accept = err < params_.association_gate_m;
		score = err;
	  }
	  if (accept) {
		cands.push_back({score, j, i});
	  }
	}
  }
  std::sort(cands.begin(), cands.end(),
	[](const Cand & a, const Cand & b) { return a.score < b.score; });

  // 3) Greedy gegenseitige 1:1-Zuordnung (jede Landmarke/Messung max 1x)
  std::vector<bool> lm_used(landmarks_.size(), false);
  std::vector<bool> meas_used(meas.size(), false);
  bool loop_closure = false;
  for (const auto & c : cands) {
	if (lm_used[c.lm_idx] || meas_used[c.meas_idx]) {
	  continue;
	}
	lm_used[c.lm_idx] = true;
	meas_used[c.meas_idx] = true;
	auto & lm = landmarks_[c.lm_idx];
	const auto & m = meas[c.meas_idx];

	if (lm.count >= static_cast<size_t>(params_.min_observations_for_loop) &&
	  now_s - lm.last_seen_s > params_.loop_min_gap_s) {
	  loop_closure = true;
	}
	lm.last_seen_s = now_s;
	++lm.count;

	// Kante: Farb-Range-Cap + Tote Zone
	if (m.range <= params_.far_range_m) {
	  const double dtrans = std::hypot(
		robot_pose.x() - lm.last_edge_pose.x(),
		robot_pose.y() - lm.last_edge_pose.y());
	  double drot = robot_pose.z() - lm.last_edge_pose.z();
	  drot = std::atan2(std::sin(drot), std::cos(drot));
	  if (!lm.has_edge || dtrans >= params_.edge_min_translation_m ||
		std::abs(drot) >= params_.edge_min_rotation_rad) {
		graph.addLandmarkObservation(lm.vertex_id, m.rel.x(), m.rel.y());
		lm.last_edge_pose = robot_pose;
		lm.has_edge = true;
	  }
	}
  }

  // 4) Nicht zugeordnete Messungen -> Pending/Neuanlage (wie bisher)
  for (size_t j = 0; j < meas.size(); ++j) {
	if (meas_used[j]) {
	  continue;
	}
	const auto & m = meas[j];
	processObservation(graph, robot_pose, m.rel.x(), m.rel.y(), m.cls, now_s);
  }
  return loop_closure;
}

void LandmarkManager::prunePending(double now_s)
{
  pending_.erase(
	std::remove_if(pending_.begin(), pending_.end(),
	  [&](const PendingCandidate & cand) {
		return now_s - cand.last_seen_s > params_.pending_max_age_s;
	  }),
	pending_.end());
}

void LandmarkManager::syncFromGraph(const PoseGraph & graph)
{
  for (auto & lm : landmarks_) {
	lm.position = graph.landmarkEstimate(lm.vertex_id);
  }
}

}  // namespace graph_slam
