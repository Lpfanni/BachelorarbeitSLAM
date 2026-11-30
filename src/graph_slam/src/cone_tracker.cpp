#include "graph_slam/cone_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace graph_slam
{

ConeTracker::ConeTracker(const Params & params)
: params_(params)
{
}

bool ConeTracker::colorsCompatible(const std::string & a, const std::string & b)
{
  return a == b || a == "unknown" || b == "unknown";
}

void ConeTracker::update(
  const std::vector<Observation> & observations,
  const Eigen::Vector3d & rel_motion, double dt)
{
  // 1) Ego-motion compensation: a static world point moves in the robot
  //    frame by the inverse of the robot motion.
  const double c = std::cos(-rel_motion.z());
  const double s = std::sin(-rel_motion.z());
  Eigen::Matrix2d r_inv;
  r_inv << c, -s, s, c;
  const Eigen::Vector2d t(rel_motion.x(), rel_motion.y());
  for (auto & tr : tracks_) {
	tr.pos = r_inv * (tr.pos - t);
	tr.cov = r_inv * tr.cov * r_inv.transpose();
	tr.cov += (params_.process_noise * std::max(dt, 0.0)) *
	  Eigen::Matrix2d::Identity();
	tr.updated = false;
  }

  // 2) Greedy one-to-one association (gate + class-compatible)
  struct Cand
  {
	double d;
	size_t track;
	size_t obs;
  };
  std::vector<Cand> cands;
  for (size_t i = 0; i < tracks_.size(); ++i) {
	for (size_t j = 0; j < observations.size(); ++j) {
	  if (!colorsCompatible(tracks_[i].cls, observations[j].cls)) {
		continue;
	  }
	  const double d =
		(tracks_[i].pos - Eigen::Vector2d(observations[j].x, observations[j].y))
		.norm();
	  if (d <= params_.association_gate_m) {
		cands.push_back({d, i, j});
	  }
	}
  }
  std::sort(cands.begin(), cands.end(),
	[](const Cand & a, const Cand & b) { return a.d < b.d; });
  std::vector<bool> track_used(tracks_.size(), false);
  std::vector<bool> obs_used(observations.size(), false);

  // 3) 2D Kalman update of matched tracks
  const double r2 =
	params_.measurement_noise * params_.measurement_noise;
  for (const auto & cand : cands) {
	if (track_used[cand.track] || obs_used[cand.obs]) {
	  continue;
	}
	track_used[cand.track] = obs_used[cand.obs] = true;
	auto & tr = tracks_[cand.track];
	const auto & ob = observations[cand.obs];
	const Eigen::Matrix2d s_mat =
	  tr.cov + r2 * Eigen::Matrix2d::Identity();
	const Eigen::Matrix2d k = tr.cov * s_mat.inverse();
	tr.pos += k * (Eigen::Vector2d(ob.x, ob.y) - tr.pos);
	tr.cov = (Eigen::Matrix2d::Identity() - k) * tr.cov;
	tr.confidence = 0.7 * tr.confidence + 0.3;
	if (tr.cls == "unknown" && ob.cls != "unknown") {
	  tr.cls = ob.cls;
	}
	// Die Messung, die in den Graphen geht, ist die aktuelle Rohdetektion -
	// nicht die hinkende Kalman-Position (der Track glaetttet und erzeugt
	// sonst einen systematischen Lag entlang der Fahrt, ~0.18 m median).
	tr.last_meas = Eigen::Vector2d(ob.x, ob.y);
	++tr.seen;
	tr.missed = 0;
	tr.updated = true;
  }

  // 4) Unmatched tracks age out; unmatched detections start new tracks
  for (size_t i = 0; i < tracks_.size(); ++i) {
	if (!track_used[i]) {
	  ++tracks_[i].missed;
	}
  }
  tracks_.erase(
	std::remove_if(tracks_.begin(), tracks_.end(),
	  [&](const Track & tr) { return tr.missed > params_.max_missed; }),
	tracks_.end());

  for (size_t j = 0; j < observations.size(); ++j) {
	if (obs_used[j]) {
	  continue;
	}
	Track tr;
	tr.id = next_track_id_++;
	tr.pos = Eigen::Vector2d(observations[j].x, observations[j].y);
	tr.cov = r2 * 4.0 * Eigen::Matrix2d::Identity();
	tr.cls = observations[j].cls;
	tr.confidence = 0.3;
	tr.seen = 1;
	tr.missed = 0;
	tr.updated = true;
	tr.last_meas = Eigen::Vector2d(observations[j].x, observations[j].y);
	tracks_.push_back(std::move(tr));
  }

  // 5) Merge duplicate tracks (same physical cone split by a noise outlier)
  mergeTracks();
}

void ConeTracker::mergeTracks()
{
  bool merged = true;
  while (merged) {
	merged = false;
	for (size_t i = 0; i < tracks_.size() && !merged; ++i) {
	  for (size_t j = i + 1; j < tracks_.size(); ++j) {
		auto & a = tracks_[i];
		auto & b = tracks_[j];
		if (!colorsCompatible(a.cls, b.cls)) {
		  continue;
		}
		if ((a.pos - b.pos).norm() > params_.merge_distance_m) {
		  continue;
		}
		// Keep the more established track
		const size_t keep_idx = a.seen >= b.seen ? i : j;
		const size_t drop_idx = a.seen >= b.seen ? j : i;
		Track & keep = tracks_[keep_idx];
		const Track & drop = tracks_[drop_idx];
		keep.pos = 0.5 * (keep.pos + drop.pos);
		keep.cov = keep.cov.cwiseMin(drop.cov);
		keep.confidence = std::max(keep.confidence, drop.confidence);
		if (keep.cls == "unknown" && drop.cls != "unknown") {
		  keep.cls = drop.cls;
		}
		keep.seen = std::max(keep.seen, drop.seen);
		keep.missed = std::min(keep.missed, drop.missed);
		keep.updated = keep.updated || drop.updated;
		tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(drop_idx));
		merged = true;
		break;
	  }
	}
  }
}

std::vector<ConeTracker::TrackedCone> ConeTracker::confirmedCurrent() const
{
  std::vector<TrackedCone> out;
  for (const auto & tr : tracks_) {
	if (tr.seen >= params_.min_seen && tr.updated) {
	  // Rohmessung des aktuellen Frames ausgeben (kein Kalman-Lag)
	  out.push_back(
		TrackedCone{tr.id, tr.last_meas.x(), tr.last_meas.y(), tr.cls,
		  tr.confidence, tr.seen});
	}
  }
  return out;
}

}  // namespace graph_slam
