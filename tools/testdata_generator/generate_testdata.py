#!/usr/bin/env python3
"""Generates ground-truth test data for graph SLAM from a track YAML file.

Reads a track definition (cone positions, e.g. data/testdata/skidpad.yaml),
derives a closed-loop centerline path (figure-8 through both skidpad circles
plus the start/finish straight) and produces CSV files:

  - cones_gt.csv              cone_id, x, y, z, class
  - odometry_gt.csv           timestamp_s, x, y, z, qx, qy, qz, qw, vx, yaw_rate
  - cone_observations_gt.csv  timestamp_s, cone_id, class, u_px, v_px,
							  distance_m, bearing_rad, x_rel, y_rel

Additionally writes verification PNG plots to <out_dir>/plots/.

This tool is independent of the ROS build; it only requires numpy, pyyaml and
matplotlib (see requirements.txt).
"""

import argparse
import csv
import math
import os
import sys

import numpy as np
import yaml


# ----------------------------------------------------------------------------
# Track loading
# ----------------------------------------------------------------------------

VISIBLE_CLASSES = ("orange", "blue", "yellow")

CLASS_IDS = {
	"orange": 0,
	"blue": 1,
	"yellow": 2,
	"invisible": 3,
	"timekeeping": 4,
	"unknown": 5,
}


def load_track(track_file):
	"""Load cone positions from a track YAML file.

	Returns a list of dicts: {id, x, y, z, cls}.
	Only visible cone classes are kept.
	"""
	with open(track_file, "r", encoding="utf-8") as f:
		data = yaml.safe_load(f)

	track = data.get("track", data)
	cones = []
	cone_id = 0
	for side in ("left", "right"):
		for entry in track.get(side, []):
			cls = entry.get("class", "unknown")
			if cls not in VISIBLE_CLASSES:
				continue
			pos = entry["position"]
			cones.append(
				{
					"id": cone_id,
					"x": float(pos[0]),
					"y": float(pos[1]),
					"z": float(pos[2]) if len(pos) > 2 else 0.0,
					"cls": cls,
				}
			)
			cone_id += 1
	if not cones:
		raise ValueError(f"No visible cones found in {track_file}")
	return cones


# ----------------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------------


def fit_circle(points):
	"""Least-squares circle fit (algebraic, Kasa method).

	points: (N, 2) array. Returns (cx, cy, r).
	"""
	x = points[:, 0]
	y = points[:, 1]
	a_mat = np.column_stack([x, y, np.ones_like(x)])
	b_vec = x ** 2 + y ** 2
	sol, *_ = np.linalg.lstsq(a_mat, b_vec, rcond=None)
	cx, cy = sol[0] / 2.0, sol[1] / 2.0
	r = math.sqrt(sol[2] + cx ** 2 + cy ** 2)
	return cx, cy, r


def detect_circles(cones):
	"""Detect the left and right skidpad circles from the cone cloud.

	Uses the skidpad class convention instead of a fragile centroid split:
	  - left circle : yellow = outer ring, blue = inner ring
	  - right circle: blue   = outer ring, yellow = inner ring
	Orange cones (entry straight + big center cones) are excluded
	entirely; cones with |x| <= 2.5 (crossover cones at x=±1.65, center
	cones at x=±2) stay out as well. Each ring is fitted separately with
	the Kasa method.

	Returns dict: {"left": (cx, cy, r_mid), "right": (cx, cy, r_mid)}.
	"""
	# (outer class, inner class) per side, per skidpad convention
	class_map = {"left": ("yellow", "blue"), "right": ("blue", "yellow")}
	result = {}
	for side in ("left", "right"):
		outer_cls, inner_cls = class_map[side]
		sign = -1.0 if side == "left" else 1.0

		def ring_points(cls):
			return np.array(
				[[c["x"], c["y"]] for c in cones
				 if c["cls"] == cls and c["x"] * sign > 2.5])

		outer = ring_points(outer_cls)
		inner = ring_points(inner_cls)
		if len(outer) < 3 or len(inner) < 3:
			raise ValueError(
				f"Not enough {side} ring cones "
				f"(outer={len(outer)}, inner={len(inner)})")

		# Separate stable fit per ring
		cx_o, cy_o, r_o = fit_circle(outer)
		cx_i, cy_i, r_i = fit_circle(inner)
		cx = 0.5 * (cx_i + cx_o)
		cy = 0.5 * (cy_i + cy_o)
		r_mid = 0.5 * (r_i + r_o)

		# --- validation ---------------------------------------------------
		center_dist = math.hypot(cx_i - cx_o, cy_i - cy_o)
		if center_dist > 0.5:
			print(f"[warn] {side}: ring centers {center_dist:.3f} m apart "
				  f"(({cx_i:.3f}, {cy_i:.3f}) vs ({cx_o:.3f}, {cy_o:.3f}))",
				  file=sys.stderr)
		ring_width = abs(r_o - r_i)
		if not (2.5 <= ring_width <= 4.5):
			print(f"[warn] {side}: ring width {ring_width:.3f} m outside "
				  "[2.5, 4.5] m (expected ~3.3 m)", file=sys.stderr)

		result[side] = (cx, cy, r_mid)
		print(
			f"[detect] {side} circle: center=({cx:.3f}, {cy:.3f}), "
			f"r_inner={r_i:.3f}, r_outer={r_o:.3f}, r_mid={r_mid:.3f}"
		)
	return result


def build_centerline(circles, laps, straight_x=0.0):
	"""Build a closed figure-8 centerline path.

	Skidpad geometry: the entry straight (x = straight_x) is *tangential* to
	both circles (distance from circle center to the straight == radius). The
	two circles touch the straight at its lower end and meet each other at
	the crossover point midway between the centers.

	Path sequence (closed loop):
	  1. Straight up along x = straight_x (run-up below the circles)
	  2. Full left circle (clockwise), entering/exiting at the tangent point
	  3. Short connector from left tangent point to the crossover
	  4. Full right circle (counter-clockwise)
	  5. Connector back to the right tangent point
	  6. Straight back down to the start

	Returns (N, 2) array of waypoints, first point == last point.
	"""
	cl = circles["left"]   # (cx, cy, r_mid)
	cr = circles["right"]

	n_arc = 360  # samples per full circle
	n_conn = 30  # samples per connector

	waypoints = []

	def circle_points(side_c, start_angle, direction):
		"""Sample a full circle starting at start_angle."""
		cx, cyc, rc = side_c
		pts = []
		for i in range(n_arc + 1):
			th = start_angle + direction * 2.0 * math.pi * i / n_arc
			pts.append((cx + rc * math.cos(th), cyc + rc * math.sin(th)))
		return pts

	# Tangent points: closest point on each circle to the straight line.
	# For the left circle (cx < straight_x): tangent at angle 0 (rightmost).
	# For the right circle (cx > straight_x): tangent at angle pi (leftmost).
	left_entry = (cl[0] + cl[2], cl[1])    # rightmost point of left circle
	right_entry = (cr[0] - cr[2], cr[1])   # leftmost point of right circle

	# Validate: skidpad geometry has the straight tangential to both circles.
	tol = 0.5  # m
	if abs(left_entry[0] - straight_x) > tol or \
	   abs(right_entry[0] - straight_x) > tol:
		print("[warn] straight is not tangential to both circles "
			  f"(left tangent x={left_entry[0]:.3f}, "
			  f"right tangent x={right_entry[0]:.3f}, "
			  f"straight x={straight_x:.3f}); connectors will be longer",
			  file=sys.stderr)

	# Crossover: midpoint between the two tangent points (on the straight).
	crossover = (0.5 * (left_entry[0] + right_entry[0]),
				 0.5 * (left_entry[1] + right_entry[1]))

	# Start point: a few meters below the tangent points on the straight.
	y_start = left_entry[1]
	y_runup = y_start - 5.0

	# 1) Straight up
	#for i in range(n_conn):
		#y = y_runup + (y_start - y_runup) * i / n_conn
		#waypoints.append((straight_x, y))

	# 2) Left circle, clockwise (direction = -1), starting at angle 0
	#    (rightmost = tangent point).
	waypoints.extend(circle_points(cl, 0.0, -1.0))

	# 3) Connector: left tangent -> crossover
	for i in range(1, n_conn + 1):
		f = i / n_conn
		waypoints.append((
			left_entry[0] + f * (crossover[0] - left_entry[0]),
			left_entry[1] + f * (crossover[1] - left_entry[1])))

	# 4) Right circle, counter-clockwise (direction = +1), start at angle pi
	#    (leftmost = tangent point). We arrive from the crossover side, so
	#    begin at the angle pointing toward the crossover.
	theta_r = math.atan2(crossover[1] - cr[1], crossover[0] - cr[0])
	waypoints.extend(circle_points(cr, theta_r, 1.0))

	# 5) Connector: right tangent -> back onto the straight
	#    (right_entry is where the circle ends after a full loop)
	for i in range(1, n_conn + 1):
		f = i / n_conn
		waypoints.append((
			right_entry[0] + f * (straight_x - right_entry[0]),
			right_entry[1] + f * (y_start - right_entry[1])))

	# 6) Straight back down to start
	#for i in range(1, n_conn + 1):
		#y = y_start + (y_runup - y_start) * i / n_conn
		#waypoints.append((straight_x, y))
	for i in range(1, laps):
		waypoints.extend(waypoints)  # repeat the loop for additional laps
	pts = np.array(waypoints)
	return pts


# ----------------------------------------------------------------------------
# Trajectory generation
# ----------------------------------------------------------------------------


def generate_trajectory(path_points, speed_mps, rate_hz):
	"""Resample a polyline to a constant-speed, constant-rate trajectory.

	Returns array of dicts with t, x, y, yaw, vx, yaw_rate.
	"""
	# Cumulative arc length
	diffs = np.diff(path_points, axis=0)
	seg_len = np.linalg.norm(diffs, axis=1)
	seg_len[seg_len < 1e-9] = 1e-9
	cum = np.concatenate([[0.0], np.cumsum(seg_len)])
	total_length = cum[-1]

	dt = 1.0 / rate_hz
	duration = total_length / speed_mps
	n_steps = int(duration * rate_hz) + 1

	# Target arc positions
	s_targets = np.minimum(np.arange(n_steps) * speed_mps * dt, total_length)

	# Interpolate x, y over arc length
	xs = np.interp(s_targets, cum, path_points[:, 0])
	ys = np.interp(s_targets, cum, path_points[:, 1])

	# Yaw from finite differences
	dx = np.gradient(xs)
	dy = np.gradient(ys)
	yaws = np.arctan2(dy, dx)

	# Yaw rate (unwrapped)
	yaw_unwrapped = np.unwrap(yaws)
	yaw_rates = np.gradient(yaw_unwrapped, dt)

	traj = []
	for i in range(n_steps):
		traj.append(
			{
				"t": i * dt,
				"x": xs[i],
				"y": ys[i],
				"yaw": yaws[i],
				"vx": speed_mps,
				"yaw_rate": yaw_rates[i],
			}
		)
	return traj


# ----------------------------------------------------------------------------
# Cone observations
# ----------------------------------------------------------------------------


def generate_observations(traj, cones, sensor_range, fov_half_rad,
						  img_width, img_height, focal_px):
	"""For each trajectory pose, find visible cones and project them.

	Returns list of dicts with observation fields.
	"""
	cone_xy = np.array([[c["x"], c["y"]] for c in cones])
	observations = []
	for pose in traj:
		dx = cone_xy[:, 0] - pose["x"]
		dy = cone_xy[:, 1] - pose["y"]
		dist = np.hypot(dx, dy)
		bearing = np.arctan2(dy, dx) - pose["yaw"]
		bearing = (bearing + math.pi) % (2.0 * math.pi) - math.pi

		visible = (dist <= sensor_range) & (np.abs(bearing) <= fov_half_rad)
		for idx in np.nonzero(visible)[0]:
			d = dist[idx]
			b = bearing[idx]
			# Relative position in the vehicle frame (x forward, y left)
			x_rel = d * math.cos(b)
			y_rel = d * math.sin(b)
			# Pinhole projection: u = fx * (y_rel / x_rel) flipped to image
			# Camera looks along +x of the vehicle; image x right = -y_rel.
			if x_rel < 1e-3:
				continue
			u = img_width / 2.0 - focal_px * (y_rel / x_rel)
			v = img_height / 2.0  # flat ground plane -> horizon line
			if not (0.0 <= u < img_width):
				continue
			observations.append(
				{
					"t": pose["t"],
					"cone_id": cones[idx]["id"],
					"cls": cones[idx]["cls"],
					"u": u,
					"v": v,
					"distance": d,
					"bearing": b,
					"x_rel": x_rel,
					"y_rel": y_rel,
				}
			)
	return observations


# ----------------------------------------------------------------------------
# CSV export
# ----------------------------------------------------------------------------


def yaw_to_quaternion(yaw):
	return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def write_cones_csv(path, cones):
	with open(path, "w", newline="", encoding="utf-8") as f:
		w = csv.writer(f)
		w.writerow(["cone_id", "x", "y", "z", "class"])
		for c in cones:
			w.writerow([c["id"], f"{c['x']:.6f}", f"{c['y']:.6f}",
						f"{c['z']:.6f}", c["cls"]])


def write_odometry_csv(path, traj):
	with open(path, "w", newline="", encoding="utf-8") as f:
		w = csv.writer(f)
		w.writerow(["timestamp_s", "x", "y", "z",
					"qx", "qy", "qz", "qw", "vx", "yaw_rate"])
		for p in traj:
			qx, qy, qz, qw = yaw_to_quaternion(p["yaw"])
			w.writerow([f"{p['t']:.6f}", f"{p['x']:.6f}", f"{p['y']:.6f}",
						"0.000000", f"{qx:.8f}", f"{qy:.8f}",
						f"{qz:.8f}", f"{qw:.8f}",
						f"{p['vx']:.6f}", f"{p['yaw_rate']:.6f}"])


def write_observations_csv(path, observations):
	with open(path, "w", newline="", encoding="utf-8") as f:
		w = csv.writer(f)
		w.writerow(["timestamp_s", "cone_id", "class", "u_px", "v_px",
					"distance_m", "bearing_rad", "x_rel", "y_rel"])
		for o in observations:
			w.writerow([f"{o['t']:.6f}", o["cone_id"], o["cls"],
						f"{o['u']:.2f}", f"{o['v']:.2f}",
						f"{o['distance']:.4f}", f"{o['bearing']:.6f}",
						f"{o['x_rel']:.4f}", f"{o['y_rel']:.4f}"])


# ----------------------------------------------------------------------------
# Plots
# ----------------------------------------------------------------------------


def plot_track_and_path(cones, path, traj, out_file):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt

	color_map = {"orange": "tab:orange", "blue": "tab:blue",
				 "yellow": "gold"}

	fig, ax = plt.subplots(figsize=(10, 10))
	for cls in VISIBLE_CLASSES:
		pts = [(c["x"], c["y"]) for c in cones if c["cls"] == cls]
		if pts:
			xs, ys = zip(*pts)
			ax.scatter(xs, ys, s=25, c=color_map[cls], label=f"cone {cls}",
					   edgecolors="k", linewidths=0.4, zorder=3)
	ax.plot(path[:, 0], path[:, 1], "g-", linewidth=1.0, alpha=0.7,
			label="centerline", zorder=2)
	tx = [p["x"] for p in traj]
	ty = [p["y"] for p in traj]
	ax.plot(tx, ty, "r-", linewidth=1.2, label="trajectory", zorder=4)
	ax.plot(tx[0], ty[0], "ks", markersize=8, label="start")
	ax.set_xlabel("x [m]")
	ax.set_ylabel("y [m]")
	ax.set_title("Ground-truth track, centerline and trajectory")
	ax.set_aspect("equal")
	ax.legend(loc="upper right", fontsize=8)
	ax.grid(True, alpha=0.3)
	fig.tight_layout()
	fig.savefig(out_file, dpi=120)
	plt.close(fig)
	print(f"[plot] wrote {out_file}")


def plot_observations_sample(traj, cones, observations, sensor_range,
							 fov_half_rad, out_file, n_samples=6):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt

	color_map = {"orange": "tab:orange", "blue": "tab:blue",
				 "yellow": "gold"}

	fig, axes = plt.subplots(2, 3, figsize=(15, 10))
	cone_xy = np.array([[c["x"], c["y"]] for c in cones])
	cone_cls = [c["cls"] for c in cones]

	step = max(1, len(traj) // n_samples)
	sample_idx = list(range(0, len(traj), step))[:n_samples]

	for ax, si in zip(axes.flat, sample_idx):
		pose = traj[si]
		for cls in VISIBLE_CLASSES:
			pts = [cone_xy[i] for i in range(len(cones))
				   if cone_cls[i] == cls]
			if pts:
				pts = np.array(pts)
				ax.scatter(pts[:, 0], pts[:, 1], s=12, c=color_map[cls],
						   edgecolors="k", linewidths=0.3, zorder=2)
		ax.plot(pose["x"], pose["y"], "r^", markersize=10, zorder=4)
		# Heading arrow
		ax.arrow(pose["x"], pose["y"],
				 2.0 * math.cos(pose["yaw"]), 2.0 * math.sin(pose["yaw"]),
				 head_width=0.4, color="r", zorder=4)
		# Field of view wedge
		for sign in (-1, 1):
			ang = pose["yaw"] + sign * fov_half_rad
			ax.plot([pose["x"], pose["x"] + sensor_range * math.cos(ang)],
					[pose["y"], pose["y"] + sensor_range * math.sin(ang)],
					"r--", linewidth=0.8, alpha=0.6)
		# Highlight observed cones
		obs_ids = {o["cone_id"] for o in observations
				   if abs(o["t"] - pose["t"]) < 1e-6}
		if obs_ids:
			obs_pts = np.array([cone_xy[i] for i in obs_ids])
			ax.scatter(obs_pts[:, 0], obs_pts[:, 1], s=60, facecolors="none",
					   edgecolors="lime", linewidths=1.5, zorder=3,
					   label="observed")
		ax.set_title(f"t = {pose['t']:.2f} s  ({len(obs_ids)} cones)",
					 fontsize=9)
		ax.set_aspect("equal")
		ax.grid(True, alpha=0.3)
		margin = sensor_range + 3.0
		ax.set_xlim(pose["x"] - margin, pose["x"] + margin)
		ax.set_ylim(pose["y"] - margin, pose["y"] + margin)
	fig.suptitle("Sample cone observations along the trajectory")
	fig.tight_layout()
	fig.savefig(out_file, dpi=110)
	plt.close(fig)
	print(f"[plot] wrote {out_file}")


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------


def main():
	parser = argparse.ArgumentParser(
		description="Generate ground-truth SLAM test data from a track YAML.")
	parser.add_argument("--track", default="data/testdata/skidpad.yaml",
						help="Track YAML file with cone positions")
	parser.add_argument("--out-dir", default="data/testdata/generated",
						help="Output directory for CSVs and plots")
	parser.add_argument("--speed", type=float, default=3.0,
						help="Constant vehicle speed [m/s]")
	parser.add_argument("--laps", type=int, default=2,
						help="number of generated laps")
	parser.add_argument("--rate", type=float, default=30.0,
						help="Sampling rate [Hz]")
	parser.add_argument("--sensor-range", type=float, default=15.0,
						help="Max cone observation distance [m]")
	parser.add_argument("--fov-deg", type=float, default=60.0,
						help="Camera half field-of-view [deg]")
	parser.add_argument("--img-width", type=int, default=1280,
						help="Image width [px]")
	parser.add_argument("--img-height", type=int, default=720,
						help="Image height [px]")
	parser.add_argument("--focal-px", type=float, default=700.0,
						help="Pinhole focal length [px]")
	parser.add_argument("--no-plots", action="store_true",
						help="Skip PNG plot generation")
	args = parser.parse_args()

	os.makedirs(args.out_dir, exist_ok=True)

	print(f"[load] reading track from {args.track}")
	cones = load_track(args.track)
	print(f"[load] {len(cones)} visible cones "
		  f"(orange={sum(1 for c in cones if c['cls']=='orange')}, "
		  f"blue={sum(1 for c in cones if c['cls']=='blue')}, "
		  f"yellow={sum(1 for c in cones if c['cls']=='yellow')})")

	circles = detect_circles(cones)
	path = build_centerline(circles, args.laps)
	print(f"[path] centerline with {len(path)} waypoints")

	traj = generate_trajectory(path, args.speed, args.rate)
	print(f"[traj] {len(traj)} poses over {traj[-1]['t']:.1f} s "
		  f"at {args.speed} m/s, {args.rate} Hz")

	# Sanity: closed loop
	d_closed = math.hypot(traj[-1]["x"] - traj[0]["x"],
						  traj[-1]["y"] - traj[0]["y"])
	print(f"[traj] closure error start->end: {d_closed:.4f} m")

	fov_half_rad = math.radians(args.fov_deg)
	observations = generate_observations(
		traj, cones, args.sensor_range, fov_half_rad,
		args.img_width, args.img_height, args.focal_px)
	print(f"[obs] {len(observations)} cone observations total "
		  f"(avg {len(observations)/len(traj):.1f} per frame)")

	cones_csv = os.path.join(args.out_dir, "cones_gt.csv")
	odom_csv = os.path.join(args.out_dir, "odometry_gt.csv")
	obs_csv = os.path.join(args.out_dir, "cone_observations_gt.csv")

	write_cones_csv(cones_csv, cones)
	write_odometry_csv(odom_csv, traj)
	write_observations_csv(obs_csv, observations)
	print(f"[csv] wrote {cones_csv}")
	print(f"[csv] wrote {odom_csv}")
	print(f"[csv] wrote {obs_csv}")

	if not args.no_plots:
		plots_dir = os.path.join(args.out_dir, "plots")
		os.makedirs(plots_dir, exist_ok=True)
		plot_track_and_path(cones, path, traj,
							os.path.join(plots_dir, "track_and_path.png"))
		plot_observations_sample(traj, cones, observations,
								 args.sensor_range, fov_half_rad,
								 os.path.join(plots_dir,
											  "observations_sample.png"))

	print("[done] ground-truth test data generated")
	return 0


if __name__ == "__main__":
	sys.exit(main())
