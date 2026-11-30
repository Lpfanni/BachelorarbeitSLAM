#!/usr/bin/env python3
"""Apply configurable noise to ground-truth SLAM test data.

Reads the GT CSVs produced by generate_testdata.py and writes noisy copies:

  - odometry_noisy.csv          from odometry_gt.csv
  - cone_observations_noisy.csv from cone_observations_gt.csv

Noise model (all parameters in noise_config.yaml):
  - additive Gaussian noise on odometry position/yaw
  - systematic odometry drift: constant yaw-rate bias + distance scale error
	(integrated over the trajectory -> realistic accumulated drift)
  - Gaussian noise on cone distance / bearing / pixel coordinates
  - cone dropouts (missing detections) and false positives (phantom cones,
	class "unknown")

With enabled: false the outputs are byte-identical copies of the GT inputs.
A fixed seed makes runs reproducible.

Optionally writes a GT-vs-noisy trajectory comparison plot.
"""

import argparse
import csv
import math
import os
import sys

import numpy as np
import yaml


# ----------------------------------------------------------------------------
# CSV helpers
# ----------------------------------------------------------------------------


def read_csv_dicts(path):
	with open(path, "r", encoding="utf-8") as f:
		return list(csv.DictReader(f))


def write_rows(path, header, rows):
	with open(path, "w", newline="", encoding="utf-8") as f:
		w = csv.writer(f)
		w.writerow(header)
		w.writerows(rows)


# ----------------------------------------------------------------------------
# Odometry noise
# ----------------------------------------------------------------------------


def quaternion_to_yaw(qx, qy, qz, qw):
	return math.atan2(2.0 * (qw * qz + qx * qy),
					  1.0 - 2.0 * (qy * qy + qz * qz))


def yaw_to_quaternion(yaw):
	return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def apply_odometry_noise(odom_rows, cfg, rng):
	"""Apply Gaussian noise + drift + scale error to GT odometry.

	Drift model: the noisy trajectory is rebuilt by integrating the noisy
	per-step motion. A yaw-rate bias rotates the trajectory over time, a
	scale error stretches it. This produces the characteristic SLAM drift.
	"""
	enabled = cfg["enabled"] and cfg["odom"]["position_sigma_m"] >= 0.0
	if not cfg["enabled"]:
		# Byte-identical passthrough
		header = list(odom_rows[0].keys())
		rows = [[r[h] for h in header] for r in odom_rows]
		return header, rows

	odom_cfg = cfg["odom"]
	pos_sigma = odom_cfg["position_sigma_m"]
	yaw_sigma = odom_cfg["yaw_sigma_rad"]
	drift_yaw_rate = odom_cfg["drift_yaw_rate_rad_s"]
	scale_error = odom_cfg["scale_error"]

	# Parse GT
	n = len(odom_rows)
	t = np.array([float(r["timestamp_s"]) for r in odom_rows])
	x = np.array([float(r["x"]) for r in odom_rows])
	y = np.array([float(r["y"]) for r in odom_rows])
	yaw = np.array([quaternion_to_yaw(float(r["qx"]), float(r["qy"]),
									  float(r["qz"]), float(r["qw"]))
					for r in odom_rows])

	# GT per-step increments
	dx = np.diff(x, prepend=x[0])
	dy = np.diff(y, prepend=y[0])
	dyaw = np.diff(np.unwrap(yaw), prepend=yaw[0])
	step_len = np.hypot(dx, dy)
	step_heading = np.arctan2(dy, dx)

	# Apply scale error to step lengths
	step_len_noisy = step_len * (1.0 + scale_error)

	# Apply yaw-rate bias (per step: bias * dt) plus white noise on heading
	dt = np.diff(t, prepend=t[0])
	dt[0] = dt[1] if n > 1 else 0.0
	heading_noisy = step_heading + np.cumsum(drift_yaw_rate * dt)
	heading_noisy += rng.normal(0.0, yaw_sigma, n)

	# Add white noise on step length (approximates position sigma per step)
	if pos_sigma > 0.0:
		step_len_noisy += rng.normal(0.0, pos_sigma, n)

	# Reintegrate
	x_noisy = np.concatenate([[x[0]], x[0] + np.cumsum(
		step_len_noisy[1:] * np.cos(heading_noisy[1:]))])
	y_noisy = np.concatenate([[y[0]], y[0] + np.cumsum(
		step_len_noisy[1:] * np.sin(heading_noisy[1:]))])

	yaw_noisy = yaw + np.cumsum(drift_yaw_rate * dt)
	yaw_noisy += rng.normal(0.0, yaw_sigma, n)

	header = list(odom_rows[0].keys())
	rows = []
	for i in range(n):
		qx, qy, qz, qw = yaw_to_quaternion(yaw_noisy[i])
		rows.append([f"{t[i]:.6f}", f"{x_noisy[i]:.6f}", f"{y_noisy[i]:.6f}",
					 "0.000000", f"{qx:.8f}", f"{qy:.8f}", f"{qz:.8f}",
					 f"{qw:.8f}", odom_rows[i]["vx"],
					 odom_rows[i]["yaw_rate"]])
	return header, rows


# ----------------------------------------------------------------------------
# Cone observation noise
# ----------------------------------------------------------------------------


def apply_observation_noise(obs_rows, cfg, rng):
	"""Apply measurement noise, dropouts and false positives."""
	if not cfg["enabled"]:
		header = list(obs_rows[0].keys())
		rows = [[r[h] for h in header] for r in obs_rows]
		return header, rows

	ccfg = cfg["cones"]
	dist_sigma = ccfg["distance_sigma_m"]
	bearing_sigma = ccfg["bearing_sigma_rad"]
	pixel_sigma = ccfg["pixel_sigma_px"]
	dropout_p = ccfg["dropout_probability"]
	fp_rate = ccfg["false_positive_rate"]
	fp_max_dist = ccfg["false_positive_max_dist_m"]

	header = ["timestamp_s", "cone_id", "class", "u_px", "v_px",
			  "distance_m", "bearing_rad", "x_rel", "y_rel"]
	rows = []

	# Group observations by timestamp for frame-level dropout/FP handling
	frames = {}
	for r in obs_rows:
		frames.setdefault(float(r["timestamp_s"]), []).append(r)

	next_fp_id = 100000  # ids for phantom cones (clearly separated)
	for t in sorted(frames.keys()):
		for r in frames[t]:
			# Dropout
			if rng.random() < dropout_p:
				continue
			d = float(r["distance_m"]) + rng.normal(0.0, dist_sigma)
			b = float(r["bearing_rad"]) + rng.normal(0.0, bearing_sigma)
			u = float(r["u_px"]) + rng.normal(0.0, pixel_sigma)
			v = float(r["v_px"]) + rng.normal(0.0, pixel_sigma)
			if d <= 0.05:
				d = 0.05
			x_rel = d * math.cos(b)
			y_rel = d * math.sin(b)
			rows.append([f"{t:.6f}", r["cone_id"], r["class"],
						 f"{u:.2f}", f"{v:.2f}", f"{d:.4f}", f"{b:.6f}",
						 f"{x_rel:.4f}", f"{y_rel:.4f}"])

		# False positives (Poisson-distributed count per frame)
		n_fp = rng.poisson(fp_rate)
		for _ in range(n_fp):
			d = rng.uniform(1.0, fp_max_dist)
			b = rng.uniform(-math.pi / 3.0, math.pi / 3.0)
			x_rel = d * math.cos(b)
			y_rel = d * math.sin(b)
			u = 640.0 + rng.normal(0.0, 300.0)  # anywhere in the image
			v = 360.0
			rows.append([f"{t:.6f}", next_fp_id, "unknown",
						 f"{u:.2f}", f"{v:.2f}", f"{d:.4f}", f"{b:.6f}",
						 f"{x_rel:.4f}", f"{y_rel:.4f}"])
			next_fp_id += 1

	# Keep chronological order (FPs appended per frame may scramble order)
	rows.sort(key=lambda r: float(r[0]))
	return header, rows


# ----------------------------------------------------------------------------
# Plot
# ----------------------------------------------------------------------------


def plot_gt_vs_noisy(gt_rows, noisy_rows, out_file):
	import matplotlib
	matplotlib.use("Agg")
	import matplotlib.pyplot as plt

	gx = [float(r["x"]) for r in gt_rows]
	gy = [float(r["y"]) for r in gt_rows]
	nx = [float(r["x"]) for r in noisy_rows]
	ny = [float(r["y"]) for r in noisy_rows]

	fig, ax = plt.subplots(figsize=(9, 9))
	ax.plot(gx, gy, "g-", linewidth=1.5, label="ground truth")
	ax.plot(nx, ny, "r-", linewidth=1.0, alpha=0.8, label="noisy odometry")
	ax.plot(gx[0], gy[0], "ks", markersize=8, label="start")
	ax.set_xlabel("x [m]")
	ax.set_ylabel("y [m]")
	ax.set_title("Odometry: ground truth vs. noisy (with drift)")
	ax.set_aspect("equal")
	ax.legend()
	ax.grid(True, alpha=0.3)
	fig.tight_layout()
	fig.savefig(out_file, dpi=120)
	plt.close(fig)
	print(f"[plot] wrote {out_file}")


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------


def main():
	parser = argparse.ArgumentParser(
		description="Apply configurable noise to GT SLAM test data.")
	parser.add_argument("--config",
						default=os.path.join(os.path.dirname(__file__),
											 "noise_config.yaml"),
						help="Noise configuration YAML")
	parser.add_argument("--in-dir", default="data/testdata/generated",
						help="Directory with GT CSVs")
	parser.add_argument("--out-dir", default=None,
						help="Output directory (default: same as in-dir)")
	parser.add_argument("--plot", action="store_true",
						help="Write GT-vs-noisy trajectory comparison plot")
	args = parser.parse_args()

	in_dir = args.in_dir
	out_dir = args.out_dir or in_dir
	os.makedirs(out_dir, exist_ok=True)

	with open(args.config, "r", encoding="utf-8") as f:
		cfg = yaml.safe_load(f)

	rng = np.random.default_rng(cfg.get("seed", 42))
	print(f"[noise] enabled={cfg.get('enabled', True)}, "
		  f"seed={cfg.get('seed', 42)}")

	odom_gt_path = os.path.join(in_dir, "odometry_gt.csv")
	obs_gt_path = os.path.join(in_dir, "cone_observations_gt.csv")

	odom_rows = read_csv_dicts(odom_gt_path)
	obs_rows = read_csv_dicts(obs_gt_path)
	print(f"[load] {len(odom_rows)} odometry rows, "
		  f"{len(obs_rows)} observation rows")

	odom_header, odom_noisy = apply_odometry_noise(odom_rows, cfg, rng)
	obs_header, obs_noisy = apply_observation_noise(obs_rows, cfg, rng)

	odom_out = os.path.join(out_dir, "odometry_noisy.csv")
	obs_out = os.path.join(out_dir, "cone_observations_noisy.csv")
	write_rows(odom_out, odom_header, odom_noisy)
	write_rows(obs_out, obs_header, obs_noisy)
	print(f"[csv] wrote {odom_out} ({len(odom_noisy)} rows)")
	print(f"[csv] wrote {obs_out} ({len(obs_noisy)} rows)")

	if not cfg["enabled"]:
		# Verify byte-identical passthrough
		import filecmp
		same_odom = filecmp.cmp(odom_gt_path, odom_out, shallow=False)
		same_obs = filecmp.cmp(obs_gt_path, obs_out, shallow=False)
		print(f"[check] disabled -> identical odom: {same_odom}, "
			  f"identical obs: {same_obs}")
		if not (same_odom and same_obs):
			print("[warn] outputs differ although noise is disabled",
				  file=sys.stderr)
			return 1

	if args.plot:
		plots_dir = os.path.join(out_dir, "plots")
		os.makedirs(plots_dir, exist_ok=True)
		plot_gt_vs_noisy(odom_rows,
						 [dict(zip(odom_header, r)) for r in odom_noisy],
						 os.path.join(plots_dir, "odometry_gt_vs_noisy.png"))

	print("[done] noise applied")
	return 0


if __name__ == "__main__":
	sys.exit(main())
