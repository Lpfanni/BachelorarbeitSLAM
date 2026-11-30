#!/usr/bin/env python3
"""Ground-Truth-Auswertung eines Graph-Dumps aus dem synthetischen Replay.

Im Gegensatz zu analyze_dump.py (konsistenzbasiert, fuer Realdaten ohne GT)
vergleicht dieses Skript den optimierten Graphen direkt mit der synthe-
tischen Wahrheit (odometry_gt.csv, cones_gt.csv):

Posen:
  - Zuordnung Graph-Pose -> GT-Zeile ueber die Roh-Odometrie-Kette des
	Dumps gegen odometry_noisy.csv (robust gegen verlorene Frames; ein
	Indexabgleich waere bei gedroppten Odometrie-Nachrichten falsch).
  - Fehler im gemeinsamen Startframe (Pose 0 ist im Graphen fixiert):
	mean/std/max/RMSE/final der Positionsabweichung, dazu Yaw-Fehler.
  - Zusaetzlich ATE-RMSE nach SE(2)-Umeyama-Ausrichtung (klassische
	SLAM-Metrik; entfernt die globale Frame-Abweichung, misst nur die
	lokale Verformung).
  - poses_dropped: GT-Zeilen ohne Graph-Pose (ueberlasteter Replay).

Landmarken (Frame map in beiden Quellen):
  - Jede etablierte Landmarke (count >= 5) wird auf den naechsten GT-Kegel
	GLEICHER Klasse gematcht (Gate 1.5 m; echte Kegel stehen weiter
	auseinander).
  - Fehler mean/median/std/p95/max, dazu:
	lm_unmatched  = Landmarken ohne GT-Kegel (Phantome, z. B. aus
					False Positives der Klasse 'unknown')
	lm_duplicates = GT-Kegel, die von >1 Landmarke beansprucht werden
					(Doppelkartierung)
	gt_missed     = GT-Kegel ohne Landmarke

Aufruf:
  python3 evaluate_synthetic.py <run_dir_mit_dump> \
	  --gt-dir /workspace/data/testdata/generated [--json] [--series]
"""

import argparse
import csv
import json
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_dump import parse_g2o, percentile, raw_odom_chain, wrap  # noqa: E402

LM_MIN_COUNT = 5
LM_GATE_M = 1.5
POSE_MATCH_TOL_M = 0.6


def load_odom_gt(path):
	"""GT-Trajektorie: (x, y, yaw) je Zeile."""
	out = []
	with open(path) as f:
		for r in csv.DictReader(f):
			qz, qw = float(r['qz']), float(r['qw'])
			yaw = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)
			out.append((float(r['x']), float(r['y']), yaw))
	return out


def load_odom_xy(path):
	"""Nur x/y je Zeile (fuer die Zuordnung der Roh-Odometrie-Kette)."""
	with open(path) as f:
		return [(float(r['x']), float(r['y'])) for r in csv.DictReader(f)]


def noisy_vs_gt(gt, odom_noisy_csv):
	"""Fehler der verrauschten Eingangs-Odometrie gegen GT (ATE/RMSE/Yaw).

	Direkter Zeilenvergleich: odometry_noisy.csv und odometry_gt.csv sind
	zeilenweise zugeordnet (gleiche Abtastung). Der Startframe ist in
	beiden derselbe (Pose 0 fixiert), daher kein Alignment noetig.
	"""
	noisy = load_odom_gt(odom_noisy_csv)
	n = min(len(gt), len(noisy))
	if n < 10:
		return {}
	pos = [math.hypot(noisy[i][0] - gt[i][0], noisy[i][1] - gt[i][1])
		   for i in range(n)]
	yaw = [math.degrees(wrap(noisy[i][2] - gt[i][2])) for i in range(n)]
	return {
		'noisy_ate_rmse_m': math.sqrt(statistics.fmean(e * e for e in pos)),
		'noisy_ate_max_m': max(pos),
		'noisy_yaw_max_abs_deg': max(abs(e) for e in yaw),
	}


def load_cones_gt(path):
	"""GT-Kegel: (x, y, klasse)."""
	with open(path) as f:
		return [(float(r['x']), float(r['y']), r['class'])
				for r in csv.DictReader(f)]


def match_poses(poses, odom_edges, odom_noisy_xy):
	"""Graph-Pose-ID -> GT-Zeilenindex.

	Die Roh-Odometrie-Kette des Dumps enthaelt genau die Odometrie-
	Samples, die der Graph gesehen hat. Ihr monotoner Positionsabgleich
	gegen odometry_noisy.csv identifiziert die GT-Zeile auch dann, wenn
	Frames verloren gingen (Indexabgleich waere danach verschoben).
	"""
	raw, _ = raw_odom_chain(poses, odom_edges)
	order = [pid for pid in sorted(poses) if pid in raw]
	mapping = {}
	unmatched = 0
	j = 0
	for pid in order:
		px, py = raw[pid][0], raw[pid][1]
		# Zeiger nur vorwaerts; naechster Punkt innerhalb der Toleranz
		best_j, best_d = None, POSE_MATCH_TOL_M
		look_end = min(len(odom_noisy_xy), j + 60)
		k = j
		while k < look_end:
			d = math.hypot(px - odom_noisy_xy[k][0],
						   py - odom_noisy_xy[k][1])
			if d < best_d:
				best_d, best_j = d, k
			k += 1
		if best_j is None:
			unmatched += 1
			continue
		mapping[pid] = best_j
		j = best_j
	return mapping, unmatched, len(order)


def umeyama_se2(src, dst):
	"""Optimale starre 2D-Ausrichtung src -> dst (Rotation + Translation)."""
	n = len(src)
	mx_s = sum(p[0] for p in src) / n
	my_s = sum(p[1] for p in src) / n
	mx_d = sum(p[0] for p in dst) / n
	my_d = sum(p[1] for p in dst) / n
	sxx = sxy = 0.0
	for (sx, sy), (dx, dy) in zip(src, dst):
		ax, ay = sx - mx_s, sy - my_s
		bx, by = dx - mx_d, dy - my_d
		sxx += ax * bx + ay * by
		sxy += ax * by - ay * bx
	theta = math.atan2(sxy, sxx)
	c, s = math.cos(theta), math.sin(theta)
	tx = mx_d - (c * mx_s - s * my_s)
	ty = my_d - (s * mx_s + c * my_s)
	return c, s, tx, ty


def evaluate(dump_g2o, landmarks_csv, odom_gt_csv, cones_gt_csv,
			 odom_noisy_csv=None):
	m = {}
	poses, landmarks, odom_edges, lm_edges = parse_g2o(dump_g2o)
	gt = load_odom_gt(odom_gt_csv)
	gt_cones = load_cones_gt(cones_gt_csv)
	m['n_poses'] = len(poses)
	m['n_gt_poses'] = len(gt)
	m['n_landmarks'] = len(landmarks)

	if len(poses) < 10:
		m['error'] = 'zu wenige Posen im Dump'
		return m, []

	# --- Pose-Zuordnung ---
	if len(poses) == len(gt):
		mapping = {pid: pid for pid in sorted(poses)}
		unmatched = 0
		n_chain = len(poses)
	elif odom_noisy_csv:
		mapping, unmatched, n_chain = match_poses(
			poses, odom_edges, load_odom_xy(odom_noisy_csv))
	else:
		m['error'] = ('Posen-/GT-Anzahl verschieden (%d vs %d) und keine '
					  'odometry_noisy.csv zur Zuordnung'
					  % (len(poses), len(gt)))
		return m, []
	m['poses_unmatched'] = unmatched
	m['poses_dropped'] = len(gt) - len(poses)

	pairs = sorted(mapping.items())  # (pose_id, gt_idx)
	if len(pairs) < 10:
		m['error'] = 'Pose-Zuordnung fehlgeschlagen'
		return m, []

	pos_err, yaw_err = [], []
	series = []
	src, dst = [], []
	for pid, gi in pairs:
		sx, sy, sth = poses[pid]
		gx, gy, gth = gt[gi]
		pos_err.append(math.hypot(sx - gx, sy - gy))
		ye = math.degrees(wrap(sth - gth))
		yaw_err.append(ye)
		series.append({'pose_id': pid, 'gt_row': gi,
					   'slam_x': sx, 'slam_y': sy,
					   'slam_theta_deg': math.degrees(sth),
					   'gt_x': gx, 'gt_y': gy,
					   'gt_theta_deg': math.degrees(gth),
					   'pos_err_m': pos_err[-1], 'yaw_err_deg': ye})
		src.append((sx, sy))
		dst.append((gx, gy))

	m['ate_mean_m'] = statistics.fmean(pos_err)
	m['ate_std_m'] = statistics.pstdev(pos_err)
	m['ate_max_m'] = max(pos_err)
	m['ate_final_m'] = pos_err[-1]
	m['ate_rmse_m'] = math.sqrt(statistics.fmean(e * e for e in pos_err))
	m['yaw_err_mean_abs_deg'] = statistics.fmean(abs(e) for e in yaw_err)
	m['yaw_err_std_deg'] = statistics.pstdev(yaw_err)
	m['yaw_err_max_abs_deg'] = max(abs(e) for e in yaw_err)

	# SE(2)-ausgerichteter ATE (misst nur Verformung, nicht Frame-Offset)
	c, s, tx, ty = umeyama_se2(src, dst)
	aligned = [math.hypot(c * x - s * y + tx - dx,
						  s * x + c * y + ty - dy)
			   for (x, y), (dx, dy) in zip(src, dst)]
	m['ate_rmse_se2_m'] = math.sqrt(statistics.fmean(e * e for e in aligned))

	# --- Fehler der verrauschten Eingangsdaten (Referenz ohne SLAM) ---
	if odom_noisy_csv and os.path.exists(odom_noisy_csv):
		m.update(noisy_vs_gt(gt, odom_noisy_csv))

	# --- Landmarken ---
	est_lm = [(x, y, cls) for _, (x, y), cls, cnt in
			  _iter_landmarks(landmarks_csv, landmarks) if cnt >= LM_MIN_COUNT]
	m['lm_established'] = len(est_lm)
	m['gt_cones'] = len(gt_cones)

	if est_lm and gt_cones:
		errs = []
		claimed = {}
		unmatched_lm = 0
		for x, y, cls in est_lm:
			best_d, best_i = LM_GATE_M, None
			for i, (gx, gy, gc) in enumerate(gt_cones):
				if gc != cls:
					continue
				d = math.hypot(x - gx, y - gy)
				if d < best_d:
					best_d, best_i = d, i
			if best_i is None:
				unmatched_lm += 1
			else:
				errs.append(best_d)
				claimed[best_i] = claimed.get(best_i, 0) + 1
		m['lm_matched'] = len(errs)
		m['lm_unmatched'] = unmatched_lm
		m['lm_duplicates'] = sum(v - 1 for v in claimed.values() if v > 1)
		m['gt_missed'] = len(gt_cones) - len(claimed)
		if errs:
			errs_s = sorted(errs)
			m['lm_err_mean_m'] = statistics.fmean(errs)
			m['lm_err_med_m'] = statistics.median(errs)
			m['lm_err_std_m'] = (statistics.pstdev(errs)
								 if len(errs) > 1 else 0.0)
			m['lm_err_p95_m'] = percentile(errs_s, 95)
			m['lm_err_max_m'] = errs_s[-1]
	return m, series


def _iter_landmarks(landmarks_csv, landmarks_from_dump):
	"""Landmarken aus der CSV (tragen count), Fallback: Dump ohne count."""
	if os.path.exists(landmarks_csv):
		with open(landmarks_csv) as f:
			for r in csv.DictReader(f):
				yield (int(r['vertex_id']),
					   (float(r['x']), float(r['y'])),
					   r['class'], int(r['count']))
	else:
		for vid, (x, y) in landmarks_from_dump.items():
			yield vid, (x, y), '', LM_MIN_COUNT


def write_eval_series_csv(series, out_path):
	if not series:
		return False
	with open(out_path, 'w', newline='') as f:
		w = csv.DictWriter(f, fieldnames=list(series[0].keys()))
		w.writeheader()
		w.writerows(series)
	return True


def print_table(m):
	if 'error' in m:
		print('FEHLER: ' + m['error'])
		return
	rows = [
		('Posen graph/gt (dropped)', '%d / %d (%d)' % (
			m['n_poses'], m['n_gt_poses'], m.get('poses_dropped', 0))),
		('ATE mean/std/max [m]', '%.3f / %.3f / %.3f' % (
			m.get('ate_mean_m', float('nan')), m.get('ate_std_m',
													 float('nan')),
			m.get('ate_max_m', float('nan')))),
		('ATE RMSE / final [m]', '%.3f / %.3f' % (
			m.get('ate_rmse_m', float('nan')), m.get('ate_final_m',
													 float('nan')))),
		('ATE RMSE SE2-aligned [m]', '%.3f' % m.get('ate_rmse_se2_m',
													float('nan'))),
		('Eingang (noisy odom) RMSE/max [m]', '%.3f / %.3f' % (
			m.get('noisy_ate_rmse_m', float('nan')),
			m.get('noisy_ate_max_m', float('nan')))),
		('Verbesserung durch SLAM [%]', '%s' % (
			('%.0f' % (100.0 * (1.0 - m['ate_rmse_m']
								/ m['noisy_ate_rmse_m'])))
			if m.get('noisy_ate_rmse_m') else '-')),
		('Yaw-Fehler |mean|/std/max [deg]', '%.2f / %.2f / %.2f' % (
			m.get('yaw_err_mean_abs_deg', float('nan')),
			m.get('yaw_err_std_deg', float('nan')),
			m.get('yaw_err_max_abs_deg', float('nan')))),
		('LM etabliert / GT-Kegel', '%s / %s' % (m.get('lm_established', '-'),
												 m.get('gt_cones', '-'))),
		('LM gematcht / Phantom / Duplikat / GT verfehlt',
		 '%s / %s / %s / %s' % (m.get('lm_matched', '-'),
								m.get('lm_unmatched', '-'),
								m.get('lm_duplicates', '-'),
								m.get('gt_missed', '-'))),
		('LM-Fehler mean/med/p95/max [m]', '%.3f / %.3f / %.3f / %.3f' % (
			m.get('lm_err_mean_m', float('nan')),
			m.get('lm_err_med_m', float('nan')),
			m.get('lm_err_p95_m', float('nan')),
			m.get('lm_err_max_m', float('nan')))),
	]
	for label, val in rows:
		print('%-44s %s' % (label, val))


def main():
	ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	ap.add_argument('run_dir', help='Verzeichnis mit graph_dump.g2o '
					'(+ graph_dump_landmarks.csv)')
	ap.add_argument('--gt-dir', default='/workspace/data/testdata/generated')
	ap.add_argument('--json', action='store_true')
	ap.add_argument('--series', action='store_true',
					help='zusaetzlich graph_dump_gteval_series.csv')
	args = ap.parse_args()

	dump = os.path.join(args.run_dir, 'graph_dump.g2o')
	res = evaluate(
		dump,
		os.path.join(args.run_dir, 'graph_dump_landmarks.csv'),
		os.path.join(args.gt_dir, 'odometry_gt.csv'),
		os.path.join(args.gt_dir, 'cones_gt.csv'),
		os.path.join(args.gt_dir, 'odometry_noisy.csv'))
	metrics, series = res
	if args.json:
		json.dump(metrics, sys.stdout, indent=2)
		print()
	else:
		print_table(metrics)
	if args.series and 'error' not in metrics:
		out = os.path.join(args.run_dir, 'graph_dump_gteval_series.csv')
		if write_eval_series_csv(series, out):
			print('Serien-CSV: %s' % out)
	return 0 if 'error' not in metrics else 1


if __name__ == '__main__':
	sys.exit(main())
