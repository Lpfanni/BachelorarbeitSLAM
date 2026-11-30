#!/usr/bin/env python3
"""Offline-Metriken fuer einen Graph-Dump (.g2o) des graph_slam_node.

Auswertung ohne Ground Truth, drei unabhaengige Kriterien:

1. Chi2-Konsistenz: normalisiertes Chi2 pro Freiheitsgrad der Odometrie- und
   Landmarkenkanten. Bei korrekten Informationsmatrizen liegt der Median
   bei ~1. Systematisch zu hohe Werte => Messmodell (Extrinsik) oder
   Rauschmodell (Kovarianz) passt nicht.
2. SLAM-Odometrie-Divergenz: Die EDGE_SE2-Messungen sind die rohen
   Odometrie-Relativbewegungen; ihre Verkettung ab Pose 0 rekonstruiert die
   reine Odometrie-Trajektorie im selben Startframe wie die SLAM-Posen.
   Divergenz = Abstand SLAM-Position zu Roh-Odometrie. Zusaetzlich getrennt
   nach Kurven- und Geradeaus-Abschnitten (Kruemmung aus dtheta/ds der
   Odometrie-Kanten), weil der systematische Fehler in Kurven auftritt.
3. Landmarken-Residuen: euklidischer Fehler der EDGE_SE2_XY-Kanten
   (Median/p95) als Mass fuer die Kartenqualitaet.

Hinweis: Chi2 wird hier roh (ohne Huber-Daempfung) gerechnet. Einzelne
Ausreisser-Kanten koennen den Mittelwert verfaelschen; der Median ist das
robustere Vergleichsmass.

Serien-Export (--series): Pro Pose die Divergenz, der Yaw-Fehler und das
Chi2 der ankommenden Odometrie-Kante. Beantwortet die Frage 'glatter Bias
oder diskretes Ereignis': Waechst div_m glatt durch Kurven (Extrinsik)
oder springt es schlagartig (Fehlassoziation / gerissene Kante)? Ein
Peak in odom_chi2 markiert die Sprungstelle.

Aufruf:
  python3 analyze_dump.py graph_dump.g2o            # Tabelle
  python3 analyze_dump.py graph_dump.g2o --json     # JSON auf stdout
  python3 analyze_dump.py graph_dump.g2o --series   # + graph_dump_series.csv
"""

import argparse
import csv
import json
import math
import statistics
import sys


def wrap(angle):
	return (angle + math.pi) % (2.0 * math.pi) - math.pi


def se2_compose(p, q):
	c, s = math.cos(p[2]), math.sin(p[2])
	return (p[0] + c * q[0] - s * q[1],
			p[1] + s * q[0] + c * q[1],
			wrap(p[2] + q[2]))


def se2_inverse(p):
	c, s = math.cos(p[2]), math.sin(p[2])
	return (-c * p[0] - s * p[1], s * p[0] - c * p[1], wrap(-p[2]))


def se2_between(a, b):
	return se2_compose(se2_inverse(a), b)


def percentile(sorted_vals, q):
	"""q in [0,100]; lineare Interpolation, sorted_vals nicht leer."""
	if len(sorted_vals) == 1:
		return sorted_vals[0]
	pos = (q / 100.0) * (len(sorted_vals) - 1)
	lo = int(math.floor(pos))
	hi = min(lo + 1, len(sorted_vals) - 1)
	frac = pos - lo
	return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def parse_g2o(path):
	poses = {}       # id -> (x, y, theta)
	landmarks = {}   # id -> (x, y)
	odom_edges = []  # (i, j, (dx, dy, dth), [I11,I12,I13,I22,I23,I33])
	lm_edges = []    # (pose_id, lm_id, (mx, my), [I11,I12,I22])
	with open(path) as f:
		for line in f:
			t = line.split()
			if not t:
				continue
			if t[0] == 'VERTEX_SE2':
				poses[int(t[1])] = (float(t[2]), float(t[3]), float(t[4]))
			elif t[0] == 'VERTEX_XY':
				landmarks[int(t[1])] = (float(t[2]), float(t[3]))
			elif t[0] == 'EDGE_SE2':
				odom_edges.append(
					(int(t[1]), int(t[2]),
					 (float(t[3]), float(t[4]), float(t[5])),
					 [float(v) for v in t[6:12]]))
			elif t[0] == 'EDGE_SE2_XY':
				lm_edges.append(
					(int(t[1]), int(t[2]),
					 (float(t[3]), float(t[4])),
					 [float(v) for v in t[5:8]]))
	return poses, landmarks, odom_edges, lm_edges


def chi2_odom_edge(poses, edge):
	i, j, meas, info = edge
	if i not in poses or j not in poses:
		return None
	rel = se2_between(poses[i], poses[j])
	delta = se2_between(meas, rel)  # e = meas^-1 * (Xi^-1 Xj)
	e = (delta[0], delta[1], delta[2])
	i11, i12, i13, i22, i23, i33 = info
	return (e[0] * (i11 * e[0] + i12 * e[1] + i13 * e[2])
			+ e[1] * (i12 * e[0] + i22 * e[1] + i23 * e[2])
			+ e[2] * (i13 * e[0] + i23 * e[1] + i33 * e[2]))


def lm_edge_residual(poses, landmarks, edge):
	"""(euklidisches Residuum, chi2) einer Landmarkenkante."""
	pose_id, lm_id, meas, info = edge
	if pose_id not in poses or lm_id not in landmarks:
		return None
	x, y, th = poses[pose_id]
	lx, ly = landmarks[lm_id]
	c, s = math.cos(th), math.sin(th)
	dx, dy = lx - x, ly - y
	pred = (c * dx + s * dy, -s * dx + c * dy)  # Landmark im Pose-Frame
	e = (pred[0] - meas[0], pred[1] - meas[1])
	i11, i12, i22 = info
	chi2 = (e[0] * (i11 * e[0] + i12 * e[1])
			+ e[1] * (i12 * e[0] + i22 * e[1]))
	return math.hypot(e[0], e[1]), chi2


def raw_odom_chain(poses, odom_edges):
	"""Roh-Odometrie-Trajektorie: EDGE_SE2-Messungen ab Pose 0 verketten.

	Anker ist die SLAM-Schaetzung von Pose 0, damit beide Trajektorien im
	selben Frame starten und die Divergenz ab Fahrtbeginn misst.
	"""
	order = sorted(poses)
	pose_set = set(order)
	by_from = {}
	for i, j, meas, _ in odom_edges:
		if i in pose_set and j in pose_set:
			by_from[i] = (j, meas)
	start = order[0]
	raw = {start: poses[start]}
	cur = start
	while cur in by_from:
		nxt, meas = by_from[cur]
		raw[nxt] = se2_compose(raw[cur], meas)
		cur = nxt
	return raw, by_from


def curve_flags(by_from, window=15, kappa_thresh=0.04):
	"""Kurven-Markierung pro Ausgangs-Pose einer Odometrie-Kante.

	kappa = |dtheta|/ds pro Kante, gleitender Mittelwert ueber `window`
	Kanten (~0.5 s bei 30 Hz). Kurve wenn |kappa| > kappa_thresh rad/m
	(Radius < 25 m).
	"""
	keys = sorted(by_from)
	kappas = []
	for k in keys:
		_, meas = by_from[k]
		ds = max(math.hypot(meas[0], meas[1]), 1e-6)
		kappas.append(abs(meas[2]) / ds)
	flags = {}
	n = len(keys)
	half = window // 2
	for idx, k in enumerate(keys):
		lo = max(0, idx - half)
		hi = min(n, idx + half + 1)
		flags[k] = (sum(kappas[lo:hi]) / (hi - lo)) > kappa_thresh
	return flags


def analyze(dump_path):
	poses, landmarks, odom_edges, lm_edges = parse_g2o(dump_path)
	m = {
		'n_poses': len(poses),
		'n_landmarks': len(landmarks),
		'n_odom_edges': len(odom_edges),
		'n_lm_edges': len(lm_edges),
	}
	if len(poses) < 2 or not odom_edges:
		m['error'] = 'dump enthaelt zu wenige Posen/Kanten'
		return m

	# --- Chi2-Konsistenz (pro Freiheitsgrad: SE2 = 3, XY = 2) ---
	chi_odom = [c for c in (chi2_odom_edge(poses, e) for e in odom_edges)
				if c is not None]
	lm_stats = [r for r in (lm_edge_residual(poses, landmarks, e)
							for e in lm_edges) if r is not None]
	if chi_odom:
		m['chi2_odom_med'] = statistics.median(chi_odom) / 3.0
		m['chi2_odom_mean'] = statistics.fmean(chi_odom) / 3.0
	if lm_stats:
		res = sorted(r[0] for r in lm_stats)
		chi_lm = [r[1] for r in lm_stats]
		m['chi2_lm_med'] = statistics.median(chi_lm) / 2.0
		m['chi2_lm_mean'] = statistics.fmean(chi_lm) / 2.0
		m['lm_res_med_m'] = percentile(res, 50)
		m['lm_res_p95_m'] = percentile(res, 95)

	# --- SLAM-vs-Odometrie-Divergenz ---
	raw, by_from = raw_odom_chain(poses, odom_edges)
	flags = curve_flags(by_from)
	div_curve, div_straight = [], []
	divs = []
	for pid in sorted(poses):
		if pid not in raw:
			continue
		d = math.hypot(poses[pid][0] - raw[pid][0],
					   poses[pid][1] - raw[pid][1])
		divs.append((pid, d))
		if flags.get(pid, False):
			div_curve.append(d)
		else:
			div_straight.append(d)
	if divs:
		m['div_max_m'] = max(d for _, d in divs)
		m['div_final_m'] = divs[-1][1]
		m['path_length_m'] = sum(
			max(math.hypot(meas[0], meas[1]), 0.0)
			for _, meas in (by_from[k] for k in sorted(by_from)))
		if div_curve:
			m['div_curve_max_m'] = max(div_curve)
			m['div_curve_med_m'] = statistics.median(div_curve)
		if div_straight:
			m['div_straight_max_m'] = max(div_straight)
			m['div_straight_med_m'] = statistics.median(div_straight)
		# Yaw-Fehler: der sensitive Sensor fuer den Kurven-Ausbruch. Die
		# Landmarken-Kanten verdrehen die Trajektorie mit kleinen, gleich-
		# gerichteten Kantenresiduen - unsichtbar im Chi2-Median, aber
		# kumulativ im integrierten Yaw-Fehler.
		yaw_errs = [math.degrees(wrap(poses[pid][2] - raw[pid][2]))
					for pid in sorted(poses) if pid in raw]
		if yaw_errs:
			m['yaw_err_max_deg'] = max(abs(e) for e in yaw_errs)
			m['yaw_err_final_deg'] = yaw_errs[-1]
	return m


def pose_series(dump_path):
	"""Pro-Pose-Verlauf der SLAM-vs-Odometrie-Divergenz.

	Antwort auf die Kernfrage 'glatter Bias oder diskretes Ereignis':
	Waechst div_m glatt durch Kurven (Extrinsik/Bias) oder springt es an
	einer Stelle (Fehlassoziation / gerissene Kante)? Das ankommende
	Odom-Kanten-Chi2 (odom_chi2) zeigt Risse direkt an der Sprungstelle.

	Rueckgabe: Liste von Dicts mit Schluesseln:
	pose_id, slam_x, slam_y, slam_theta_deg, odom_x, odom_y,
	odom_theta_deg, div_m, yaw_err_deg, odom_chi2, curve
	"""
	poses, _, odom_edges, _ = parse_g2o(dump_path)
	if len(poses) < 2 or not odom_edges:
		return []
	raw, by_from = raw_odom_chain(poses, odom_edges)
	flags = curve_flags(by_from)
	chi2_by_pair = {}
	for e in odom_edges:
		c = chi2_odom_edge(poses, e)
		if c is not None:
			chi2_by_pair[(e[0], e[1])] = c
	rows = []
	cur = sorted(poses)[0]
	while cur in raw:
		sx, sy, sth = poses[cur]
		ox, oy, oth = raw[cur]
		nxt = by_from.get(cur)
		if nxt is not None:
			j, _ = nxt
			odom_chi2 = chi2_by_pair.get((cur, j))
		else:
			odom_chi2 = None
		rows.append({
			'pose_id': cur,
			'slam_x': sx, 'slam_y': sy, 'slam_theta_deg': math.degrees(sth),
			'odom_x': ox, 'odom_y': oy, 'odom_theta_deg': math.degrees(oth),
			'div_m': math.hypot(sx - ox, sy - oy),
			'yaw_err_deg': math.degrees(wrap(sth - oth)),
			'odom_chi2': odom_chi2,
			'curve': 1 if flags.get(cur, False) else 0,
		})
		if nxt is None:
			break
		cur = j
	return rows


def write_series_csv(dump_path, out_path):
	"""Schreibt pose_series als CSV neben den Dump."""
	rows = pose_series(dump_path)
	if not rows:
		return False
	with open(out_path, 'w', newline='') as f:
		w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
		w.writeheader()
		w.writerows(rows)
	return True


def ghost_stats(landmarks_csv, pair_thresh_m=1.5, min_count=5):
    """Doppelkartierungs-Metrik aus <dump>_landmarks.csv.

    Gleichklassige, etablierte (count >= min_count) Landmarkenpaare
    naeher als pair_thresh_m sind Geister-Duplikate: physikalische
    Kegel stehen deutlich weiter auseinander. Viele Geister => die
    Assoziation verliert Kegel bei Drift und kartiert sie neu
    (positive Rueckkopplung, Kurven-Ausbruch).
    """
    import os
    if not os.path.exists(landmarks_csv):
        return {}
    est = []
    with open(landmarks_csv) as f:
        for r in csv.DictReader(f):
            if int(r['count']) >= min_count:
                est.append((float(r['x']), float(r['y']), r['class']))
    pairs = 0
    for i in range(len(est)):
        for j in range(i + 1, len(est)):
            if est[i][2] != est[j][2]:
                continue
            if math.hypot(est[i][0] - est[j][0],
                          est[i][1] - est[j][1]) < pair_thresh_m:
                pairs += 1
    return {'lm_established': len(est), 'ghost_pairs': pairs}


def print_table(metrics):
	if 'error' in metrics:
		print('FEHLER: ' + metrics['error'])
		return
	rows = [
		('Posen / Landmarken', '%d / %d' % (metrics['n_poses'],
											metrics['n_landmarks'])),
		('Kanten odom / lm', '%d / %d' % (metrics['n_odom_edges'],
										  metrics['n_lm_edges'])),
		('Pfadlaenge [m]', '%.1f' % metrics.get('path_length_m', float('nan'))),
		('chi2/DoF odom  (med/mean)', '%.2f / %.2f' % (
			metrics.get('chi2_odom_med', float('nan')),
			metrics.get('chi2_odom_mean', float('nan')))),
		('chi2/DoF lm    (med/mean)', '%.2f / %.2f' % (
			metrics.get('chi2_lm_med', float('nan')),
			metrics.get('chi2_lm_mean', float('nan')))),
		('LM-Residuum med/p95 [m]', '%.3f / %.3f' % (
			metrics.get('lm_res_med_m', float('nan')),
			metrics.get('lm_res_p95_m', float('nan')))),
		('Divergenz max / final [m]', '%.2f / %.2f' % (
			metrics.get('div_max_m', float('nan')),
			metrics.get('div_final_m', float('nan')))),
		('Divergenz Kurve  max/med [m]', '%.2f / %.2f' % (
			metrics.get('div_curve_max_m', float('nan')),
			metrics.get('div_curve_med_m', float('nan')))),
		('Divergenz Gerade max/med [m]', '%.2f / %.2f' % (
			metrics.get('div_straight_max_m', float('nan')),
			metrics.get('div_straight_med_m', float('nan')))),
		('Yaw-Fehler max| / final [deg]', '%.1f / %.1f' % (
			metrics.get('yaw_err_max_deg', float('nan')),
			metrics.get('yaw_err_final_deg', float('nan')))),
		('Etablierte LM / Geister-Paare', '%s / %s' % (
			metrics.get('lm_established', '-'),
			metrics.get('ghost_pairs', '-'))),
	]
	for label, val in rows:
		print('%-32s %s' % (label, val))


def main():
	ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
	ap.add_argument('dump', help='Pfad zur .g2o-Dump-Datei')
	ap.add_argument('--json', action='store_true', help='JSON statt Tabelle')
	ap.add_argument('--series', action='store_true',
					help='zusaetzlich <dump>_series.csv mit Pro-Pose-Verlauf')
	args = ap.parse_args()
	metrics = analyze(args.dump)
	if args.json:
		json.dump(metrics, sys.stdout, indent=2)
		print()
	else:
		print_table(metrics)
	if args.series:
		out = args.dump.rsplit('.', 1)[0] + '_series.csv'
		if write_series_csv(args.dump, out):
			print('Serien-CSV: %s' % out)
		else:
			print('Serien-CSV nicht moeglich (zu wenig Daten)')
	return 0 if 'error' not in metrics else 1


if __name__ == '__main__':
	sys.exit(main())
