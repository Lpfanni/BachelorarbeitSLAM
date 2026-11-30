#!/usr/bin/env python3
"""Vergleicht die graph_dump_series.csv mehrerer Sweep-Laeufe an festen
Pose-Checkpoints (yaw_err_deg und div_m).

Der max. Yaw-Fehler saettigt bei 180 Grad und ist damit als Sweep-Metrik
stumpf; der Wert an fruehen, festen Posen (z. B. direkt nach der ersten
Kurve) diskriminiert viel besser. Checkpoints waehlt man am besten aus
dem Nominal-Serienverlauf (Kurvenpositionen).

Aufruf:
  python3 compare_series.py <results-dir> [--checkpoints 800,1100,1400]
"""

import argparse
import csv
import os


ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
ap.add_argument('results_dir')
ap.add_argument('--checkpoints', default='800,1100,1400,1700')
args = ap.parse_args()
root = args.results_dir
checkpoints = [int(c) for c in args.checkpoints.split(',')]
ref = checkpoints[0]
print("%-36s" % "Lauf", *["yaw@%d" % c for c in checkpoints],
      "   div@%d" % ref)
res = []
ref = checkpoints[0]
for name in sorted(os.listdir(root)):
	p = os.path.join(root, name, "graph_dump_series.csv")
	if not os.path.exists(p):
		continue
	rows = {int(r["pose_id"]): r for r in csv.DictReader(open(p))}
	vals = []
	for c in checkpoints:
		cand = [pid for pid in rows if abs(pid - c) <= 10]
		vals.append(float(rows[min(cand, key=lambda x: abs(x - c))]["yaw_err_deg"]) if cand else float("nan"))
	dref = [float(r["div_m"]) for pid, r in rows.items() if abs(pid - ref) <= 10]
	res.append((name, vals, dref[0] if dref else float("nan")))
res.sort(key=lambda x: abs(x[1][0]))
for name, vals, dref in res:
	print("%-36s" % name, *["%7.1f" % v for v in vals], "%8.1f" % dref)
