#!/usr/bin/env python3
"""Synthetischer GT-Benchmark: Sweep ueber noise_config-Varianten.

Fuer jede Rausch-Konfiguration:
  1. modifizierte noise_config.yaml erzeugen (Overrides auf die Basisdatei)
  2. apply_noise.py damit in ein lauf-eigenes data/-Verzeichnis laufen
	 lassen (GT bleibt unveraendert, odometry_noisy.csv /
	 cone_observations_noisy.csv sind reproduzierbar je Konfig)
  3. testdata.launch.py headless abspielen (Dump zunächst containerlokal
	 unter /tmp, danach Kopie ins Ergebnisverzeichnis)
  4. GT-Auswertung mit evaluate_synthetic.py (ATE, Yaw-Fehler,
	 Landmarken-Fehler/Phantome/Duplikate) + Zeile in results.csv

Vordefinierte Konfigurationen überschreiben bei Bedarf
`noise_config.yaml`. `baseline` nutzt die Datei unverändert; ihre Werte
stellen ein synthetisches Stressprofil dar, keine aus den Realdaten
abgeleitete Rauschverteilung. Die Testkonfigurationen variieren einzelne
Fehlerquellen und Kombinationen davon.

  baseline        unveränderte noise_config.yaml (synthetisches Stressprofil)
  baseline_s43    dasselbe Profil mit anderem Seed
  odom_only       Odometrie-Defaults, Kegel minimal (sigma 0.01 m / 0.002 rad)
  cones_only      Kegel-Defaults, Odometrie minimal (inkl. kleinem Drift)
  dist_2x/4x      Distanz-Sigma 0.3 / 0.6 m (4x = 3sigma ueber den Gates)
  bearing_2x/3x   Bearing-Sigma 0.03 / 0.045 rad (3x: 3sigma ~2 m bei 15 m)
  dropout_50/60   Dropout 0.5 / 0.6 (Bestaetigungsgrenze)
  fp_high         False-Positive-Rate 0.05 (Tracker-Last, kaum Graph-Effekt)
  drift_2x/4x/8x  Yaw-Drift 0.002 / 0.004 / 0.008 rad/s (8x ~ 35 deg Gesamt)
  scale_2x/4x     scale_error 0.02 / 0.04 (4 % ~ 9 m auf 230 m)
  combined_limit  kombinierte Fehlerquellen im mittleren Stressbereich
  combined_break  starkes kombiniertes Stressprofil

Voraussetzungen (im Container graph-slam-dev):
  - einmalig `colcon build` (testdata.launch.py kennt graph_slam_params)
  - GT-Daten vorhanden (werden sonst automatisch generiert)
  - Python-Pakete des Generators: pip install -r
	/workspace/tools/testdata_generator/requirements.txt

Beispiele:
  python3 /workspace/tools/sweep/run_sim_sweep.py
  python3 /workspace/tools/sweep/run_sim_sweep.py --configs baseline,drift_4x
  python3 /workspace/tools/sweep/run_sim_sweep.py --dry-run
  python3 /workspace/tools/sweep/run_sim_sweep.py --analyze-existing \
	  --results-dir /workspace/sweep_results_sim/<dir>
"""

import argparse
import csv
import datetime
import os
import shutil
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_dump import analyze, ghost_stats  # noqa: E402
from evaluate_synthetic import evaluate, write_eval_series_csv  # noqa: E402
from run_sweep import LaunchRun, fnum, write_params_yaml  # noqa: E402

GEN_DIR = '/workspace/tools/testdata_generator'
DEFAULT_GT_DIR = '/workspace/data/testdata/generated'

CONFIGS = {
	'baseline': {},
	'baseline_s43': {'seed': 43},
	'odom_only': {
		'cones.distance_sigma_m': 0.01, 'cones.bearing_sigma_rad': 0.002,
		'cones.pixel_sigma_px': 0.5, 'cones.dropout_probability': 0.001,
		'cones.false_positive_rate': 0.001,
	},
	'cones_only': {
		'odom.position_sigma_m': 0.005, 'odom.yaw_sigma_rad': 0.0005,
		'odom.drift_yaw_rate_rad_s': 0.0002, 'odom.scale_error': 0.002,
	},
	# Kegel-Distanz: Limit bei ~0.6 m (3sigma = 1.8 m > Assoziations-Gates)
	'dist_2x': {'cones.distance_sigma_m': 0.3},
	'dist_4x': {'cones.distance_sigma_m': 0.6},
	# Kegel-Bearing: Limit bei ~0.045 rad (3sigma ~ 2 m lateral bei 15 m)
	'bearing_2x': {'cones.bearing_sigma_rad': 0.03},
	'bearing_3x': {'cones.bearing_sigma_rad': 0.045},
	# Dropouts: ab ~0.6 bestaetigt ein Grossteil der Kegel nicht mehr
	'dropout_50': {'cones.dropout_probability': 0.5},
	'dropout_60': {'cones.dropout_probability': 0.6},
	# Phantom-Last: Phantome bestaetigen praktisch nie -> Tracker-Stress
	'fp_high': {'cones.false_positive_rate': 0.05},
	# Yaw-Drift: 0.008 rad/s x 76 s ~ 35 deg Gesamtdrift
	'drift_2x': {'odom.drift_yaw_rate_rad_s': 0.002},
	'drift_4x': {'odom.drift_yaw_rate_rad_s': 0.004},
	'drift_8x': {'odom.drift_yaw_rate_rad_s': 0.008},
	# Skalenfehler: 4 % ~ 9 m auf der 230-m-Strecke
	'scale_2x': {'odom.scale_error': 0.02},
	'scale_4x': {'odom.scale_error': 0.04},
	# Kombinierte Fehlerquellen im mittleren Stressbereich
	'combined_limit': {
		'odom.drift_yaw_rate_rad_s': 0.002, 'odom.scale_error': 0.02,
		'cones.distance_sigma_m': 0.3, 'cones.bearing_sigma_rad': 0.03,
		'cones.dropout_probability': 0.5,
		'cones.false_positive_rate': 0.02,
	},
	# Kombiniertes Stressprofil mit hohen Fehlerwerten
	'combined_break': {
		'odom.drift_yaw_rate_rad_s': 0.008, 'odom.scale_error': 0.04,
		'cones.distance_sigma_m': 0.6, 'cones.bearing_sigma_rad': 0.045,
		'cones.dropout_probability': 0.6,
		'cones.false_positive_rate': 0.05,
	},
}

RESULT_COLUMNS = [
	'name', 'noise_overrides',
	'n_poses', 'n_gt_poses', 'poses_dropped', 'poses_unmatched',
	'ate_mean_m', 'ate_std_m', 'ate_max_m', 'ate_final_m', 'ate_rmse_m',
	'ate_rmse_se2_m',
	'noisy_ate_rmse_m', 'noisy_ate_max_m', 'noisy_yaw_max_abs_deg',
	'yaw_err_mean_abs_deg', 'yaw_err_std_deg', 'yaw_err_max_abs_deg',
	'n_landmarks', 'lm_established', 'gt_cones',
	'lm_matched', 'lm_unmatched', 'lm_duplicates', 'gt_missed',
	'lm_err_mean_m', 'lm_err_med_m', 'lm_err_std_m', 'lm_err_p95_m',
	'lm_err_max_m',
	'chi2_odom_med', 'chi2_lm_med', 'ghost_pairs',
	'log_chi2', 'log_lm_res_med_m', 'log_lm_res_p95_m',
	'run_ok', 'notes',
]


def write_noise_yaml(base_path, overrides, out_path):
	"""noise_config.yaml kopieren und verschachtelte Overrides anwenden.

	Benoetigt pyyaml (vom Generator ohnehin vorausgesetzt); wirft bei
	unbekannten Schluesselnamen, damit Tippfehler nicht still versanden.
	"""
	import yaml
	with open(base_path) as f:
		cfg = yaml.safe_load(f)
	for dotted, val in overrides.items():
		parts = dotted.split('.')
		node = cfg
		for p in parts[:-1]:
			if p not in node:
				raise RuntimeError('unbekannter noise_config-Schluessel: %s'
								   % dotted)
			node = node[p]
		if parts[-1] not in node:
			raise RuntimeError('unbekannter noise_config-Schluessel: %s'
							   % dotted)
		node[parts[-1]] = val
	with open(out_path, 'w') as f:
		yaml.safe_dump(cfg, f, sort_keys=False)


def ensure_gt(gt_dir, dry_run):
	"""GT-Daten erzeugen, falls noch nicht vorhanden."""
	needed = ['odometry_gt.csv', 'cones_gt.csv', 'cone_observations_gt.csv']
	if all(os.path.exists(os.path.join(gt_dir, n)) for n in needed):
		return True
	print('GT-Daten fehlen in %s -> generate_testdata.py wird ausgefuehrt'
		  % gt_dir)
	if dry_run:
		return True
	cmd = ['python3', os.path.join(GEN_DIR, 'generate_testdata.py'),
		   '--track', '/workspace/data/testdata/skidpad.yaml',
		   '--out-dir', gt_dir, '--no-plots']
	res = subprocess.run(cmd, capture_output=True, text=True)
	if res.returncode != 0:
		print('FEHLER beim Generieren:\n' + res.stdout[-2000:]
			  + res.stderr[-2000:])
		print('Ggf. Abhaengigkeiten installieren: pip install -r '
			  '/workspace/tools/testdata_generator/requirements.txt')
		return False
	return all(os.path.exists(os.path.join(gt_dir, n)) for n in needed)


def check_environment(args):
	ok = True
	if not os.path.exists('/opt/ros/humble/setup.bash'):
		print('FEHLER: /opt/ros/humble nicht gefunden - das Skript muss IM '
			  'Container laufen (docker exec -it graph-slam-dev bash).')
		ok = False
	if not os.path.exists('/workspace/install/setup.bash'):
		print('FEHLER: /workspace/install/setup.bash fehlt -> einmalig '
			  '"colcon build" im Container.')
		ok = False
	else:
		installed = ('/workspace/install/graph_slam/share/graph_slam/launch/'
					 'testdata.launch.py')
		try:
			with open(installed) as f:
				if 'graph_slam_params' not in f.read():
					print('FEHLER: installierte testdata.launch.py kennt '
						  'graph_slam_params noch nicht -> "colcon build".')
					ok = False
		except OSError:
			print('FEHLER: %s nicht lesbar -> colcon build?' % installed)
			ok = False
	try:
		import numpy  # noqa: F401
		import yaml  # noqa: F401
	except ImportError as e:
		print('FEHLER: Python-Paket fehlt (%s) -> pip install -r '
			  '/workspace/tools/testdata_generator/requirements.txt' % e)
		ok = False
	if not os.path.exists(args.base_noise_config):
		print('FEHLER: Basis-noise_config nicht gefunden: %s'
			  % args.base_noise_config)
		ok = False
	if not os.path.exists(args.base_params):
		print('FEHLER: Basis-params.yaml nicht gefunden: %s'
			  % args.base_params)
		ok = False
	return ok


def preflight_clean():
	"""False, wenn noch ROS-Prozesse frueherer Laeufe laufen."""
	out = subprocess.run(['pgrep', '-af', 'testdata_replay_node|graph_slam'
						 '_node|ros2 launch'],
						 capture_output=True, text=True)
	procs = [l for l in out.stdout.splitlines()
			 if l.strip() and 'pgrep' not in l]
	if not procs:
		return True
	print('FEHLER: Es laufen noch ROS-Prozesse frueherer Laeufe:')
	for line in procs:
		print('    %s' % line)
	print('Bitte zuerst beenden:  kill <pid>')
	return False


def run_config(name, overrides, args, results_dir):
	run_dir = os.path.join(results_dir, name)
	data_dir = os.path.join(run_dir, 'data')
	slam_yaml = os.path.join(run_dir, 'params_slam.yaml')
	inner = ('source /opt/ros/humble/setup.bash && '
			 'source /workspace/install/setup.bash && '
			 'exec ros2 launch graph_slam testdata.launch.py '
			 'data_dir:=%s playback_rate:=%s graph_slam_params:=%s '
			 'rviz:=false'
			 % (data_dir, fnum(args.playback_rate), slam_yaml))

	print('=== %s' % name)
	if args.dry_run:
		print('    noise: %s' % ('; '.join('%s=%s' % kv for kv in
			  sorted(overrides.items())) or '(Defaults)'))
		print('    %s' % inner)
		return None

	os.makedirs(data_dir, exist_ok=True)
	noise_yaml = os.path.join(run_dir, 'noise_config_used.yaml')
	write_noise_yaml(args.base_noise_config, overrides, noise_yaml)

	# 1. Verrauschte Daten erzeugen. apply_noise.py schreibt nur die
	# noisy-CSVs; der Replay-Node laedt zusaetzlich odometry_gt.csv,
	# cone_observations_gt.csv und cones_gt.csv aus data_dir ->
	# unveraendert aus dem GT-Verzeichnis kopieren.
	gen = subprocess.run(
		['python3', os.path.join(GEN_DIR, 'apply_noise.py'),
		 '--config', noise_yaml,
		 '--in-dir', args.gt_dir, '--out-dir', data_dir],
		capture_output=True, text=True)
	if gen.returncode != 0:
		print('    FEHLER in apply_noise.py:\n' + gen.stderr[-1000:])
		return None
	for gt_name in ('odometry_gt.csv', 'cone_observations_gt.csv',
					'cones_gt.csv'):
		src = os.path.join(args.gt_dir, gt_name)
		dst = os.path.join(data_dir, gt_name)
		if not os.path.exists(dst):
			if not os.path.exists(src):
				print('    FEHLER: GT-Datei fehlt: %s' % src)
				return None
			shutil.copyfile(src, dst)

	# 2. SLAM-Params: Basis + Dump nach /tmp (Mount-Drossel vermeiden)
	tmp_dump_dir = os.path.join('/tmp/graph_slam_sim', name)
	os.makedirs(tmp_dump_dir, exist_ok=True)
	write_params_yaml(args.base_params, slam_yaml, 1.0, tmp_dump_dir)

	cmd = ['bash', '-c', inner]
	with open(os.path.join(run_dir, 'launch_cmd.txt'), 'w') as f:
		f.write(inner + '\n')

	run = LaunchRun(cmd, os.path.join(run_dir, 'launch.log'))
	run.start()
	notes = ''
	killed = False
	started = time.monotonic()
	timeout_s = args.max_run_minutes * 60.0
	try:
		while not run.finished.wait(timeout=15.0):
			elapsed = time.monotonic() - started
			rc = run.proc.poll()
			if rc is not None:
				notes = ('Launch beendet (exit=%d) ohne "Replay finished"'
						 % rc)
			elif run.node_died.is_set():
				notes = 'ein Node-Prozess ist gestorben'
			if rc is not None or run.node_died.is_set():
				print('    %s' % notes)
				for line in run.lines[-15:]:
					print('    | %s' % line.rstrip())
				break
			if elapsed > timeout_s:
				notes = 'TIMEOUT nach %.0f min' % args.max_run_minutes
				print('    %s' % notes)
				break
			print('    ... %4.0f s: %s' % (elapsed, run.progress()),
				  flush=True)
	except KeyboardInterrupt:
		print('    abgebrochen (Ctrl+C) - Launch wird beendet')
		notes = 'ABGEBROCHEN'
	finally:
		killed = run.shutdown(0.0 if notes else args.grace_s)
	if killed:
		notes = (notes + '; ' if notes else '') + 'SIGKILL noetig'

	# 3. Dumps aus /tmp kopieren
	for fname in ('graph_dump.g2o', 'graph_dump_landmarks.csv'):
		src = os.path.join(tmp_dump_dir, fname)
		if os.path.exists(src):
			shutil.copyfile(src, os.path.join(run_dir, fname))

	# 4. Auswertung
	dump = os.path.join(run_dir, 'graph_dump.g2o')
	if os.path.exists(dump):
		metrics, series = evaluate(
			dump, os.path.join(run_dir, 'graph_dump_landmarks.csv'),
			os.path.join(args.gt_dir, 'odometry_gt.csv'),
			os.path.join(args.gt_dir, 'cones_gt.csv'),
			os.path.join(data_dir, 'odometry_noisy.csv'))
		if 'error' not in metrics:
			write_eval_series_csv(
				series, os.path.join(run_dir, 'graph_dump_gteval_series.csv'))
		cons = analyze(dump)
		for k in ('chi2_odom_med', 'chi2_lm_med'):
			if k in cons:
				metrics[k] = cons[k]
		metrics.update(ghost_stats(os.path.join(
			run_dir, 'graph_dump_landmarks.csv')))
	else:
		metrics = {'error': 'kein Dump'}

	log_chi2, log_med, log_p95 = run.last_optimize_stats()
	row = {col: metrics.get(col) for col in RESULT_COLUMNS}
	row.update({
		'name': name,
		'noise_overrides': '; '.join('%s=%s' % kv
									 for kv in sorted(overrides.items())),
		'log_chi2': log_chi2,
		'log_lm_res_med_m': log_med,
		'log_lm_res_p95_m': log_p95,
		'run_ok': 0 if ('error' in metrics or notes) else 1,
		'notes': '; '.join(x for x in (metrics.get('error'), notes) if x),
	})
	return row


def append_result(csv_path, row):
	write_header = not os.path.exists(csv_path)
	with open(csv_path, 'a', newline='') as f:
		w = csv.DictWriter(f, fieldnames=RESULT_COLUMNS)
		if write_header:
			w.writeheader()
		w.writerow({k: row.get(k) for k in RESULT_COLUMNS})


def print_summary(csv_path):
	with open(csv_path) as f:
		rows = list(csv.DictReader(f))
	ok = [r for r in rows if r.get('run_ok') == '1']
	if not ok:
		print('Keine erfolgreichen Laeufe.')
		return
	ok.sort(key=lambda r: float(r.get('ate_rmse_m') or 'inf'))
	print('\n=== Trajektorie (SLAM vs. Eingang vs. GT) ===')
	head = ('%-18s %9s %9s %9s %7s %9s %9s' % (
		'Konfig', 'slam_rmse', 'slam_max', 'in_rmse', 'besser%', 'yaw_max',
		'in_yaw_max'))
	print(head)
	print('-' * len(head))
	for r in ok:
		def g(k):
			v = r.get(k)
			return float(v) if v not in (None, '') else float('nan')
		slam_rmse = g('ate_rmse_m')
		in_rmse = g('noisy_ate_rmse_m')
		impr = (100.0 * (1.0 - slam_rmse / in_rmse)
				if in_rmse and in_rmse == in_rmse else float('nan'))
		print('%-18s %9.3f %9.3f %9.3f %+6.0f%% %9.1f %9.1f' % (
			r['name'], slam_rmse, g('ate_max_m'), in_rmse, impr,
			g('yaw_err_max_abs_deg'), g('noisy_yaw_max_abs_deg')))
	print('\n=== Karte (Landmarken vs. GT) ===')
	head = ('%-18s %5s %5s %6s %7s %7s %8s %8s %8s' % (
		'Konfig', 'n_lm', 'n_gt', 'match', 'phantom', 'duplik', 'gt_fehlt',
		'err_med', 'err_max'))
	print(head)
	print('-' * len(head))
	for r in ok:
		def g(k):
			v = r.get(k)
			return float(v) if v not in (None, '') else float('nan')
		print('%-18s %5s %5s %6s %7s %7s %8s %8.3f %8.3f' % (
			r['name'], r.get('lm_established') or '-',
			r.get('gt_cones') or '-', r.get('lm_matched') or '-',
			r.get('lm_unmatched') or '-', r.get('lm_duplicates') or '-',
			r.get('gt_missed') or '-',
			g('lm_err_med_m'), g('lm_err_max_m')))
	print('\nSpalten: slam_*/in_* = SLAM-Ergebnis / verrauschte Eingangs-'
		  'Odometrie, jeweils gegen Ground Truth. besser%% = (1 -\n'
		  '  slam_rmse/in_rmse)*100; positiv = SLAM naeher an GT als der\n'
		  '  rohe Input, negativ = SLAM verschlechtert den Input.\n'
		  '  phantom = Landmarke ohne GT-Kegel, duplik = zusaetzliche\n'
		  '  Landmarke auf bereits beanspruchtem GT-Kegel.')


def main():
	ap = argparse.ArgumentParser(
		description='Synthetischer GT-Benchmark-Sweep (im Container)')
	ap.add_argument('--configs', default=','.join(CONFIGS.keys()),
					help='Komma-Liste aus: ' + ', '.join(CONFIGS.keys()))
	ap.add_argument('--set', action='append', default=[],
					help='zusaetzlicher Override fuer ALLE Konfigs, '
					'z.B. --set odom.scale_error=0.03 (wiederholbar)')
	ap.add_argument('--gt-dir', default=DEFAULT_GT_DIR)
	ap.add_argument('--base-noise-config', default=os.path.join(
		GEN_DIR, 'noise_config.yaml'))
	ap.add_argument('--base-params', default='/workspace/src/graph_slam/'
					'config/params.yaml')
	ap.add_argument('--playback-rate', type=float, default=30.0)
	ap.add_argument('--grace-s', type=float, default=6.0)
	ap.add_argument('--max-run-minutes', type=float, default=10.0)
	ap.add_argument('--results-dir', default=None)
	ap.add_argument('--dry-run', action='store_true')
	ap.add_argument('--analyze-existing', action='store_true',
					help='Dumps im results-dir erneut gegen GT auswerten')
	args = ap.parse_args()

	if args.results_dir is None:
		stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
		args.results_dir = os.path.join('/workspace/sweep_results_sim', stamp)
	csv_path = os.path.join(args.results_dir, 'results.csv')

	if args.analyze_existing:
		if os.path.exists(csv_path):
			os.remove(csv_path)
		for name in sorted(os.listdir(args.results_dir)):
			run_dir = os.path.join(args.results_dir, name)
			dump = os.path.join(run_dir, 'graph_dump.g2o')
			if not os.path.isdir(run_dir) or not os.path.exists(dump):
				continue
			metrics, series = evaluate(
				dump, os.path.join(run_dir, 'graph_dump_landmarks.csv'),
				os.path.join(args.gt_dir, 'odometry_gt.csv'),
				os.path.join(args.gt_dir, 'cones_gt.csv'),
				os.path.join(run_dir, 'data', 'odometry_noisy.csv'))
			if 'error' not in metrics:
				write_eval_series_csv(series, os.path.join(
					run_dir, 'graph_dump_gteval_series.csv'))
			cons = analyze(dump)
			for k in ('chi2_odom_med', 'chi2_lm_med'):
				if k in cons:
					metrics[k] = cons[k]
			metrics.update(ghost_stats(os.path.join(
				run_dir, 'graph_dump_landmarks.csv')))
			row = {col: metrics.get(col) for col in RESULT_COLUMNS}
			row.update({'name': name, 'noise_overrides': '',
						'run_ok': 0 if 'error' in metrics else 1,
						'notes': metrics.get('error', 're-analysiert')})
			append_result(csv_path, row)
		print_summary(csv_path)
		return 0

	extra = {}
	for spec in args.set:
		key, _, val = spec.partition('=')
		if not key or not val:
			raise SystemExit('--set erwartet schluessel=wert: %r' % spec)
		try:
			extra[key] = float(val)
		except ValueError:
			extra[key] = val

	selected = [c.strip() for c in args.configs.split(',') if c.strip()]
	unknown = [c for c in selected if c not in CONFIGS]
	if unknown:
		raise SystemExit('Unbekannte Konfiguration(en): %s (bekannt: %s)'
						 % (', '.join(unknown), ', '.join(CONFIGS)))

	if not args.dry_run:
		if not check_environment(args):
			return 2
		if not ensure_gt(args.gt_dir, args.dry_run):
			return 2
		if not preflight_clean():
			return 2

	os.makedirs(args.results_dir, exist_ok=True)
	print('%d Laeufe geplant, Ergebnisse: %s' % (len(selected),
												 args.results_dir))
	for cfg_name in selected:
		overrides = dict(CONFIGS[cfg_name])
		overrides.update(extra)
		row = run_config(cfg_name, overrides, args, args.results_dir)
		if row is not None:
			append_result(csv_path, row)
			print('    -> run_ok=%s ate_rmse=%s lm_dup=%s' % (
				row['run_ok'],
				'%.3f' % row['ate_rmse_m']
				if isinstance(row.get('ate_rmse_m'), float) else '-',
				row.get('lm_duplicates')))
	if not args.dry_run:
		print_summary(csv_path)
	return 0


if __name__ == '__main__':
	sys.exit(main())
