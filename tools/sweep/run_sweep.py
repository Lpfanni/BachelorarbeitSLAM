#!/usr/bin/env python3
"""Parameter-Sweep fuer den Realdaten-Replay (Extrinsik + Messrauschen).

Laeuft IM Docker-Container (graph-slam-dev). Pro Parameterkombination:
  1. temporaeres params.yaml erzeugen (Basis: config/params.yaml, die vier
	 meas_sigma_* werden mit dem Skalierungsfaktor k multipliziert,
	 dump_graph_path zeigt nach /tmp - /workspace ist ein gemountetes
	 Windows-Volume, synchrone Dumps dorthin wuerden den SLAM-Timer
	 blockieren und Frames kosten; Kopie ins Ergebnisverzeichnis erst
	 nach dem Lauf)
  2. `ros2 launch graph_slam realdata.launch.py` headless starten
  3. auf "Replay finished" warten, Grace-Zeit fuer den letzten Dump,
	 Launch per SIGINT beenden
  4. Dump mit analyze_dump.py auswerten, Zeile in results.csv anhaengen

Sweep-Stufen (Parameteranzahl klein halten!):
  --stage bracket : sigma_scale in {0.01, 1, 100}, Rest nominal.
					Extremwert-Diagnose: k=100 ~= reine Odometrie
					(Landmarken praktisch ohne Gewicht), k=0.01 =
					Landmarken dominieren. NICHT als Kandidaten-Einstellung
					gedacht, sondern um zu sehen, welche Seite die
					Trajektorie in der Kurve herauszieht. 3 Laeufe.
  --stage ofat    : One-Factor-At-A-Time um den Nominalpunkt:
					pitch {3,4,5,6,7}, yaw {-2,-1,0,1,2}, k {0.5,1,2}.
					11 Laeufe (Nominalpunkt geteilt).
  --stage custom  : volles kartesisches Produkt der --pitch/--yaw/
					--sigma-scale/--offset-y-Listen.

Nominalpunkt: pitch=5.0, yaw=0.0, offset_y=0.0, k=1.0 (N12-Messung).

Voraussetzung: nach der Launch-Aenderung (graph_slam_params-Argument)
einmalig `colcon build` im Container.

Wichtig: --playback-rate fuer alle Laeufe eines Vergleichs GLEICH lassen.
Werte > 30 kuerzen die Laufzeit, aber der Optimierer muss mithalten
(sonst verlorene Frames => nicht vergleichbar). Fuer finale Zahlen 30
(Echtzeit) verwenden; hoehere Raten nur zum Screenen.

Laufzeit: Ein Lauf dauert bei playback_rate=30 so lange wie die Aufnahme
selbst. Ctrl+C ist sicher: der laufende Launch wird trotzdem sauber
beendet und der Lauf als ABGEBROCHEN markiert.

Kombinations-Sweeps (Interaktionen) ueber zusaetzliche Achsen:
  --extra-axis  sweeped einen Launch-Parameter des Replay-Nodes
				(z. B. real_speed_scale, depth_is_range, camera_offset_x)
  --yaml-axis   sweeped einen params.yaml-Key des graph_slam_node
				(z. B. tracker_process_noise, robust_delta)
Beide sind wiederholbar und bilden das kartesische Produkt mit der
Stufen-Auswahl.

Beispiele:
  python3 /workspace/tools/sweep/run_sweep.py --stage bracket
  python3 /workspace/tools/sweep/run_sweep.py --stage ofat --playback-rate 30
  python3 /workspace/tools/sweep/run_sweep.py --stage custom \
	  --pitch 4,5,6 --yaw=-1,0,1 --sigma-scale 1
  (Negative Wertelisten brauchen die =-Schreibweise: --yaw=-1,0,1 -
  sonst interpretiert argparse die Liste als Option.)
  python3 /workspace/tools/sweep/run_sweep.py --stage custom \
	  --pitch 5 --yaw=-9,-4,0 --sigma-scale 1 \
	  --extra-axis real_speed_scale:0.978,1.0
  python3 /workspace/tools/sweep/run_sweep.py --stage custom \
	  --pitch 5 --yaw 0 --sigma-scale 1 \
	  --yaml-axis tracker_process_noise:0.05,0.1,0.3
  python3 /workspace/tools/sweep/run_sweep.py --dry-run --stage ofat
  python3 /workspace/tools/sweep/run_sweep.py --analyze-existing \
	  --results-dir /workspace/sweep_results/20261103_171500
"""

import argparse
import csv
import datetime
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_dump import analyze, ghost_stats, write_series_csv  # noqa: E402

NOMINAL = {'pitch': 5.0, 'yaw': 0.0, 'sigma_scale': 1.0, 'offset_y': 0.0}

# Parameter im graph_slam_node, die der Sweep ueber das YAML setzt.
SIGMA_KEYS = [
	'meas_sigma_longitudinal_base_m',
	'meas_sigma_longitudinal_per_m',
	'meas_sigma_lateral_base_m',
	'meas_sigma_lateral_per_m',
]

RESULT_COLUMNS = [
	'name', 'pitch_deg', 'yaw_deg', 'sigma_scale', 'offset_y_m',
	'n_poses', 'n_landmarks', 'n_lm_edges', 'path_length_m',
	'chi2_odom_med', 'chi2_odom_mean', 'chi2_lm_med', 'chi2_lm_mean',
	'lm_res_med_m', 'lm_res_p95_m',
	'div_max_m', 'div_final_m',
	'div_curve_max_m', 'div_curve_med_m',
	'div_straight_max_m', 'div_straight_med_m',
	'yaw_err_max_deg', 'yaw_err_final_deg',
	'lm_established', 'ghost_pairs',
	'log_chi2', 'log_lm_res_med_m', 'log_lm_res_p95_m',
	'extra', 'run_ok', 'notes',
]


def fmt(v):
	"""Kompakte, pfadtaugliche Darstellung eines Parameterwerts."""
	return ('%g' % v).replace('-', 'm').replace('.', 'p')


def fnum(v):
	"""Float fuer Launch-Args: immer mit Dezimalpunkt.

	'%g' % 30.0 ergibt '30' -> ROS parst das als Integer, der Node
	deklariert den Parameter aber als double und stirbt mit
	InvalidParameterTypeException. repr(30.0) = '30.0' ist sicher.
	"""
	return repr(float(v))


def combo_name(c):
	name = 'pitch%s_yaw%s_k%s_dy%s' % (
		fmt(c['pitch']), fmt(c['yaw']), fmt(c['sigma_scale']),
		fmt(c['offset_y']))
	for key, val in sorted(c.get('extra', {}).items()):
		name += '_%s%s' % (key.replace('real_', '').replace('camera_', ''),
						   fmt(val) if isinstance(val, float) else val)
	for key, val in sorted(c.get('yaml', {}).items()):
		short = key.replace('tracker_', 'trk_')
		name += '_%s%s' % (short, fmt(val) if isinstance(val, float) else val)
	return name


def parse_axes(specs):
	"""'name:v1,v2,...'-Liste -> [(name, [v1, v2, ...])].

	Werte werden als float geparsed, wenn moeglich, sonst als String
	 durchgereicht (z. B. depth_is_range:true).
	"""
	axes = []
	for spec in specs or []:
		key, _, values = spec.partition(':')
		if not key or not values:
			raise SystemExit('Achsen-Spezifikation ungueltig: %r '
							 '(erwartet name:v1,v2,...)' % spec)
		vals = []
		for v in values.split(','):
			try:
				vals.append(float(v))
			except ValueError:
				vals.append(v)
		axes.append((key.strip(), vals))
	return axes


def expand_combos(args):
	if args.stage == 'bracket':
		base = [dict(NOMINAL, sigma_scale=k) for k in (0.01, 1.0, 100.0)]
	elif args.stage == 'ofat':
		combos = {tuple(sorted(NOMINAL.items())): dict(NOMINAL)}
		grid = {
			'pitch': [float(v) for v in args.pitch.split(',')],
			'yaw': [float(v) for v in args.yaw.split(',')],
			'sigma_scale': [float(v) for v in args.sigma_scale.split(',')],
			'offset_y': [float(v) for v in args.offset_y.split(',')],
		}
		for key, values in grid.items():
			for v in values:
				c = dict(NOMINAL)
				c[key] = v
				combos[tuple(sorted(c.items()))] = c
		base = sorted(combos.values(), key=lambda c: (
			c['pitch'] != NOMINAL['pitch'],
			c['yaw'] != NOMINAL['yaw'],
			c['sigma_scale'] != NOMINAL['sigma_scale'],
			c['offset_y'] != NOMINAL['offset_y'],
			c['pitch'], c['yaw'], c['sigma_scale'], c['offset_y']))
	else:
		# custom: kartesisches Produkt
		base = []
		for p in [float(v) for v in args.pitch.split(',')]:
			for y in [float(v) for v in args.yaw.split(',')]:
				for k in [float(v) for v in args.sigma_scale.split(',')]:
					for dy in [float(v) for v in args.offset_y.split(',')]:
						base.append({'pitch': p, 'yaw': y,
									 'sigma_scale': k, 'offset_y': dy})
	# Zusaetzliche Achsen (Launch-Args bzw. YAML-Keys) als Produkt auf
	# jede Basis-Kombination anwenden.
	extra_axes = parse_axes(args.extra_axis)
	yaml_axes = parse_axes(args.yaml_axis)
	combos = []
	for c in base:
		variants = [(dict(c), {}, {})]
		for key, vals in extra_axes:
			variants = [(cc, {**ex, key: v}, ym)
						for cc, ex, ym in variants for v in vals]
		for key, vals in yaml_axes:
			variants = [(cc, ex, {**ym, key: v})
						for cc, ex, ym in variants for v in vals]
		for cc, ex, ym in variants:
			# Kopie pro Variante: alle Tupel teilen sonst dasselbe
			# Combo-Dict und die letzte Achsenbelegung wuerde alle
			# ueberschreiben.
			variant = dict(cc)
			variant['extra'] = ex
			variant['yaml'] = ym
			combos.append(variant)
	return combos


def write_params_yaml(base_path, out_path, sigma_scale, dump_dir,
					  yaml_overrides=None):
	"""Basis-YAML kopieren, Sigma-Werte skalieren, Dump-Parameter setzen.

	Bewusst ohne pyyaml: Zeilenbasierte Ersetzung der bekannten Schluessel,
	damit Kommentare und Struktur erhalten bleiben und keine zusaetzliche
	Python-Abhaengigkeit im Container noetig ist. yaml_overrides setzt
	beliebige weitere Keys; der Typ (int/float) folgt dem Originalwert.
	"""
	with open(base_path) as f:
		text = f.read()
	for key, val in (yaml_overrides or {}).items():
		pat = re.compile(r'^(\s*%s:\s*)(\S+)(.*)$' % re.escape(key), re.M)
		m = pat.search(text)
		if not m:
			raise RuntimeError('YAML-Key %s nicht in %s gefunden'
							   % (key, base_path))
		if isinstance(val, str):
			new = val
		elif '.' in m.group(2) or 'e' in m.group(2).lower():
			new = fnum(val)
		else:
			new = str(int(val))
		text, n = pat.subn(lambda mm: '%s%s%s' % (mm.group(1), new,
											  mm.group(3)), text, count=1)
		if n != 1:
			raise RuntimeError('YAML-Key %s nicht eindeutig ersetzt' % key)
	for key in SIGMA_KEYS:
		pat = re.compile(r'^(\s*%s:\s*)([0-9.eE+-]+)(.*)$' % key, re.M)
		m = pat.search(text)
		if not m:
			raise RuntimeError('Schluessel %s nicht in %s gefunden'
							   % (key, base_path))
		# fnum statt '%g': 0.30 * 100 = 30.0 darf nicht als '30' (Integer)
		# im YAML landen - der Node deklariert double und wuerde mit
		# InvalidParameterTypeException sterben. round() gegen Float-
		# Artefakte wie 30.000000000000004.
		scaled = round(float(m.group(2)) * sigma_scale, 9)
		text, n = pat.subn(lambda mm: '%s%s%s' % (mm.group(1), fnum(scaled),
												  mm.group(3)), text,
						   count=1)
		if n != 1:
			raise RuntimeError('Schluessel %s nicht eindeutig ersetzt' % key)
	overrides = {
		'dump_graph_interval_s': '2.0',
		'dump_graph_path': '"%s"' % os.path.join(dump_dir, 'graph_dump'),
	}
	for key, val in overrides.items():
		pat = re.compile(r'^(\s*%s:\s*).*$' % key, re.M)
		text, n = pat.subn('%s%s' % (r'\g<1>', val), text, count=1)
		if n != 1:
			raise RuntimeError('Schluessel %s nicht gefunden' % key)
	with open(out_path, 'w') as f:
		f.write(text)


def extras_string(combo):
	"""Zusaetzliche Achsen als kompakten 'k=v;k=v'-String fuer results.csv."""
	parts = ['%s=%s' % (k, v) for k, v in sorted(combo.get('extra', {}).items())]
	parts += ['%s=%s' % (k, v) for k, v in sorted(combo.get('yaml', {}).items())]
	return ';'.join(parts)


class LaunchRun:
	"""Ein Replay-Lauf: Prozessgruppe + Log-Reader-Thread."""

	def __init__(self, cmd, log_path):
		self.cmd = cmd
		self.log_path = log_path
		self.lines = []
		self.finished = threading.Event()
		self.node_died = threading.Event()

	def _reader(self, stream):
		# buffering=1 (zeilengepuffert): das Log liegt auch bei Abbruch des
		# Sweep-Skripts vollstaendig auf der Platte.
		with open(self.log_path, 'w', buffering=1) as logf:
			for line in iter(stream.readline, ''):
				self.lines.append(line)
				logf.write(line)
				if 'Replay finished' in line:
					self.finished.set()
				# Ein toter Node beendet den Launch nicht zwingend (der
				# andere Node laeuft weiter) - aber der Lauf ist wertlos.
				if 'process has died' in line:
					self.node_died.set()

	def start(self):
		self.proc = subprocess.Popen(
			self.cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
			text=True, bufsize=1, preexec_fn=os.setsid)
		self.thread = threading.Thread(
			target=self._reader, args=(self.proc.stdout,), daemon=True)
		self.thread.start()

	def stop(self, sig=signal.SIGINT):
		try:
			os.killpg(os.getpgid(self.proc.pid), sig)
		except ProcessLookupError:
			pass

	def shutdown(self, grace_s):
		"""Grace abwarten, dann Launch beenden (SIGINT, sonst SIGKILL).

		Muss in JEDEM Fall laufen (auch bei KeyboardInterrupt): der Launch
		laeuft in einer eigenen Prozessgruppe und wuerde sonst als Waise
		weiterlaufen und bei Folgelaeufen auf denselben Topics publizieren.
		Rueckgabe: True wenn SIGKILL noetig war.
		"""
		time.sleep(grace_s)
		self.stop(signal.SIGINT)
		try:
			self.proc.wait(timeout=30)
			return False
		except subprocess.TimeoutExpired:
			self.stop(signal.SIGKILL)
			self.proc.wait(timeout=10)
			return True
		finally:
			self.thread.join(timeout=5)

	def progress(self):
		"""Kurzstatus fuer die Warteschleife (Posenzahl aus letztem
		'optimize done'-Log)."""
		pat = re.compile(r'optimize done: poses=(\d+)')
		for line in reversed(self.lines):
			m = pat.search(line)
			if m:
				return 'poses=%s' % m.group(1)
		return 'noch keine Optimierung'

	def last_optimize_stats(self):
		"""Letzte 'optimize done'-Zeile: (chi2, res_median, res_p95)."""
		pat = re.compile(
			r'optimize done:.*chi2=([0-9.eE+-]+)\s+lm-residual '
			r'median=([0-9.eE+-]+)\s+p95=([0-9.eE+-]+)')
		for line in reversed(self.lines):
			m = pat.search(line)
			if m:
				return tuple(float(v) for v in m.groups())
		return (None, None, None)


def run_combo(combo, args, results_dir):
	name = combo_name(combo)
	run_dir = os.path.join(results_dir, name)
	os.makedirs(run_dir, exist_ok=True)
	# Dump waehrend des Laufs NICHT direkt ins Ergebnisverzeichnis:
	# /workspace ist im Container ein gemountetes Windows-Volume, dessen
	# synchrone Schreibzugriffe den SLAM-Timer-Thread merklich blockieren
	# (verlorene Frames, weniger Posen). Erst container-lokal nach /tmp
	# dumpen und nach dem Lauf kopieren.
	tmp_dump_dir = os.path.join('/tmp/graph_slam_sweep', name)
	os.makedirs(tmp_dump_dir, exist_ok=True)
	yaml_path = os.path.join(run_dir, 'params_sweep.yaml')
	write_params_yaml(args.base_params, yaml_path, combo['sigma_scale'],
					  tmp_dump_dir, combo.get('yaml'))

	launch_args = [
		'graph_slam_params:=%s' % yaml_path,
		'real_data_csv:=%s' % args.csv,
		'camera_pitch_deg:=%s' % fnum(combo['pitch']),
		'camera_yaw_deg:=%s' % fnum(combo['yaw']),
		'camera_offset_y:=%s' % fnum(combo['offset_y']),
		'playback_rate:=%s' % fnum(args.playback_rate),
		'rviz:=false',
	]
	for key, val in sorted(combo.get('extra', {}).items()):
		launch_args.append('%s:=%s' % (
			key, fnum(val) if isinstance(val, float) else val))
	if args.extra_args:
		launch_args.extend(args.extra_args.split())
	inner = ('source /opt/ros/humble/setup.bash && '
			 'source /workspace/install/setup.bash && '
			 'exec ros2 launch graph_slam realdata.launch.py %s'
			 % ' '.join(launch_args))
	cmd = ['bash', '-c', inner]
	# Selbstdokumentierender Lauf: der volle Befehl (inkl. --extra-args,
	# die nicht im Laufnamen stehen) liegt im Ergebnisverzeichnis.
	with open(os.path.join(run_dir, 'launch_cmd.txt'), 'w') as f:
		f.write(inner + '\n')

	print('=== %s : pitch=%g yaw=%g k=%g dy=%g%s' % (
		name, combo['pitch'], combo['yaw'], combo['sigma_scale'],
		combo['offset_y'],
		('  [' + extras_string(combo) + ']') if extras_string(combo)
		else ''))
	if args.dry_run:
		print('    %s' % inner)
		return None

	run = LaunchRun(cmd, os.path.join(run_dir, 'launch.log'))
	run.start()
	timeout_s = args.max_run_minutes * 60.0
	notes = ''
	killed = False
	started = time.monotonic()
	try:
		# In 30-s-Schritten warten: Fortschritt sichtbar, Ctrl+C wird
		# zeitnah verarbeitet, ein toter Launch wird sofort erkannt.
		while not run.finished.wait(timeout=30.0):
			elapsed = time.monotonic() - started
			rc = run.proc.poll()
			if rc is not None:
				notes = ('Launch beendet (exit=%d) ohne "Replay finished"'
						 % rc)
			elif run.node_died.is_set():
				notes = 'ein Node-Prozess ist gestorben'
			if rc is not None or run.node_died.is_set():
				print('    %s' % notes)
				print('    --- letzte Logzeilen (%s) ---' % run.log_path)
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
		# Bei Abbruch/Timeout keine Grace: der Dump ist ohnehin
		# unvollstaendig. Sonst Grace = letzte Optimierung + Dump-Intervall.
		killed = run.shutdown(0.0 if notes else args.grace_s)
	if killed:
		notes = (notes + '; ' if notes else '') + 'SIGKILL noetig'

	# Dumps aus /tmp ins Ergebnisverzeichnis kopieren (einmalig nach dem
	# Lauf, also ausserhalb des zeitkritischen Pfads).
	for fname in ('graph_dump.g2o', 'graph_dump_landmarks.csv'):
		src = os.path.join(tmp_dump_dir, fname)
		if os.path.exists(src):
			shutil.copyfile(src, os.path.join(run_dir, fname))

	dump = os.path.join(run_dir, 'graph_dump.g2o')
	if os.path.exists(dump):
		metrics = analyze(dump)
		metrics.update(ghost_stats(os.path.join(
			run_dir, 'graph_dump_landmarks.csv')))
		write_series_csv(dump, os.path.join(run_dir, 'graph_dump_series.csv'))
	else:
		metrics = {'error': 'kein Dump'}
	log_chi2, log_med, log_p95 = run.last_optimize_stats()
	row = {
		'name': name,
		'pitch_deg': combo['pitch'],
		'yaw_deg': combo['yaw'],
		'sigma_scale': combo['sigma_scale'],
		'offset_y_m': combo['offset_y'],
		'extra': ';'.join(x for x in (extras_string(combo), args.extra_args)
						  if x),
		'log_chi2': log_chi2,
		'log_lm_res_med_m': log_med,
		'log_lm_res_p95_m': log_p95,
		'run_ok': 0 if ('error' in metrics or notes) else 1,
		'notes': '; '.join(x for x in (metrics.get('error'), notes) if x),
	}
	for col in RESULT_COLUMNS:
		if col not in row:
			row[col] = metrics.get(col)
	return row


def append_result(csv_path, row):
	write_header = not os.path.exists(csv_path)
	with open(csv_path, 'a', newline='') as f:
		w = csv.DictWriter(f, fieldnames=RESULT_COLUMNS)
		if write_header:
			w.writeheader()
		w.writerow({k: row.get(k) for k in RESULT_COLUMNS})


def preflight_clean():
	"""False, wenn noch Replay-/SLAM-Prozesse frueherer Laeufe laufen.

	Ueberlebende Prozesse publizieren weiter auf /odom und
	/slam/input/cones und wuerden die Messdaten aller Folgelaeufe
	verfaelschen (zwei Replay-Nodes = gemischte Odometrie).
	"""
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
	print('Bitte zuerst beenden, z.B. mit:  kill <pid>  (PIDs siehe oben)')
	print('Danach den Sweep erneut starten.')
	return False


def check_environment(args):
	"""Fangt die typischen Fehlkonfigurationen ab, BEVOR ein Lauf startet
	(sonst wartet die Warteschleife 30 min auf einen toten Launch)."""
	ok = True
	if not os.path.exists('/opt/ros/humble/setup.bash'):
		print('FEHLER: /opt/ros/humble/setup.bash nicht gefunden.')
		print('        Das Skript muss IM Container laufen:')
		print('        docker exec -it graph-slam-dev bash')
		ok = False
	if not os.path.exists('/workspace/install/setup.bash'):
		print('FEHLER: /workspace/install/setup.bash nicht gefunden -> '
			  'einmalig "colcon build" im Container ausfuehren.')
		ok = False
	else:
		installed_launch = ('/workspace/install/graph_slam/share/graph_slam'
							'/launch/realdata.launch.py')
		try:
			with open(installed_launch) as f:
				if 'graph_slam_params' not in f.read():
					print('FEHLER: Die installierte Launch-Datei kennt '
						  'graph_slam_params noch nicht -> einmalig '
						  '"colcon build" im Container ausfuehren.')
					ok = False
		except OSError:
			print('FEHLER: %s nicht lesbar -> colcon build?' %
				  installed_launch)
			ok = False
	if not os.path.exists(args.csv):
		print('FEHLER: Daten-CSV nicht gefunden: %s' % args.csv)
		ok = False
	if not os.path.exists(args.base_params):
		print('FEHLER: Basis-Params nicht gefunden: %s' % args.base_params)
		ok = False
	return ok


def print_summary(csv_path):
	with open(csv_path) as f:
		rows = list(csv.DictReader(f))
	ok = [r for r in rows if r.get('run_ok') == '1']
	if not ok:
		print('Keine erfolgreichen Laeufe.')
		return
	ok.sort(key=lambda r: float(r.get('yaw_err_max_deg') or 'inf'))
	print('\n=== Zusammenfassung (sortiert nach max. Yaw-Fehler) ===')
	head = ('%-36s %8s %8s %8s %8s %8s %7s' % (
		'name', 'yaw_max', 'chi2lm', 'div_curv', 'curv_med', 'lm_res',
		'ghosts'))
	print(head)
	print('-' * len(head))
	for r in ok:
		def g(k):
			v = r.get(k)
			return float(v) if v not in (None, '') else float('nan')
		print('%-36s %8.1f %8.2f %8.2f %8.2f %8.3f %7s' % (
			r['name'], g('yaw_err_max_deg'), g('chi2_lm_med'),
			g('div_curve_max_m'), g('div_curve_med_m'),
			g('lm_res_med_m'), r.get('ghost_pairs') or '-'))


def main():
	ap = argparse.ArgumentParser(
		description='Parameter-Sweep Realdaten-Replay (im Container)')
	ap.add_argument('--stage', choices=['bracket', 'ofat', 'custom'],
					default='ofat')
	ap.add_argument('--pitch', default='3,4,5,6,7',
					help='camera_pitch_deg, Komma-Liste')
	ap.add_argument('--yaw', default='-2,-1,0,1,2',
					help='camera_yaw_deg, Komma-Liste')
	ap.add_argument('--sigma-scale', default='0.5,1,2',
					help='Skalierungsfaktor k fuer meas_sigma_*')
	ap.add_argument('--offset-y', default='0.0',
					help='camera_offset_y, Komma-Liste')
	ap.add_argument('--csv', default='/workspace/data/rgb_1280/'
					'rgb_1280_detections_with_can_gyro.csv')
	ap.add_argument('--base-params', default='/workspace/src/graph_slam/'
					'config/params.yaml')
	ap.add_argument('--playback-rate', type=float, default=30.0)
	ap.add_argument('--grace-s', type=float, default=6.0,
					help='Wartezeit nach "Replay finished" (Dump abwarten)')
	ap.add_argument('--max-run-minutes', type=float, default=30.0)
	ap.add_argument('--extra-args', default='',
					help='zusaetzliche Launch-Args, fest fuer alle Laeufe, '
					'z.B. "camera_roll_deg:=1"')
	ap.add_argument('--extra-axis', action='append', default=[],
					help='zusaetzliche Sweep-Achse ueber Launch-Args '
					'(Replay-Node): --extra-axis real_speed_scale:0.96,1.0 '
					'(wiederholbar; Werte mit = bei negativen Listen)')
	ap.add_argument('--yaml-axis', action='append', default=[],
					help='zusaetzliche Sweep-Achse ueber params.yaml-Keys '
					'(graph_slam_node): --yaml-axis '
					'tracker_process_noise:0.05,0.3 (wiederholbar)')
	ap.add_argument('--results-dir', default=None,
					help='Default: /workspace/sweep_results/<Zeitstempel>')
	ap.add_argument('--dry-run', action='store_true',
					help='nur geplante Kommandos ausgeben')
	ap.add_argument('--analyze-existing', action='store_true',
					help='Dumps im results-dir erneut auswerten')
	args = ap.parse_args()

	if not args.dry_run and not args.analyze_existing:
		if not check_environment(args):
			return 2
		if not preflight_clean():
			return 2

	if args.results_dir is None:
		stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
		args.results_dir = os.path.join('/workspace/sweep_results', stamp)
	os.makedirs(args.results_dir, exist_ok=True)
	csv_path = os.path.join(args.results_dir, 'results.csv')

	if args.analyze_existing:
		# Volle Neuauswertung: die CSV kann ein veraltetes Spaltenschema
		# haben, deshalb neu schreiben statt anhaengen.
		if os.path.exists(csv_path):
			os.remove(csv_path)
		for name in sorted(os.listdir(args.results_dir)):
			dump = os.path.join(args.results_dir, name, 'graph_dump.g2o')
			if not os.path.exists(dump):
				continue
			metrics = analyze(dump)
			metrics.update(ghost_stats(os.path.join(
				args.results_dir, name, 'graph_dump_landmarks.csv')))
			write_series_csv(dump, os.path.join(args.results_dir, name,
												'graph_dump_series.csv'))
			row = {col: metrics.get(col) for col in RESULT_COLUMNS}
			row.update({'name': name, 'pitch_deg': math.nan,
						'yaw_deg': math.nan, 'sigma_scale': math.nan,
						'offset_y_m': math.nan,
						'run_ok': 0 if 'error' in metrics else 1,
						'notes': metrics.get('error', 're-analysiert')})
			append_result(csv_path, row)
		print_summary(csv_path)
		return 0

	combos = expand_combos(args)
	print('%d Laeufe geplant, Ergebnisse: %s' % (len(combos),
												 args.results_dir))
	for combo in combos:
		row = run_combo(combo, args, args.results_dir)
		if row is not None:
			append_result(csv_path, row)
			print('    -> run_ok=%s div_curve_max=%s chi2_lm_med=%s' % (
				row['run_ok'],
				'%.2f' % row['div_curve_max_m']
				if isinstance(row.get('div_curve_max_m'), float) else '-',
				'%.2f' % row['chi2_lm_med']
				if isinstance(row.get('chi2_lm_med'), float) else '-'))
	if not args.dry_run:
		print_summary(csv_path)
	return 0


if __name__ == '__main__':
	sys.exit(main())
