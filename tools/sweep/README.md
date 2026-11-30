# Parameter-Sweep (Extrinsik + Messrauschen) und GT-Benchmark

## Synthetischer GT-Benchmark (`run_sim_sweep.py` + `evaluate_synthetic.py`)

Sim-to-Real-Gap-Test: Der Track `data/testdata/skidpad.yaml` liefert
Ground Truth (Trajektorie + Kegelpositionen); `apply_noise.py` verrauscht
sie parametrierbar. Der Sweep faehrt eine Reihe von Rausch-Konfigurationen
und wertet den optimierten Graphen **direkt gegen die Wahrheit** aus —
damit trennt sich "das System kann mit einfachen Daten nicht umgehen" von
"die Realdaten-Kalibrierung stimmt nicht".

Laeuft **im Container** (Voraussetzungen: `colcon build` nach Aenderungen
an `testdata.launch.py`; Generator-Abhaengigkeiten
`pip install -r /workspace/tools/testdata_generator/requirements.txt`):

```bash
# Voller Satz (18 Konfigurationen, ~40 min)
python3 /workspace/tools/sweep/run_sim_sweep.py

# Teilmenge / eigene Overrides / Vorab-Check
python3 /workspace/tools/sweep/run_sim_sweep.py --configs baseline,drift_4x
python3 /workspace/tools/sweep/run_sim_sweep.py --configs baseline --set odom.scale_error=0.03
python3 /workspace/tools/sweep/run_sim_sweep.py --dry-run
```

`baseline` verwendet unverändert `tools/testdata_generator/noise_config.yaml`.
Die Datei setzt Position-/Yaw-Rauschen auf 0.02 m bzw. 0.002 rad, Yaw-Drift
auf 0.008 rad/s, Skalierungsfehler auf 4 %, Distanz-/Bearing-Rauschen auf
0.6 m bzw. 0.045 rad, Dropouts auf 60 % und False Positives auf 0.05 pro
Frame. Das ist ein synthetisches Stressprofil und keine aus den Realdaten
abgeleitete Baseline. `baseline_s43` verwendet dasselbe Profil mit anderem
Zufalls-Seed. Die übrigen Konfigurationen variieren einzelne Fehlerquellen
oder kombinieren sie:

| Konfig | Wert | System-Grenze, an der er ausgerichtet ist |
|---|---|---|
| `dist_2x/4x` | 0.3 / 0.6 m | 3sigma > tracker_association_gate (1.2 m) und pending_confirm_radius (0.75 m) |
| `bearing_2x/3x` | 0.03 / 0.045 rad | laterale Streuung r*sigma bei 15 m: 3sigma ~ 2 m > Gates |
| `dropout_50/60` | 0.5 / 0.6 | Bestaetigungswahrscheinlichkeit (min_seen=3 in 0.6 s) kippt |
| `fp_high` | 0.05 | Phantome bestaetigen praktisch nie -> Tracker-Last-Test |
| `drift_2x/4x/8x` | 0.002-0.008 rad/s | 8x ~ 35 deg Gesamtdrift: Re-Assoziation nach einer Runde bricht |
| `scale_2x/4x` | 2 % / 4 % | 4 % ~ 9 m Streckung auf 230 m |
| `combined_limit` | alles moderat (2-3x) | kombinierte Fehlerquellen im mittleren Stressbereich |
| `combined_break` | alles ans Limit | starkes kombiniertes Stressprofil |

Dazu: `baseline_s43` (Seed-Replikation), `odom_only` / `cones_only`
(jeweils die andere Fehlerquelle minimal, nie 0).

Metriken (`evaluate_synthetic.py`, pro Lauf auch einzeln aufrufbar):

| Metrik | Bedeutung |
|---|---|
| `ate_mean/std/max/rmse/final` | Positionsfehler SLAM vs. GT im gemeinsamen Startframe (Pose 0 fixiert) |
| `ate_rmse_se2_m` | ATE nach SE(2)-Umeyama-Ausrichtung (nur Verformung, ohne Frame-Offset) |
| `yaw_err_*` | Orientierungsfehler in Grad |
| `poses_dropped` | verlorene Odometrie-Frames (Zuordnung laeuft ueber die Roh-Odometrie-Kette gegen odometry_noisy.csv, nicht ueber Indizes) |
| `lm_err_*` | Landmarkenfehler zum naechsten GT-Kegel gleicher Klasse (Gate 1.5 m) |
| `lm_unmatched` | Phantome (z. B. aus False Positives) |
| `lm_duplicates` | GT-Kegel mit >1 Landmarke (Doppelkartierung) |
| `gt_missed` | nie kartierte GT-Kegel |

Pro Lauf: `data/` (verwendete verrauschte CSVs), `noise_config_used.yaml`,
`params_slam.yaml`, `launch_cmd.txt`, `launch.log`, `graph_dump.g2o`,
`graph_dump_landmarks.csv`, `graph_dump_gteval_series.csv` (Fehlerverlauf
pro Pose). Gesamttabelle: `results.csv`, Zusammenfassung sortiert nach
ATE-RMSE.

`noisy_ate_rmse_m` und `noisy_yaw_max_abs_deg` beschreiben die verrauschte
Eingangsodometrie als Referenz. `besser%` vergleicht den ATE-RMSE des
SLAM-Ergebnisses mit diesem Eingangsfehler: positiv bedeutet einen
niedrigeren Positionsfehler nach SLAM, negativ einen höheren. Landmarken-
Fehler, Phantome, Duplikate und verfehlte Ground-Truth-Kegel beschreiben
davon unabhängig die Kartenqualität. Die Kennzahlen gelten jeweils für die
ausgewählte synthetische Konfiguration.

## Metriken (`analyze_dump.py`)

Wertet einen Graph-Dump (`graph_dump.g2o`, siehe `dump_graph_path`) ohne
Ground Truth aus:

| Metrik | Bedeutung |
|---|---|
| `chi2_odom_med`, `chi2_lm_med` | Chi2 pro Freiheitsgrad (Median). Bei korrekten Kovarianzen ~1; deutlich < 1 = Sigmas zu gross, > 1 = zu klein oder Messmodell falsch |
| `lm_res_med_m` / `lm_res_p95_m` | euklidisches Landmarken-Residuum |
| `div_max_m`, `div_final_m` | Abstand SLAM-Trajektorie zur reinen Odometrie (aus den EDGE_SE2-Messungen verkettet) |
| `div_curve_*`, `div_straight_*` | dieselbe Divergenz, getrennt nach Kurven- (Kruemmung > 0.04 rad/m, Radius < 25 m) und Geradeaus-Abschnitten |

Einzelnen Dump auswerten:

```bash
python3 tools/sweep/analyze_dump.py graph_dump.g2o [--json] [--series]
```

`--series` schreibt `<dump>_series.csv`: pro Pose Divergenz, **Yaw-Fehler**
und Chi2 der ankommenden Odom-Kante. Der Yaw-Fehler-Verlauf ist der
sensitivste Sensor fuer den Kurven-Ausbruch: Landmarken-Kanten verdrehen
die Trajektorie mit kleinen, gleichgerichteten Residuen, die im
Chi2-Median unsichtbar sind, aber kumulativ wirken. `yaw_err_max_deg`
saettigt bei 180 Grad; besser diskriminiert der Wert an festen Posen
frueh im Verlauf — dafuer vergleicht `compare_series.py` alle Serien-
CSVs eines Ergebnisverzeichnisses an waehlbaren Checkpoints:

```bash
python3 tools/sweep/compare_series.py /workspace/sweep_results/<dir> \
    --checkpoints 800,1100,1400,1700
```

## Sweep (`run_sweep.py`)

Laeuft **im Container** (`graph-slam-dev`). Einmalig nach dem Pull/Rebuild
noetig, damit das Launch-Argument `graph_slam_params` installiert ist:

```bash
docker exec -it graph-slam-dev bash -ic "colcon build"
```

Stufenplan (Parameteranzahl klein halten):

```bash
# 1. Bracketing: welche Seite zieht die Kurve heraus? (3 Laeufe)
#    ACHTUNG: k=0.01 und k=100 sind absichtlich extreme Diagnose-Werte
#    (100x kleinere/groessere Sigmas), KEINE Kandidaten-Einstellungen.
python3 /workspace/tools/sweep/run_sweep.py --stage bracket

# 2. OFAT um den Nominalpunkt (pitch 3-7, yaw -2..+2, k 0.5/1/2; 11 Laeufe).
#    Der erste Lauf (pitch5_yaw0_k1_dy0) ist der Nominalpunkt und unter-
#    scheidet sich per Definition nicht von der Basis-Konfiguration.
python3 /workspace/tools/sweep/run_sweep.py --stage ofat

# 3. Verfeinerung nur auf den Parametern mit Hebelwirkung
#    (negative Wertelisten brauchen =-Schreibweise: --yaw=-6,-5,-4,-3)
python3 /workspace/tools/sweep/run_sweep.py --stage custom \
	--pitch 4.5,5,5.5 --yaw 0 --sigma-scale 0.75,1

# 4. Kombinationen / weitere Parameter:
#    --extra-axis  = Launch-Parameter des Replay-Nodes (z. B.
#                    real_speed_scale, depth_is_range, camera_offset_x)
#    --yaml-axis   = params.yaml-Key des graph_slam_node (z. B.
#                    tracker_process_noise, robust_delta)
#    beide wiederholbar, kartesisches Produkt mit der Stufen-Auswahl
python3 /workspace/tools/sweep/run_sweep.py --stage custom \
	--pitch 5 --yaw=-9,-4,0 --sigma-scale 1 \
	--extra-axis real_speed_scale:0.978,1.0
```

Ein Lauf dauert bei `playback_rate=30` so lange wie die Aufnahme selbst;
das Skript meldet alle 30 s den Fortschritt (Posenzahl). Erst wenn
"Replay finished" im Log erscheint, wird der finale Dump ausgewertet und
eine Zeile in `results.csv` geschrieben — vorheriges Abbrechen erzeugt
keine Ergebniszeile. Ctrl+C ist sicher: der laufende Launch wird sauber
beendet (fruehere Versionen liessen ihn als Waise weiterlaufen; das
Skript bricht ausserdem ab, wenn noch ROS-Prozesse frueherer Laeufe
aktiv sind, weil sonst zwei Replay-Nodes gleichzeitig `/odom` publizieren
und die Daten vermischen).

Vorher Kommandos pruefen: `--dry-run`. Nur Dumps neu auswerten:
`--analyze-existing --results-dir <dir>`.

Pro Lauf wird unter `/workspace/sweep_results/<zeitstempel>/<name>/`
abgelegt: `params_sweep.yaml` (verwendete Parameter), `launch_cmd.txt`
(volles Launch-Kommando), `launch.log`, `graph_dump.g2o`,
`graph_dump_landmarks.csv`, `graph_dump_series.csv`. Die Gesamttabelle
landet in `results.csv` desselben Verzeichnisses; am Ende wird eine nach
max. Yaw-Fehler sortierte Zusammenfassung gedruckt.

Während des Replay-Laufs wird der Graph-Dump containerlokal unter
`/tmp/graph_slam_sweep/<name>/` geschrieben und nach dem Lauf in das
Ergebnisverzeichnis kopiert.

## Interpretation / Fallstricke

- **`--playback-rate` innerhalb eines Vergleichs konstant lassen.** Werte
  ueber 30 Hz sind nur zum Screenen: Wenn der Optimierer nicht mithält,
  gehen Frames verloren und die Laeufe sind nicht mehr vergleichbar. Finale
  Zahlen bei 30 Hz (Echtzeit).
- **Konsistenz-Check gegen Overfitting:** Ein Parametersatz, der
  `div_curve_max_m` senkt, aber `chi2_lm_med` weiter von 1 weg schiebt,
  passt sich nur diesen einen Datensatz an. Beide Metriken muessen sich
  gemeinsam verbessern.
- Nur das **Verhaeltnis** Odometrie- zu Messgewicht ist identifizierbar;
  der Sweep skaliert deshalb alle vier `meas_sigma_*` gemeinsam mit `k`
  und laesst `odom_info_*` als Anker fix.
- `robust_kernel`, Stabilisierungs-, Tracker- und Assoziations-Parameter
  waehrend des Sweeps nicht veraendern, sonst mischen sich die Effekte.

## Abgrenzung

Die übrigen Einzelprüfungen im Verzeichnis untersuchen CSV-Zeitstempel,
Sensordaten und Messgeometrie unabhängig von den beiden Sweep-Abläufen. Sie
sind keine Schritte des hier beschriebenen Benchmarks; die laufbaren
Parameter- und Simulations-Sweeps sowie die Graph-Dump-Auswertung sind oben
dokumentiert.
