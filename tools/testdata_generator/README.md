# Testdaten-Generator für Graph SLAM

Erzeugt **künstliche Ground-Truth-Testdaten** (Odometrie + Kegelbeobachtungen)
aus einer Track-YAML-Datei (z.B. `data/testdata/skidpad.yaml`) und verrauscht
sie optional und parametrierbar.

**Wichtig:** Dieses Tool ist bewusst **komplett entkoppelt vom ROS-Workspace**.
Es liegt außerhalb von `src/`, hat keinerlei CMake-/colcon-Anbindung und läuft
als reines Python-Host-Tool. Die einzige Schnittstelle zum ROS-System ist das
unten dokumentierte CSV-Format in `data/testdata/generated/`, das der
`testdata_replay_node` (C++) einliest und als ROS-2-Topics abspielt.

## Installation

```bash
pip install -r requirements.txt
```

## Verwendung

### 1. Ground Truth erzeugen

```bash
python generate_testdata.py \
  --track ../../data/testdata/skidpad.yaml \
  --out-dir ../../data/testdata/generated
```

Wichtige Parameter:

| Parameter         | Default | Bedeutung                                    |
|-------------------|---------|----------------------------------------------|
| `--speed`         | 3.0     | Konstante Fahrgeschwindigkeit [m/s]          |
| `--laps`          | 2       | Anzahl der erzeugten Runden                  |
| `--rate`          | 30.0    | Abtastrate [Hz]                              |
| `--sensor-range`  | 15.0    | Max. Kegel-Sichtweite [m]                    |
| `--fov-deg`       | 60.0    | Halber Sichtwinkel [deg]                     |
| `--img-width`     | 1280    | Bildbreite des Pinhole-Modells [px]          |
| `--img-height`    | 720     | Bildhöhe des Pinhole-Modells [px]            |
| `--focal-px`      | 700.0   | Pinhole-Brennweite [px]                      |
| `--no-plots`      | –       | PNG-Plots überspringen                       |

Der Fahrpfad wird aus den Kegelpositionen abgeleitet: Der Generator passt
Kreise an die beiden Skidpad-Ringe an und verbindet sie zu einer geschlossenen
Figur-8-Mittellinie.

### 2. Rauschen anwenden

```bash
python apply_noise.py \
  --in-dir ../../data/testdata/generated \
  --plot
```

Alle Rauschparameter stehen in `noise_config.yaml`:

- **Odometrie**: weißes Gauß-Rauschen auf Position/Yaw, akkumulierender
  **Yaw-Drift** (`drift_yaw_rate_rad_s`) und **Skalenfehler** (`scale_error`)
- **Kegel**: Gauß-Rauschen auf Distanz/Bearing/Pixel, **Dropouts**
  (`dropout_probability`) und **False Positives** (`false_positive_rate`,
  Phantom-Kegel der Klasse `unknown`)
- `seed`: fester Zufalls-Seed → reproduzierbare Datensätze
- `enabled: false` → Byte-identische Kopien der GT-CSVs ohne Rauschen; das
  Skript verifiziert die Identität automatisch

Die mitgelieferte Konfiguration ist ein synthetisches Stressprofil
(0.008 rad/s Yaw-Drift, 4 % Skalenfehler, 0.6 m Distanzrauschen und 60 %
Dropouts), keine aus den realen Messdaten abgeleitete Rauschverteilung.

Für einen SLAM-Test mit systematischem Odometriefehler müssen
`drift_yaw_rate_rad_s` und/oder `scale_error` ungleich null sein. Die
mitgelieferten Werte sind `0.008 rad/s` und `0.04`; mit beiden Werten auf
null bleibt das weiße Rauschen erhalten, aber es entsteht kein systematischer
Drift. Die zugehörigen Graph-Parameter stehen in
`src/graph_slam/config/params.yaml` (u. a. `odom_info_pos`,
`odom_info_yaw` und `meas_sigma_*`).

### 3. Ergebnis prüfen (ohne ROS)

Die Plots unter `data/testdata/generated/plots/` zeigen:

- `track_and_path.png` — Kegel (farbcodiert), Mittellinie, Trajektorie
- `observations_sample.png` — Stichprobe der Kegelbeobachtungen mit Sichtkegel
- `odometry_gt_vs_noisy.png` — GT- vs. verrauschte Trajektorie (mit `--plot`)

### 4. In ROS abspielen

Siehe Haupt-README: `ros2 launch graph_slam testdata.launch.py`

## CSV-Formate

### `cones_gt.csv` — Ground-Truth-Kegelpositionen (Frame `map`)

```
cone_id, x, y, z, class
```

`class` ∈ `orange | blue | yellow` (Sichtbarkeitsklassen aus der Track-YAML;
`invisible`/`timekeeping` werden herausgefiltert).

### `odometry_gt.csv` / `odometry_noisy.csv` — Trajektorie (Frame `map`)

```
timestamp_s, x, y, z, qx, qy, qz, qw, vx, yaw_rate
```

- `timestamp_s`: relativ, ab 0 (Sekunden, float)
- Quaternion aus Yaw (z=0, planare Fahrt)
- `vx`: Vorwärtsgeschwindigkeit [m/s], `yaw_rate` [rad/s]

### `cone_observations_gt.csv` / `cone_observations_noisy.csv`

```
timestamp_s, cone_id, class, u_px, v_px, distance_m, bearing_rad, x_rel, y_rel
```

- Pro Zeitschritt eine Zeile pro sichtbarem Kegel
- `u_px, v_px`: Pixelkoordinaten im Kamerabild (Pinhole-Modell)
- `distance_m, bearing_rad`: Entfernung und Richtungswinkel im Fahrzeugframe
- `x_rel, y_rel`: Kegelposition relativ zum Fahrzeug (x vorwärts, y links),
  Frame `base_link_gt`
- False Positives haben `class=unknown` und IDs ab 100000

## Kodierungskonventionen (ROS-Replay)

Der `testdata_replay_node` kodiert Beobachtungen als
`visualization_msgs/MarkerArray` auf `/slam/input/cones` (Frame
`base_link_gt`):

- `marker.pose.position` = (x_rel, y_rel, 0)
- `marker.ns` = Kegelklasse (`orange`/`blue`/`yellow`/`unknown`)
- `marker.id` = cone_id
- `marker.scale.y` = u_px, `marker.scale.z` = v_px (Pixelkoordinaten;
  `scale.x` = 0.3 m Kegeldurchmesser)

Weitere Topics: `/odom` (verrauscht, SLAM-Input), `/gt/odom` und `/gt/markers`
(Ground Truth), TF `map → base_link_gt`.
