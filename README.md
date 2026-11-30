# Graph-SLAM mit ROS 2 Humble

Dieses Repository enthält ein planar arbeitendes, kegelbasiertes Graph-SLAM-System sowie Replay-, Testdaten- und Auswertungswerkzeuge. Der SLAM-Kern ist C++17 und verwendet ROS 2 Humble, g2o, Eigen und CMake/colcon. Docker stellt die Entwicklungsumgebung bereit.

## Repository-Übersicht

- `src/graph_slam/`: ROS-2-Paket mit `graph_slam_node`, CSV-Replay-Node, Launch-Dateien und Parametern.
- `tools/testdata_generator/`: Python-Werkzeuge zur Erzeugung synthetischer Ground-Truth- und verrauschter CSV-Daten.
- `tools/sweep/`: Realdaten- und Simulations-Sweeps, Graph-Dump-Analyse sowie GT-Auswertung.
- `data/testdata/skidpad.yaml`: Trackbeschreibung für den synthetischen Datengenerator.
- `data/testdata/generated/`: generierte Testdaten und Plots.
- `sweep_results/` und `sweep_results_sim/`: Ergebnisverzeichnisse der Sweeps.
- `build/`, `install/`, `log/`: von colcon erzeugte Verzeichnisse.

Die SLAM- und Replay-Nodes, ihre ROS-Schnittstellen und der Datenfluss sind in [ARCHITEKTUR.md](ARCHITEKTUR.md) beschrieben. Anleitungen für die Sweep-Werkzeuge stehen in [tools/sweep/README.md](tools/sweep/README.md), für die synthetischen Daten in [tools/testdata_generator/README.md](tools/testdata_generator/README.md).

## Setup mit Docker

Vom Repository-Stammverzeichnis aus Image bauen und Container starten:

```bash
docker compose build
docker compose up -d
docker exec -it graph-slam-dev bash
```

### Im Container: Workspace vorbereiten

```bash
# ROS 2 Environment sourcen
source /opt/ros/humble/setup.bash

# Abhängigkeiten installieren
rosdep install --from-paths src -i -y

# Build
colcon build

# Setup
source install/setup.bash
```

### Replay starten

Zum Abspielen synthetischer oder realer Daten die jeweiligen Schritte unten verwenden. Die Launch-Dateien setzen die Parameter und Topic-Remappings.

### Synthetische Testdaten (Ground Truth + Rauschen)

Unter `tools/testdata_generator/` liegt ein **vom ROS-Build entkoppeltes**
Python-Tool, das aus der Track-YAML (`data/testdata/skidpad.yaml`) einen
geschlossenen Fahrpfad (Figur-8-Mittellinie) und dazu passende
Kegelbeobachtungen generiert und sie parametrierbar verrauscht:

```bash
# Im Container (oder lokal mit Python 3 + numpy/pyyaml/matplotlib)
cd /workspace/tools/testdata_generator
pip install -r requirements.txt

# 1. Ground Truth erzeugen -> data/testdata/generated/*.csv + Plots
python3 generate_testdata.py --track /workspace/data/testdata/skidpad.yaml \
  --out-dir /workspace/data/testdata/generated

# 2. Rauschen anwenden (Parameter in noise_config.yaml, enabled:false = GT)
python3 apply_noise.py --in-dir /workspace/data/testdata/generated --plot
```

Abspielen und in RViz vergleichen (GT grün vs. SLAM-Schätzung rot):

```bash
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
ros2 launch graph_slam testdata.launch.py rviz:=true
```

Der Replay-Node publiziert: `/odom` (verrauschte Odometrie = SLAM-Input),
`/gt/odom` + `/gt/markers` (Ground Truth: Kegel klassenfarbig, Pfad grün),
`/slam/input/cones` (verrauschte Kegelbeobachtungen, Frame `base_link_gt`),
TF `map → base_link_gt`. Der `GraphSlamNode` schätzt daraus Landmarken und
publiziert sie auf `/slam/cones`. Details zu CSV-Formaten und
Kodierungskonventionen: `tools/testdata_generator/README.md`.

Automatisierter Benchmark mit GT-Auswertung über eine Reihe von
Rausch-Konfigurationen (ATE, Landmarken-Fehler, Duplikate u. a.):

```bash
# Im Container, nach einmaligem "colcon build"
python3 /workspace/tools/sweep/run_sim_sweep.py
```

Details: `tools/sweep/README.md`.

### Reale Aufnahmen zur Laufzeit verarbeiten

Die Anpassung realer Oak-D-Daten erfolgt im C++-Node `testdata_replay_node`.
Es wird direkt die rohe Detektionsdatei gelesen; es ist keine Python-
Vorverarbeitung und keine erzeugte Zwischen-CSV für den SLAM-Pfad notwendig.
Die Messdaten sind nicht im Repository enthalten; ersetze den Beispielpfad
mit dem Pfad zu einer eigenen CSV-Datei im Container.

```bash
ros2 launch graph_slam realdata.launch.py \
  real_data_csv:=/path/to/detections.csv \
  rviz:=true
```

Der Real-Launch liest die Detektions-CSV direkt ein. Er benötigt
`frame_index`, `timestamp_sec`, `class_name`, `confidence`, `cx` und `cy`;
Tiefe (`depth_roi_median_m` oder `depth_center_m`), `speed_mps` sowie
`yaw_rate_rad_s` bzw. `gyro_rate_z` werden verwendet, wenn vorhanden. Eine
Gyro-Spalte kann mit `tools/merge_gyro_into_detections.py` aus CAN-Daten
hinzugefügt werden. Sensorwerte müssen aus derselben Aufnahme stammen.

Der C++-Adapter führt beim Laden der Aufnahme aus:

- bevorzugt `depth_roi_median_m`, ersatzweise `depth_center_m` verwenden,
- Confidence- und Tiefengrenzen anwenden,
- `blue_cone`, `yellow_cone` und `large_orange_cone` normalisieren,
- Pixel/Tiefe in die SLAM-Konvention `x vorwärts, y links` umrechnen,
- Geschwindigkeit und Yaw-Rate bzw. Lenkwinkel/Radstand zur Odometrie integrieren,
- pro RGB-Frame eine Odometrie und pro gültiger Detektion eine Landmarkmessung
  erzeugen.

Yaw-Quellen in Prioritätsreihenfolge: `yaw_rate_rad_s` [rad/s],
`gyro_rate_z` [deg/s], danach Lenkwinkel plus Bicycle-Modell. Bei einer
Gyro-Spalte wird im Stillstand (`speed < gyro_standstill_mps`) ein Bias
geschätzt und während der Fahrt abgezogen.

Die Launch-Defaults für Fahrzeug- und Kamera-Parameter sind:

- Radstand `real_wheelbase_m = 1.55 m`.
- Radlenkwinkel =
  `(steering_deg - real_steering_zero_deg) / real_steering_to_road_ratio`,
  mit `real_steering_to_road_ratio = -3.5` und Begrenzung auf ±31°.
- RGB-Intrinsik für die Detektionsbilder: natives Bild 1920×1200, ISP-
  Downscale auf 1280×800 und vertikaler Center-Crop auf 1280×720. Die
  `realdata.launch.py`-Defaults sind `fx=757.52`, `fy=757.26`, `cx=626.53`
  und `cy=359.20`.
- Kamera-Extrinsik relativ zu `base_link`: `camera_height = 0.9 m`,
  `camera_pitch_deg = 5.0` nach unten; `camera_offset_x/y`,
  `camera_yaw_deg` und `camera_roll_deg` sind mit 0 konfiguriert.
- Linsenverzerrung: `camera_distortion` (Defaults aus `calibration.json`,
  Socket 0). Die Detektionspunkte werden vor der Projektion entzerrt
  (`camera_undistort: true`) — nur auf `false` setzen, wenn die aufgenommenen
  Frames bereits entzerrt waren.
- `depth_is_range: false` behandelt die Messung als optische Z-Tiefe;
  `true` wandelt eine Strahldistanz vor der Projektion in Z-Tiefe um.
- `real_speed_scale` (Default 1.0) skaliert `speed_mps` vor der Odometrie-
  Integration.

Der Real-Launch publiziert keine Ground Truth. Die Confidence- und
Tiefengrenzen sowie die Wiedergaberate können über Launch-Argumente gesetzt
werden. Detektions-, Tiefen- und CAN-Werte müssen aus derselben Aufnahme
stammen.

#### Parameter-Sweeps

`tools/sweep/run_sweep.py` variiert Parameter des Realdaten-Replays und
wertet jeden Graph-Dump ohne Ground Truth aus. `tools/sweep/run_sim_sweep.py`
führt den SLAM-Lauf dagegen mit synthetischen verrauschten Daten aus und
vergleicht Posen und Landmarken mit der Ground Truth. Beide Werkzeuge und
ihre Metriken sind in [tools/sweep/README.md](tools/sweep/README.md)
beschrieben.

## Weiterführende Dokumentation

- [Architektur und Datenfluss](ARCHITEKTUR.md)
- [Realdaten-Sweep, Simulations-Sweep und Graph-Dump-Analyse](tools/sweep/README.md)
- [Erzeugung und Format synthetischer Testdaten](tools/testdata_generator/README.md)
