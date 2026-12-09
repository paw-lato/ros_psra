## --- Haiku ---

Harpun leci ostro

Niewiadów na minusie

Dron na złomowisku

## --- Command hell ---

cd ~/ros2_ws
rm -rf build/ install/ log/

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install --merge-install

source install/setup.bash

ros2 launch roboracer_sim simulation.launch.py

#### ros2 run roboracer_sim roboracer_pid
#### ros2 run roboracer_sim control_stanley
#### ros2 run roboracer_sim pure_pursuit

## --- Bandycka jazda w pigułce: ---

### 0. Bez Gazebo GUI i bez RViz, max RTF — szybka ewaluacja
ros2 launch roboracer_sim experiment.launch.py controller:=pid gui:=false rviz:=false rtf:=10

### 1. Normalnie, po Bożemu — PID, RViz, czas rzeczywisty
ros2 launch roboracer_sim experiment.launch.py controller:=pid

### 2. Szybko — ~3× RTF, nadal z RViz
ros2 launch roboracer_sim experiment.launch.py controller:=pid rtf:=3.0

### 3. Max szybkość — RTF bez limitu, bez RViz (lżejsze)
ros2 launch roboracer_sim experiment.launch.py controller:=stanley rtf:=0 rviz:=false

### 4. Wolniej / spokojniej — RTF 0.5 (pół tempa), z RViz
ros2 launch roboracer_sim experiment.launch.py controller:=pid rtf:=0.5

### 5. Stanley + otwarte podwozie + bez RViz, RTF 2×
ros2 launch roboracer_sim experiment.launch.py controller:=stanley body:=open rviz:=false rtf:=2.0

### 6. Pure Pursuit na torze łatwym (domyślnie easy:=true)
ros2 launch roboracer_sim experiment.launch.py controller:=pure_pursuit

### 7. Pure Pursuit na torze trudnym
ros2 launch roboracer_sim experiment.launch.py controller:=pure_pursuit easy:=false

### 8. Kamera zamiast CSV (line_perception)
ros2 launch roboracer_sim experiment.launch.py controller:=pid path_source:=camera
ros2 launch roboracer_sim experiment.launch.py controller:=pure_pursuit path_source:=camera
ros2 launch roboracer_sim experiment.launch.py controller:=stanley path_source:=camera

Debug obrazu: `/perception/debug_image`  
Ścieżka lokalna: `/perception/local_path`  
Uchyb (PID): `/perception/line_error`


## --- Źródło ścieżki (`path_source`) ---

- `path_source:=gt` (domyślne) → `/track/get_path` (CSV toru)
- `path_source:=camera` → startuje `line_perception`; PID dostaje `use_camera:=true` (`/perception/line_error`), Stanley/PP biorą `/perception/local_path`


## --- Wybór toru ---

Eksperyment (`easy`):
- `easy:=true` → `linefollower_track_easy` (domyślne w experiment)
- `easy:=false` → `linefollower_track`

Symulacja bezpośrednio (`track`):
```
ros2 launch roboracer_sim simulation.launch.py track:=linefollower_track
```

Tory:
- `linefollower_track_easy`
- `linefollower_track` (domyślny w simulation)


## --- Serie eksperymentów ---

Konfigurujemy serie eksperymentów poprzez zmianę parametrów w `config/experiments.yaml`

Uruchomienie:


- Uruchom wszystkie eksperymenty z config/experiments.yaml

ros2 run roboracer_sim run_experiments

- Filtruj po regulatorze lub nazwie:

ros2 run roboracer_sim run_experiments --controller stanley,pid
ros2 run roboracer_sim run_experiments --only "stanley_*,pp_cam_safe"

- Szybki sweep parametrów (--set i --grid)

ros2 run roboracer_sim run_experiments --only stanley_cam_smooth \
  --set ks=0.3 --grid k=1.1,1.3,1.5 --grid speed_max=1.4,1.8 --name stanley_sweep

- Wyniki trafiają do `experiment_results/<name lub timestamp>/`:
- `results.csv` — metryki przejazdów (`lap_time_s`, `cte_rmse_m`, `v_avg_mps`, status ukończenia / `fail_reason`)
- `<run_name>/params.yaml` — użyte parametry ROS 2 regulatora
- `<run_name>/trajectory.csv` — próbkowana trajektoria (`t`, `x`, `y`, `speed`, `cte`)


## --- Dashboard wyników ---

- `notebooks/experiment_dashboard.ipynb` — notebook z dashboardem
- `notebooks/dashboard_utils.py` — logika dashboardu


## --- HIL z Jetsonem (PC = Gazebo, Jetson = percepcja + regulator) ---

PC i Jetson muszą być w tej samej sieci (najlepiej kabel Ethernet dla płynnego obrazu z kamery) i mieć ten sam `ROS_DOMAIN_ID` (np. `6`).

### 1. Jednorazowe przygotowanie pakietu na Jetsonie

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-cv-bridge python3-opencv \
  ros-jazzy-geometry-msgs ros-jazzy-nav-msgs \
  ros-jazzy-sensor-msgs ros-jazzy-visualization-msgs

cd ~/PSRiA/AdamekLatoGlodKur/src
git clone https://github.com/paw-lato/ros_psra.git roboracer_sim

cd ~/PSRiA/AdamekLatoGlodKur
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select roboracer_sim
```

### 2. Seria eksperymentów HIL (PC = Gazebo + ewaluacja, Jetson = percepcja + regulator)

**A. Automatycznie przez SSH (`--jetson`) — jedna komenda na PC:**

```bash
export ROS_DOMAIN_ID=6
source ~/ros2_ws/install/setup.bash

# Jeden test z podglądem Gazebo i RViz (domyślny workspace na Jetsonie: ~/PSRiA/AdamekLatoGlodKur, rtf=1.0):
ros2 run roboracer_sim run_experiments \
  --jetson lsriw@<IP_JETSONA> \
  --only stanley_cam_smooth \
  --gui --rviz --name hil_test

# Cała seria z experiments.yaml (bez GUI):
ros2 run roboracer_sim run_experiments --jetson lsriw@<IP_JETSONA> --name hil_all
```

**B. Ręcznie (bez SSH — dwa terminale, ten sam `experiment.launch.py`):**

```bash
# PC:
ros2 run roboracer_sim run_experiments --hil --only stanley_cam_smooth --gui --rviz

# Jetson:
cd ~/PSRiA/AdamekLatoGlodKur && export ROS_DOMAIN_ID=6
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch roboracer_sim experiment.launch.py role:=jetson experiment:=stanley_cam_smooth
```

**C. Pojedynczy przejazd HIL bezpośrednio przez `experiment.launch.py`:**

```bash
# PC:
ros2 launch roboracer_sim experiment.launch.py role:=sim controller:=stanley path_source:=camera rtf:=1.0

# Jetson:
ros2 launch roboracer_sim experiment.launch.py role:=jetson controller:=stanley path_source:=camera
```


