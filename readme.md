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

### 2. Uruchomienie symulacji na PC (Docker)

```bash
export ROS_DOMAIN_ID=6
source ~/ros2_ws/install/setup.bash

# Terminal 1 – Gazebo + RViz + mostek (czas rzeczywisty rtf:=1.0)
ros2 launch roboracer_sim simulation.launch.py track:=linefollower_track_easy rtf:=1.0

# Terminal 2 (opcjonalnie) – ewaluacja przejazdu
ros2 run roboracer_sim evaluate_run --ros-args \
  -p use_sim_time:=true \
  -p controller_name:=pid_hil \
  -p track:=linefollower_track_easy
```

### 3. Uruchomienie percepcji i regulatora na Jetsonie

W **każdym** nowym terminalu na Jetsonie ustaw domenę i załaduj środowisko (nie dodawaj `install/setup.bash` do `~/.bashrc`, jeśli z Jetsona korzysta inny zespół):

```bash
cd ~/PSRiA/AdamekLatoGlodKur
export ROS_DOMAIN_ID=6
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Sprawdzenie połączenia z PC (powinny być widoczne m.in. `/camera/color/image_raw`, `/odom_gt`, `/cmd_vel`, `/clock`):
```bash
ros2 topic list
```

**Tryb z kamerą (`line_perception` + regulator):**
```bash
# Terminal 1 na Jetsonie – percepcja linii z kamery
ros2 run roboracer_sim line_perception --ros-args -p use_sim_time:=true

# Terminal 2 na Jetsonie – wybrany regulator (jeden z poniższych)
ros2 run roboracer_sim roboracer_pid --ros-args -p use_sim_time:=true -p use_camera:=true
ros2 run roboracer_sim pure_pursuit --ros-args -p use_sim_time:=true -p path_source:=camera
ros2 run roboracer_sim control_stanley --ros-args -p use_sim_time:=true -p path_source:=camera
```

**Tryb GT (CSV z `/track/get_path` + `/odom_gt`, bez `line_perception`):**
```bash
ros2 run roboracer_sim roboracer_pid --ros-args -p use_sim_time:=true -p use_camera:=false
ros2 run roboracer_sim pure_pursuit --ros-args -p use_sim_time:=true -p path_source:=gt
ros2 run roboracer_sim control_stanley --ros-args -p use_sim_time:=true -p path_source:=gt
```

