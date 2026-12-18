# Hive

Hive is a simulated drone swarm that defends a field camp against hostile drones. Defender drones patrol an arc around the camp. Each one detects and tracks hostile drones with its camera, and a base station decides which defender intercepts which target. The project compares a simple baseline (blob detector and pure pursuit) with a learned pipeline (YOLO detection, ByteTrack tracking and MPC interception), with one hostile drone or with waves of several. The swarm can also map an area in 3D with the DAEP exploration planner. Everything runs in simulation with ROS 2 Jazzy, Gazebo and PX4, inside one Docker container.

## Contents

- [Demo](#demo)
- [Requirements](#requirements)
- [How to run](#how-to-run)
  - [3D mapping](#3d-mapping)
- [More documentation](#more-documentation)
- [Third-party software](#third-party-software)
- [Credits](#credits)

## Demo

In the combined scenario, a scout drone flies out and maps the area in 3D while four defenders guard it, and then a hostile drone approaches. The video shows this in the operator UI.

![Combined scenario in the operator UI: a scout drone maps the area while four defenders protect it](docs/media/combined-scenario.gif)

The second video is from the attacking defender's own camera as it intercepts the hostile drone with YOLO detection and tracking.

![Intercept seen through the defender's camera, with YOLO and the tracker](docs/media/pov-intercept.gif)

## Requirements

- Docker (rootless Docker is already set up on the Stellar machines)
- Python 3 on the host (only the standard library is used)
- Linux or macOS. A GPU is optional but makes YOLO and the cameras faster.

```bash
git clone https://github.com/maxeidet/Hive.git
cd Hive
```

## How to run

1. **Start the dev GUI.** It runs everything from one browser page:
   ```bash
   python3 docker/dev_gui.py
   ```
   On Stellar, run it inside tmux so it survives a closed terminal:
   ```bash
   tmux new -s devgui 'python3 docker/dev_gui.py'
   ```
   If another user already holds port 8095, add `--port 8096`. The first start downloads the YOLO weights in the background.

2. **Open the page.** Open the printed URL, `http://127.0.0.1:8095/?token=...`, on the same computer. The token is part of the URL and is needed.

3. **Start the simulation container.** In the **Container** card:
   - choose the **world**, for example `hive_base` (the field camp in a forest)
   - choose the **GUI**: `native` (this screen), `VNC` (in the browser) or `none`
   - tick **GPU** if the computer has one and nobody else is using it
   - press **Start**

   The first start builds the Docker image and takes a while. Gazebo starts headless and with no drones, and each scenario spawns the drones it needs. Wait until the **container** and **Gazebo** lights are green.

4. **Choose and run a scenario.** Choose the **setup** in any of these cards: `baseline` or `yolo-bytetrack-mpc`.
   - **Single scenario:** one hostile drone. Choose its path, altitude and the number of runs, then press **Run**.
   - **Scaled: half circle:** six defenders against a wave of hostile drones. Choose the number of hostiles and the stagger between them.
   - **Quick start:** the full comparison of 36 runs (4 paths × 3 altitudes × 3 seeds), about 3 hours in Gazebo.
   - **Schedule:** your own list of steps, run one after the other.

   Tick **--sim** for a dry run in the fast simulator first. It takes minutes and needs no Gazebo.

5. **Watch the run.**
   - **Operator UI** (under Views) opens `http://localhost:8090` with the map, the drones and the targets.
   - **RViz N** shows drone N's camera with the detection boxes.
   - Each job has a tab with its live log. **Ctrl-C** or **Stop** lands the drones and ends the job.

6. **Read the results.** They are saved under `data/`:
   - `data/path_compare/<date-time>_<setup>/` for single scenarios and quick starts
   - `data/scaled_compare/<date-time>_<setup>_<N>hostiles/` for scaled runs

7. **Stop.** Press **Stop** in the Container card, then Ctrl-C on `dev_gui.py`. Ctrl-C on `dev_gui.py` stops every job, the container included.

### 3D mapping

1. **Start the container for mapping.** In the **Container** card, tick **Start drone 0**, choose a drone model with a depth camera, and press **Start**.
2. **Build DAEP.** Press **Build DAEP** in the **Backend** card and wait until the job is done. It compiles the 3D exploration planner and takes about a minute.
3. **Start mapping.** Press **Run mapping** in the Backend card. It opens the operator UI and RViz with the 3D map and drone 0's camera.
4. **Send an area.** In the operator UI's **Map area** tab, draw the area to map and press **Send**. The drone takes off and starts mapping.

## More documentation

- `docker/README.md`: the container, the dev GUI, worlds and drone models
- `docker/README-stellar.md`: running on the Stellar lab machines at LiU, and cleaning up afterwards
- `ros2_ws/src/swarm_backend/README.md`: the backend's modules
- `ros2_ws/src/swarm_backend/scenarios/README.md`: scenarios and result files
- `training/README.md`: training the YOLO detector

## Third-party software

Hive runs on ROS 2, Gazebo and PX4. The [training code](training/train_yolo.py) uses [Ultralytics YOLO](https://www.ultralytics.com/license). The [detector](ros2_ws/src/swarm_backend/swarm_backend/detect/yolo_onnx.py) runs exported models with ONNX Runtime. Hive uses ByteTrack for tracking.


## Credits

We thank **Emil Wiman** and **Tommy Persson** at [Linköping University](https://liu.se/en) for sharing their [DAEP implementation](ros2_ws/src/daep/) with us and giving us permission to adapt it for Hive. Their work made it possible for our PX4 scout drone to explore and map an area in 3D.

For the original [DAEPlanner](https://github.com/LudvigWiden/daeplanner) by Ludvig Widén and Emil Wiman, see the ICRA 2024 paper:

> Emil Wiman, Ludvig Widén, Mattias Tiger, and Fredrik Heintz. “[Autonomous 3D Exploration in Large-Scale Environments with Dynamic Obstacles](https://doi.org/10.1109/ICRA57147.2024.10610996).” *2024 IEEE International Conference on Robotics and Automation (ICRA)*, pp. 2389–2395.
