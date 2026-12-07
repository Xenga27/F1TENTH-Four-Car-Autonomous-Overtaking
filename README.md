# F1TENTH Four-Car Autonomous Overtaking

## 1. Project Overview

This project implements a four-car autonomous racing and overtaking system using **ROS 2 Humble**, **Ubuntu 22.04**, and the **F1TENTH Gym** simulator.

The simulation contains four autonomous vehicles:

- **EGO**: the main vehicle. It starts behind the opponents and performs overtaking.
- **OPP, OPP2, OPP3**: three opponent vehicles arranged in a single-file line.

The vehicles start with approximately **5 m between consecutive cars**. All four vehicles use LiDAR-based Follow-the-Gap control. The EGO controller additionally tracks opponent odometry and uses overtaking logic.

## 2. Simulation Environment

| Component | Configuration |
|---|---|
| Operating system | Ubuntu 22.04 |
| Middleware | ROS 2 Humble |
| Simulator | F1TENTH Gym |
| Number of vehicles | 4 |
| Track map | SaoPaulo_obstacles |
| LiDAR field of view | 4.7 radians |
| LiDAR beams | 1080 |
| EGO maximum target speed | 15.56 m/s |
| Opponent initial maximum target speed | 4.0 m/s |
| Lap target | 10 laps per vehicle |

The four-car simulation uses the modified bridge `gym_bridge_4cars.py`.

## 3. Map and Simulation Results

### 3.1 SaoPaulo Obstacle Map

![SaoPaulo obstacle map](docs/images/map.png)

### 3.2 Four-Car Simulation

The three opponents are arranged in a single-file formation, with EGO starting behind them.

![Four cars on the track](docs/images/four_cars.png)

### 3.3 Lap Counter and Race Monitor

The race monitor displays lap progress and timing information for the vehicles.

![Lap counter and race monitor](docs/images/lap_counter.png)

## 4. Project Objectives and Completion

| No. | Objective | Implementation / completion criterion |
|---:|---|---|
| 1 | Obstacle map setup | SaoPaulo obstacle map is configured and loaded by the simulator and map server. |
| 2 | Four-car simulation | The Gym bridge supports EGO, OPP, OPP2, and OPP3. |
| 3 | LiDAR-based autonomous driving | All four vehicles use Follow-the-Gap obstacle avoidance. |
| 4 | EGO opponent tracking | EGO subscribes to the odometry of all three opponents. |
| 5 | Autonomous overtaking | EGO uses opponent information and available LiDAR gaps to overtake. |
| 6 | Opponent speed behavior | Opponents start with a lower target speed and restore their higher target speed after EGO passes. |
| 7 | Lap counting | Each vehicle independently counts laps using odometry and a virtual start/finish gate. |
| 8 | Race monitoring | The race monitor displays lap progress, lap times, total elapsed time, best lap, and race status. |
| 9 | Ten-lap objective | Each vehicle is configured with a 10-lap target. A complete run should be checked to confirm all vehicles finish 10 consecutive laps without collision. |

**Validation note:** The 10-lap, collision-free requirement is a simulation-run criterion. Confirm it from a complete run before reporting it as a verified result.

## 5. Control Methodology: Follow-the-Gap

All four vehicles use LiDAR-based Follow-the-Gap for reactive obstacle avoidance.

1. **LiDAR processing:** The controller receives LaserScan data and processes the forward field of view.
2. **Disparity Extender:** Large differences between adjacent LiDAR measurements are detected, and obstacle regions are extended to account for vehicle width and clearance.
3. **Safety distance:** Safety margins, stopping-distance limits, and emergency-distance checks are applied.
4. **Largest gap detection:** The controller identifies an available gap and selects a target direction.
5. **Steering control:** The selected gap determines the steering direction. Steering gain and filtering smooth the steering command.
6. **Adaptive speed control:** Target speed is adjusted according to driving conditions, steering demand, and obstacle proximity.

A watchdog mechanism stops a vehicle if its LiDAR data is unavailable for longer than the configured timeout.

## 6. Four-Car Overtaking Strategy

### 6.1 Initial Formation

The initial formation is a single-file line:

- OPP3
- OPP2
- OPP
- EGO

The initial spacing between consecutive vehicles is approximately 5 m. EGO starts at the rear.

### 6.2 EGO Controller

Implementation: `src/controllers/controllers/ego_overtake_node.py`

In addition to Follow-the-Gap, the EGO controller:

- Subscribes to the odometry of OPP, OPP2, and OPP3.
- Tracks opponent positions.
- Uses opponent information to support overtaking decisions.
- Selects available LiDAR gaps while maintaining obstacle avoidance.
- Applies steering and speed safety constraints.

The EGO maximum target speed is 15.56 m/s. Actual speed can be lower depending on safety and driving conditions.
The average velocity when EGO run the map is 6.06 m/s.

### 6.3 Opponent Controllers

Implementation: `src/controllers/controllers/opponent_controller.py`

All three opponents use the same controller with separate LiDAR, odometry, and drive topics.

Their speed behavior is:

1. Start with a maximum target speed of 4.0 m/s.
2. Monitor EGO's relative position.
3. Detect when EGO has passed the opponent.
4. Restore the opponent's maximum target speed to 15.56 m/s.

The passing condition uses relative longitudinal position, lateral distance, total distance, and heading difference.
The average velocity when OPP 1 run the map is 5.49 m/s.
The average velocity when OPP 2 run the map is 5.53 m/s.
The average velocity when OPP 3 run the map is 5.56 m/s.

## 7. Lap Counting and Race Monitoring

Each vehicle independently counts laps using odometry and a virtual start/finish gate. The lap counter checks:

- Distance from the starting position.
- Vehicle heading relative to the initial heading.
- Minimum traveled distance before another lap can be counted.

Each controller publishes lap information as JSON data.

The race monitor is implemented in `src/controllers/controllers/race_monitor.py`. It subscribes to the four lap information topics and displays:

- Lap times for all four vehicles.
- Total elapsed time.
- Best lap time.
- Current race status.
- Completed laps out of 10.

## 8. ROS 2 Communication Architecture

| Vehicle | LiDAR input | Odometry input | Drive output | Lap information |
|---|---|---|---|---|
| EGO | `/scan` | `/ego_racecar/odom` | `/drive` | `/ego_lap_info` |
| OPP | `/opp_scan` | `/opp_racecar/odom` | `/opp_drive` | `/opp_lap_info` |
| OPP2 | `/opp2_scan` | `/opp2_racecar/odom` | `/opp2_drive` | `/opp2_lap_info` |
| OPP3 | `/opp3_scan` | `/opp3_racecar/odom` | `/opp3_drive` | `/opp3_lap_info` |

The EGO controller also subscribes to all three opponent odometry topics. The race monitor subscribes to all four lap information topics.

## 9. Project Code Structure

```text
F1Tenth-Vehicle-Sensor-Project/
├── README.md
├── docs/
│   └── images/
│       ├── map.png
│       ├── four_cars.png
│       └── lap_counter.png
└── src/
    ├── controllers/
    │   ├── controllers/
    │   │   ├── ego_overtake_node.py
    │   │   ├── opponent_controller.py
    │   │   ├── race_monitor.py
    │   │   ├── gap_node.py
    │   │   └── lap_timer_display.py
    │   ├── launch/
    │   │   └── four_cars.launch.py
    │   ├── package.xml
    │   └── setup.py
    └── f1tenth_gym_ros/
        ├── config/
        │   └── sim.yaml
        ├── launch/
        │   ├── gym_bridge_launch.py
        │   ├── gym_bridge.rviz
        │   ├── ego_racecar.xacro
        │   ├── opp_racecar.xacro
        │   ├── opp2_racecar.xacro
        │   └── opp3_racecar.xacro
        ├── maps/
        │   ├── SaoPaulo_obstacles.png
        │   └── SaoPaulo_obstacles.yaml
        ├── package.xml
        └── f1tenth_gym_ros/
            ├── gym_bridge.py
            └── gym_bridge_4cars.py
```

### Main Files

| File | Purpose |
|---|---|
| `ego_overtake_node.py` | EGO Follow-the-Gap and overtaking controller |
| `opponent_controller.py` | Follow-the-Gap controller for the three opponents |
| `race_monitor.py` | Displays lap times and race progress |
| `four_cars.launch.py` | Launches all four vehicle controllers |
| `gym_bridge_4cars.py` | Connects the four-car Gym simulation to ROS 2 |
| `gym_bridge_launch.py` | Launches the simulator, bridge, map server, and vehicle models |
| `sim.yaml` | Simulator configuration, including map path and vehicle count |

## 10. Installation

### 10.1 Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- Git
- `colcon`
- `rosdep`
- F1TENTH Gym and its Python dependencies

Install the ROS build and dependency tools if they are not already installed:

```bash
sudo apt update
sudo apt install -y git python3-pip python3-colcon-common-extensions python3-rosdep
```

If `rosdep` has not been initialized on this computer, initialize it once:

```bash
sudo rosdep init
rosdep update
```

If `sudo rosdep init` reports that it has already been initialized, continue with `rosdep update`.

### 10.2 Install F1TENTH Gym

Install the F1TENTH Gym environment from its official repository:

```bash
cd ~
git clone https://github.com/f1tenth/f1tenth_gym.git
python3 -m pip install --user -e ~/f1tenth_gym
```

The Gym environment is a separate dependency and is not included in this project repository.

### 10.3 Clone This Project

```bash
cd ~
git clone https://github.com/Xenga27/F1Tenth-Vehicle-Sensor-Project.git
cd ~/F1Tenth-Vehicle-Sensor-Project
```

### 10.4 Configure the Map Path

The simulator configuration uses an absolute map path. Update it to match the location where this repository was cloned.

Open the configuration:

```bash
nano ~/F1Tenth-Vehicle-Sensor-Project/src/f1tenth_gym_ros/config/sim.yaml
```

Under `bridge` → `ros__parameters`, set these values:

```yaml
map_path: '/home/YOUR_USERNAME/F1Tenth-Vehicle-Sensor-Project/src/f1tenth_gym_ros/maps/SaoPaulo_obstacles'
map_img_ext: '.png'
num_agent: 4
```

Replace `YOUR_USERNAME` with the Linux username on your computer. Keep the map path without the `.png` or `.yaml` extension. Save the file before building.

### 10.5 Install ROS Package Dependencies

```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Vehicle-Sensor-Project

rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
```

### 10.6 Build the Workspace

```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Vehicle-Sensor-Project

colcon build --symlink-install
source install/setup.bash
```

If the build completes successfully, continue to the launch instructions.

## 11. Running the Simulation

Use **three separate terminals**. Run the commands in the order shown below. In every terminal, source ROS 2 and the workspace and use the same `ROS_DOMAIN_ID`.

### Terminal 1 — Simulator, Bridge, Map, and RViz

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
cd ~/F1Tenth-Vehicle-Sensor-Project
source install/setup.bash

ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

This launches the four-car Gym bridge, RViz, map server, lifecycle manager, and robot state publishers.

### Terminal 2 — Four Vehicle Controllers

Wait until the simulator and bridge are running. Then open Terminal 2:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
cd ~/F1Tenth-Vehicle-Sensor-Project
source install/setup.bash

ros2 launch controllers four_cars.launch.py
```

This launches the EGO overtaking controller and the three opponent controllers.

### Terminal 3 — Race Monitor

Open Terminal 3:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
cd ~/F1Tenth-Vehicle-Sensor-Project
source install/setup.bash

ros2 run controllers race_monitor
```

The race monitor displays lap progress and timing information for all four vehicles.

## 12. Result
Video: https://youtu.be/F1U-YeaDrMY?si=Z9CsWTR80IwQjlAv

Video showing car evaded obstacle and avg velocity: https://youtu.be/fuI7zCPJ07Q?si=ayoouNpIg4bcA-WG

Rosbag: https://drive.google.com/drive/folders/1oSOrKgFceAqkB7wzLIaH4DMd83WUqESX?usp=sharing

## 13. Expected Results

After all three terminals are running:

1. The SaoPaulo obstacle map is displayed in RViz.
2. Four vehicles appear in the simulation.
3. EGO starts behind the three opponents.
4. All vehicles navigate using LiDAR-based Follow-the-Gap.
5. EGO detects and overtakes the opponents when a safe gap is available.
6. Each opponent changes its target speed after EGO passes it.
7. The race monitor displays lap progress and timing.
8. Each vehicle is configured to stop after completing 10 laps.

The final project objective is for all four vehicles to complete 10 consecutive laps without collision. Confirm this criterion in a complete simulation run.

## 14. Troubleshooting

### Map does not load

- Check that `map_path` in `src/f1tenth_gym_ros/config/sim.yaml` points to the map file in your cloned repository.
- Check that both `SaoPaulo_obstacles.png` and `SaoPaulo_obstacles.yaml` exist in `src/f1tenth_gym_ros/maps/`.
- Rebuild the workspace after changing the configuration file.

### ROS 2 cannot find a package or executable

Source both ROS 2 and the workspace in the terminal:

```bash
source /opt/ros/humble/setup.bash
cd ~/F1Tenth-Vehicle-Sensor-Project
source install/setup.bash
```

If package files have changed, rebuild:

```bash
colcon build --symlink-install
source install/setup.bash
```

### Python cannot import F1TENTH Gym

Check that the Gym repository was installed in the same Python environment used to run ROS 2:

```bash
python3 -m pip show f110-gym gym
```

If it is missing, install it again using the instructions in Section 10.2.

## 15. Conclusion

This project extends a reactive Follow-the-Gap controller into a multi-vehicle autonomous racing system. It combines LiDAR-based obstacle avoidance, opponent odometry tracking, overtaking logic, adaptive speed behavior, and independent lap monitoring in a four-car F1TENTH simulation.

## 16. Future Improvements

- Improve multi-vehicle coordination.
- Optimize overtaking trajectories.
- Improve speed planning in sharp corners.
- Evaluate different initial vehicle formations.
- Develop more robust collision avoidance and traffic prediction.
