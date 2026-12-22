# UWB and Visual-Inertial Sensor Fusion for Indoor 3D Localization

A ROS and Gazebo simulation that estimates a robot's 3D position indoors by fusing **ultra-wideband (UWB) ranging** with **visual-inertial odometry (VIO)** in an **Extended Kalman Filter (EKF)**.

UWB gives an absolute position but is noisy, especially in height. VIO is smooth but drifts over time on real hardware. Fusing them aims to keep the strengths of both.

![Simulated house with UWB anchors](docs/images/uwb_anchors.png)

> Undergraduate thesis project by **Fikri Fauzi**, Electrical Engineering, Universitas Pendidikan Indonesia, 2024.

## Results

RMSE on the recorded run of 9 January 2024, in metres. Lower is better.

| Estimate | X | Y | Z | 3D |
|---|:---:|:---:|:---:|:---:|
| UWB, unsmoothed with added noise | 0.21 | 0.12 | 0.77 | 0.80 |
| **EKF: that UWB signal + VIO** | **0.18** | **0.10** | **0.03** | **0.21** |
| UWB, smoothed | 0.20 | 0.11 | 0.76 | 0.80 |
| EKF: smoothed UWB + VIO | 0.17 | 0.09 | 0.65 | 0.68 |

- **Best configuration:** 3D error fell from 0.80 m to 0.21 m, a 74% reduction.
- **Where the gain comes from:** almost all of it is height. Horizontal error improved by only about 15%.
- **Update delay:** 71 ms on average from UWB range to fused position (10 samples), or about 14 Hz.

![Position before and after fusion](docs/images/path_before_after.png)

![RMSE by axis](docs/images/rmse.png)

An earlier run (8 January) shows a smaller gain, from 0.76 m to 0.60 m. Both recordings are in [`results/`](results). To reproduce the table and plots:

```bash
pip install numpy matplotlib
python3 results/evaluate_localization.py
```

> [!NOTE]
> These figures differ from the RMSE values printed in the thesis. They were recalculated from the original recordings, with every estimate compared to ground truth at the same timestamp.

## How it works

```mermaid
flowchart LR
    subgraph G["Gazebo"]
        A["4 UWB anchors"] --> T["UWB tag on robot"]
        C["RealSense T265 model"]
    end
    T -- "/gtec/toa/ranging" --> M["Multilateration, least squares"]
    C -- "/camera/odom/sample" --> N["VIO node, adds noise"]
    M -- "/odom_multi_nlos" --> E["EKF, robot_localization"]
    N -- "/realsense_noisy" --> E
    E --> O["/odometry/filtered_NLOS"]
```

1. **Ranging.** A simulated UWB tag measures its distance to four anchors at known positions.
2. **Multilateration.** The distances are turned into a 3D position by linear least squares.
3. **VIO.** A simulated tracking camera provides odometry, with uniform noise of ±2.5 cm added.
4. **Fusion.** `robot_localization` fuses the UWB position with the VIO position and velocity.

| Robot and sensors | Planned path |
|:---:|:---:|
| <img src="docs/images/sensor_placement.png" width="380" alt="TurtleBot3 Waffle Pi with a T265 camera and a UWB tag"> | <img src="docs/images/trajectory_plan.png" width="440" alt="Planned robot path through the room"> |

| Anchor | x (m) | y (m) | z (m) |
|:---:|:---:|:---:|:---:|
| 0 | 5 | 0 | 5 |
| 1 | -5 | 0 | 4 |
| 2 | 0 | 5 | 3 |
| 3 | 0 | -5 | 2 |

Four anchors are the minimum for a 3D position with this method. The house world also contains a fifth anchor, which the node ignores.

## Repository layout

| Path | Contents |
|---|---|
| [`uwb/`](uwb) | **Project code:** multilateration, VIO noise node, EKF configuration and launch file |
| [`results/`](results) | **Recorded runs** and evaluation script |
| `gazebosensorplugins/`, `rosmsgs/` | UWB sensor plugin and messages |
| `realsense_ros_gazebo/` | RealSense T265 simulation |
| `turtlebot3*/` | Robot model, simulation worlds and teleoperation |
| `Multilateration/`, `rosbag_to_csv/` | Third-party utilities |

## Run it

Tested during the thesis on Ubuntu 20.04 (WSL) with ROS Noetic and Gazebo 11. Clone the repository as the `src` folder of a catkin workspace:

```bash
mkdir -p ~/uwbvio_ws && cd ~/uwbvio_ws
git clone https://github.com/pikkuri14/UWB-VIO-FUSE.git src
sudo apt install ros-noetic-robot-localization
pip3 install numpy scipy Localization
catkin_make && source devel/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
```

Run each command in its own terminal:

```bash
roslaunch turtlebot3_gazebo turtlebot3_house.launch
roslaunch uwb ekf.launch
roslaunch turtlebot3_teleop turtlebot3_teleop_key.launch
```

> [!NOTE]
> The recordings in `results/` were made with an earlier version of the multilateration node. The current version fixes two crashes and replaces hand-tuned position offsets with the correct four-anchor equations. In a Gazebo check at six fixed positions, its 3D error was 0.76 m for smoothed UWB, close to the 0.75 to 0.80 m in the recordings. Fusion was not recorded again.

## Limitations

- **Simulation only.** The method has not been tested on real UWB or camera hardware.
- **VIO is close to ideal.** It is Gazebo odometry with small noise and no drift, so on its own it is more accurate (0.03 m) than the fused output. Real VIO would drift, which is the case fusion is meant for.
- **Non-line-of-sight is approximated.** The signal labelled NLOS uses the same ranges without smoothing and with ±10 cm of extra noise. It does not model signals passing through walls.
- **Movement in steps.** In the recorded runs the robot jumps between test points instead of driving continuously.

## Credits

- UWB plugin and messages: [Valentín Barral](https://github.com/valentinbarral), from *NLOS Identification and Mitigation Using Low-Cost UWB Devices*, Sensors 2019, [doi:10.3390/s19163464](https://doi.org/10.3390/s19163464)
- Robot packages: [ROBOTIS TurtleBot3](https://github.com/ROBOTIS-GIT/turtlebot3)
- Filter: [robot_localization](https://github.com/cra-ros-pkg/robot_localization)
- Utilities: [AlexisTM/Multilateration](https://github.com/AlexisTM/Multilateration), [AtsushiSakai/rosbag_to_csv](https://github.com/AtsushiSakai/rosbag_to_csv)

Third-party packages keep their own licences.
