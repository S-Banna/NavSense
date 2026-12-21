# NavSense

A final-year research project at the American University of Beirut (Computer Science). It is a team project.

The goal is a small ground robot that follows plain-English instructions such as "go to the laboratory". An Android phone on the robot supplies the camera and IMU, an Arduino drives the motors and reads the wheel encoders, and a laptop records the data and builds maps from it.

**This is a research prototype. Mapping runs offline on recorded sessions. Live navigation and language-driven control are not working yet.** See Status.

## Status

| Part | State |
|---|---|
| Phone app streaming 720p/30 fps H.264, IMU and wheel encoders to a laptop | Working (about 120-130 ms end to end on university Wi-Fi) |
| Session recorder and data contract (`SESSION_CONTRACT.md`, v1.0) | Working |
| NavSense Hub: local web app that runs each processing stage on a session | Working for the stages below; live ingest and Nav2 are not wired in |
| Offline monocular depth with Depth Anything 3 (DA3), metric variant | Working, about 5 FPS on an RTX 4050 laptop, so not yet used live |
| Offline RGB-D mapping with ORB-SLAM3 (RGB frames + DA3 depth) | Runs, but **tracking is unstable**: it relocalises, loses tracking, and maps can distort before that |
| RTAB-Map (ROS 2, WSL2) on recorded RGB-D sessions | Hub map runner replays RGB-D + encoder + IMU data, fuses wheel/gyro odometry with `robot_localization`, then gives filtered odometry to RTAB-Map; WSL integration requires the one-time package build below |
| Language retrieval stage (OpenCLIP text-to-frame search) | Runs offline on recorded frames. Checked qualitatively on a few queries. Not connected to the robot or to Nav2 |
| Manual driving from the laptop, with a 600 ms stop watchdog | Working |
| Camera calibration | Two separate phones with real IMUs are calibrated, see NavSenseLogger/calibration |
| Camera-IMU and wheel calibration | Not finished; the wheel scale is from arithmetic |
| Nav2 navigation and live SLAM | **Not built** |
| Trajectory evaluation against ground truth or between methods (`eval` stage) | **Not done** |

The RTAB-Map offline path replays on ROS simulated time, then uses a 2D EKF with wheel forward velocity and gyro yaw rate; this keeps timestamps aligned even if loading data from Windows storage is slower than real time. Wheel calibration is still provisional and must be measured before trusting the trajectory. ORB-SLAM3 continues to run in RGB-D mode without these inputs. We have not isolated why tracking fails; texture-poor rooms, inconsistent monocular depth scale, and incomplete calibration are possible causes.

## How it fits together

```
phone (camera, IMU) --> Wi-Fi/TCP --> laptop receiver --> session folder
            |                                                  |
 Arduino + L298N + 2 encoders          Hub stages:  manifest -> calibration -> DA3 depth
                                                      -> ORB-SLAM3 | RTAB-Map | OpenCLIP retrieval
```

A **session** is one recording folder. A **stage** is one processing step. The `manifest.json` in each session records what exists and which stages have run. The full rules are in `SESSION_CONTRACT.md`; the main ones are:

- Raw data is never edited. Stages only add files in their own folders and update their own manifest entry.
- Every timestamp is the phone's `elapsedRealtime` in integer nanoseconds.
- Stages communicate through files, so different stages can run on different machines. DA3 runs on a Windows GPU laptop, RTAB-Map under WSL2, and ORB-SLAM3 on a Linux machine.
- `doctor.py` reports which stages a machine can run, and the Hub greys out the rest.

## NavSense Hub

`NavSenseHub/navsense_hub.py` is a small local web app (127.0.0.1 only, default port 8770). It holds no pipeline logic. Each button runs one existing script as a subprocess, shows the output live, and re-reads `manifest.json`. One job runs at a time.

```bash
cp NavSenseHub/hub_config.example.json NavSenseHub/hub_config.json   # set Python paths and script locations
python NavSenseHub/navsense_hub.py                                   # opens http://127.0.0.1:8770
```

Buttons: generate manifest, install calibration, DA3 depth (with dry run), ORB-SLAM3, RTAB-Map (RGB-D + wheel/IMU EKF), OpenCLIP retrieval, and Doctor. Not wired in: live ingest and Nav2.

### Build the ROS 2 fusion package in WSL

Copy `NavSenseHub/navsense_fusion` into `~/navsense_ws/src/` in Ubuntu/WSL, then build it with the installed ROS 2 Jazzy environment:

```bash
sudo apt install ros-jazzy-robot-localization python3-opencv python3-numpy python3-yaml
mkdir -p ~/navsense_ws/src/navsense_fusion
cp -a /mnt/c/FYP/NavSense/NavSenseHub/navsense_fusion/. ~/navsense_ws/src/navsense_fusion/
cd ~/navsense_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src/navsense_fusion --ignore-src -r -y
colcon build --packages-select navsense_fusion --symlink-install
source install/setup.bash
ros2 pkg executables navsense_fusion
```

The final command should list `session_replay` and `wheel_odometry`. Run the Hub's Doctor once after building so it detects the package. Before clicking **Build map**, start the ROS 2 daemon manually in WSL if ROS graph commands are hanging:

```bash
ros2 daemon start
```

The runner uses `NavSenseLogger/calibration/wheel.json` by default, or a session's `calibration/wheel.json` when present. Its current values are provisional; calibrate pulse distance and effective track width before relying on the fused odometry.

## Repository

- `NavSenseLogger/`: Android app (Kotlin), recorder to run on the Android phone. Handles IMU, encoder, and camera data streaming, through receiver.py on Windows.
- `NavSenseHub/`: the Hub, `doctor.py`, and the stage runners.
- `SESSION_CONTRACT.md`, `manifest.schema.json`, `manifest.example.json`: the session and manifest format.
- `PROJECT_SUMMARY.md`: detailed working notes.

DA3, OpenCLIP and DINOv2 weights are downloaded separately under their own licenses. ORB-SLAM3 (GPLv3) and our RGB-D session executable are not included in this repository; build ORB-SLAM3 separately and point hub_config.json at it.

## Hardware

Robot car with an L298N driver and two DC motors (on/off, forward-only), an Arduino Uno/Nano-class board with single-channel wheel encoders, and an Android phone connected over USB-OTG. The motors need their own battery.

## Known limitations

- Several budget phones had a missing or fake gyroscope, so the receiver checks the IMU within seconds of connecting.
- Gaps of about a second in the image stream make ORB-SLAM3 reset its map.
- The car is forward-only and bang-bang, which Nav2 does not expect.
- Cancelling an ORB-SLAM3 job from the Hub may leave the C++ process running on Linux.
- Depth comes from a monocular network, not a depth sensor, and its scale can drift between frames.

## License

Apache-2.0.