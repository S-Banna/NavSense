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
| RTAB-Map (ROS 2, WSL2) on recorded RGB-D sessions | Runs and finds loop closures; still some inconsistencies in depth and motion tracking. Currently does not ingest odometry or IMU data |
| Language retrieval stage (OpenCLIP text-to-frame search) | Runs offline on recorded frames. Checked qualitatively on a few queries. Not connected to the robot or to Nav2 |
| Manual driving from the laptop, with a 600 ms stop watchdog | Working |
| Camera calibration | Two separate phones with real IMUs are calibrated, see NavSenseLogger/calibration |
| Camera-IMU and wheel calibration | Not finished; the wheel scale is from arithmetic |
| Nav2 navigation, live SLAM, wheel-odometry fusion, IMU use | **Not built** |
| Trajectory evaluation against ground truth or between methods (`eval` stage) | **Not done** |

ORB-SLAM3 and RTAB-Map run in RGB-D mode only, so the IMU and wheel encoders are not used in the mapping results. We have not isolated why tracking fails. Texture-poor rooms are one suspect; inconsistent monocular depth scale and incomplete calibration are others.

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

Buttons: generate manifest, install calibration, DA3 depth (with dry run), ORB-SLAM3, RTAB-Map, OpenCLIP retrieval, and Doctor. Not wired in: live ingest and Nav2.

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