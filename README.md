# 🚁 UAV Swarm — AI-Powered Cooperative Drone Swarm for Autonomous Area Coverage & Object Detection

> **Final Year Project (FYP)**  
> Building a cooperative multi-UAV system that can autonomously cover an area, detect objects in real time, and execute safe waypoint missions using ROS 2 + ArduPilot SITL.

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble%2F-blue)](https://docs.ros.org/)
[![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-green)](https://ardupilot.org/)
[![YOLOv8](https://img.shields.io/badge/YOLOv8-Ultralytics-red)](https://github.com/ultralytics/ultralytics)
[![OpenCV](https://img.shields.io/badge/OpenCV-5.x-orange)](https://opencv.org/)

---

## 📌 Project Overview

This repository documents the complete development of an **AI-powered cooperative UAV swarm** capable of:

- Autonomous area coverage
- Real-time object detection (YOLOv8)
- Coordinated multi-drone missions
- Safe flight with battery & communication failsafes
- Full simulation pipeline (ArduPilot SITL + MAVROS + ROS 2)

The project is structured as a progressive weekly development log, starting from computer-vision fundamentals and evolving into a complete ROS 2 autonomous mission stack.

---

## 🏗️ Repository Structure

```text
UAV_SWARM/
├── src/
|   ├── mission_executer.py
|   ├── mavsdk_waypoint_follower.py
|   ├── path_plotter.py
|
│   ├── drone_mission/          # Full ROS 2 autonomous waypoint mission package
│   │   ├── drone_mission/
│   │   │   ├── telemetry_monitor.py
│   │   │   ├── flight_controller.py
│   │   │   └── mission_controller.py   # State machine + failsafes
│   │   ├── launch/
│   │   ├── config/
│   │   └── README.md
│   └── my_robot_controller/    # Early ROS 2 learning nodes
|
│   ├── coverage_planner/          # Boustrophedon Cell Decomposition Path Coverage Algorithm
│   │   ├── coverage_planner/
│   │   │   ├── bcd_coverage_node.py
│   │   │   ├── bcd_geometric_planner.py
│   │   │   └── coverage_planner_node.py 
│   │
│   └── dt_bcd/                 # Detection-Triggered BCD (side project, separate from the FYP)
│       ├── dt_bcd/
│       │   ├── bcd_core.py         # Cell decomposition + coverage path
│       │   ├── bcd_planner.py      # ROS 2 planner node
│       │   └── make_map.py         # Maps with box obstacles
│       ├── config/params.yaml
│       ├── extra/geotagger.py
│       └── README.md
│
├── coverage_map/               # Coverage area map, waypoints and flown path
│
├── uav week1/                  # Computer Vision & YOLO fundamentals
│   ├── Week1_opencv_numpy/
│   └── Week1_yolo/
│
├── uav week2/                  # Advanced detection & image processing
│   ├── Week_2_Yolo_Pascal/
│   ├── Sobel_Test/
│   ├── RGB material/
│   └── grayscale material/
│
├── uav week3/                  # Dataset engineering & motion detection
│   ├── Annotation_Conversion_YOLO/
│   ├── Annotation_Viulization/
│   ├── DataSet_Splitting/
│   ├── Motion_Detection_Frame_Difference/
│   └── YOLOv8 models (.pt)
|
├── uav week4/                  # YOLO model evaluation metrics & aerial dataset & ONNX format
│   ├── Python_Application(cli)/
│   ├── Pytorch_val/
│   ├── RESULTS/
│   ├── onnx_val/
│   └── train-12 (Final_training)/
│   ├── comprison.ipynb
│   ├── main.ipynb
│   ├── test.ipynb
│
│
└── log.txt

```
## 🚀 Progress Timeline

### Week 1 — Foundations
- **Ubuntu + ROS2** — Explore the Linux commands and ROS2 basics concepts ✅
- **OpenCV + NumPy** — Image manipulation, array operations, and basic computer vision pipeline ✅
- **YOLOv8 Chicken Detection** — First end-to-end object detection notebook using Ultralytics YOLOv8 ✅

### Week 2 — Detection & Image Processing + ROS2 Nodes & Parameters
- **ROS2** — Created the Publishers and Subscriber Nodes and explore parameters and learn about launch file ✅
- **YOLO on Pascal VOC** — Training and inference on Pascal VOC dataset ✅
- **Sobel Operator** — Edge detection experiments ✅
- **RGB & Grayscale Pipelines** — Color space handling and preprocessing ✅
- **Video Processing** — Working with video streams and frame extraction ✅

### Week 03 — Dataset Engineering & Motion + ArduPilot SITL & MavProxy + Gazebo
- **Simulation of UAV** — Simulates the drone in virtual environment ✅
- **Annotation Conversion** — Pascal / VisDrone → YOLO format conversion ✅
- **Annotation Visualization** — Drawing and verifying bounding boxes ✅
- **Dataset Splitting** — Train / Val / Test split utilities ✅
- **Motion Detection** — Frame-difference based motion detection ✅
- **YOLOv8 Models** — `yolov8n.pt` & `yolov8s.pt` integrated ✅

### Week 04 — ROS 2 Autonomous Flight & YOLO Evaluation Metrics
- **drone_mission package** — Full autonomous waypoint mission with MAVROS + ArduPilot SITL ✅
- **Mission State Machine** — INIT → ARM → TAKEOFF → NAVIGATE ↔ HOVER → RTL → LAND → COMPLETE ✅
- **Failsafes** — Battery %, connection timeout, FCU disconnect → automatic RTL ✅
- **Visualization** — Live RViz2 path + pose ✅
- **Recording** — ROS 2 bag recording script ✅

### Week 05 — Research Work & Literature Review of UAV Swarms and Computer Vision
- **Understanding Research Work** — Downloaded different research papers and reading them to understand the existing works done in these fields ✅

### Week 06 — Path Planning Algorithm implementation in single UAV & Model Deploy on Edge Computer
- **Path Planning** ── Implement Boustrophedon Cell Decomposition Path Coverage Algorithm and save the waypoints.✅
- **Path Following MAVSDK Script** ── MAVSDK script to arm, takeoff and follow those waypoints generated by BCD Algorithm.✅
- **Plotting the Difference** ── Plot the actual vs planned path. ✅
- **Identify 2 Weaknesses** ── Identify at least two weaknesses or edge cases in the current single-agent implementation and document them as considerations for future multi-agent swarm extension.✅

### Week 07 — Autonomous Area Coverage by multiple UAVs & Model Deployment on Jetson
- **Path Planning** ── Implement Boustrophedon Cell Decomposition Path Coverage Algorithm and save the waypoints.✅
- **Partitioning the coverage area** ── Partitioning the coverage area for into 3 regions for 3 UAVs.✅
- **Running the UAVs concurrently** ── MAVSDK script to arm, takeoff and follow those waypoints generated by BCD Algorithm by all UAVs in thier respected region.✅
- **Collision Avoidance** ── Implement basic collision avoidance when drones approach within 5m.✅

---

## 🛠️ Tech Stack

- **Simulation** → ArduPilot SITL, Gazebo
- **Middleware** → ROS 2 (Humble / Jazzy), MAVROS
- **Flight Control** → ArduCopter, GUIDED mode, RTL
- **Computer Vision** → OpenCV, NumPy, Ultralytics YOLOv8
- **Languages** → Python 3.10+
- **Tools** → RViz2, ros2 bag, Jupyter Notebooks

---

## 🛫 Running the Autonomous Mission

**1. Prerequisites**

Ubuntu 22.04

ROS 2 (Humble)

ArduPilot SITL

Mavsdk/PyMavlink

QGroundControl

MAVROS 

Gazebo 

**2. Build the package**

cd ~/UAV_SWARM

colcon build --packages-select drone_mission

source install/setup.bash

**3. Start ArduPilot SITL**

cd ~/ardupilot/ArduCopter

sim_vehicle.py -v ArduCopter --f gazebo-iris --console --model JSON

**4. Start MAVROS**

ros2 launch mavros apm.launch fcu_url:=udp://:14550@

**5. Launch the full mission**

ros2 run drone_mission mission_controller 

OR

ros2 launch drone_mission mission_launch

- **Useful overrides:**

ros2 launch drone_mission mission_launch \

  takeoff_altitude:=15.0 \
  
  hover_duration:=8.0 \
  
  battery_failsafe_pct:=25.0

**6. Start Gazebo**

gz sim -v4 -r iris_runway.sdf
  
**7. Visualize in RViz2**

rviz2 -d install/drone_mission/share/drone_mission/config/mission.rviz

**8. Record the mission**

./src/drone_mission/record_mission_bag.sh

**🧠 Mission State Machine**
```text
INIT
  ↓
ARMING / GUIDED
  ↓
TAKEOFF
  ↓
NAVIGATE ⇄ HOVER   (for every waypoint)
  ↓
RETURN_TO_LAUNCH
  ↓
LANDING
  ↓
MISSION_COMPLETE

```

**Failsafe triggers (any time during NAVIGATE / HOVER):**

Battery ≤ threshold

No MAVROS heartbeat for connection_timeout seconds

FCU reported as disconnected

Mission Aborted

→ Automatic switch to ArduPilot RTL mode.


## BCD Path Planning Algorithm Visuals

**Geometric-Based BCD**

<img width="2537" height="2562" alt="coverage_plan" src="https://github.com/user-attachments/assets/d2e8a34d-a53f-432a-83ff-1b5e113e03fd" />

**Grid-Based BCD**

<img width="1279" height="1048" alt="planned_vs_actual" src="https://github.com/user-attachments/assets/05e8e63b-ec7f-4d04-91f5-ed4f90211372" />


## 🎯 YOLO Detection on the Drone Swarm in Gazebo (December 2026)

YOLO now runs on the decentralised ROS 2 swarm. Each drone searches its part of the area, runs YOLOv8 on its own camera, and places every vehicle it finds on the map with GPS coordinates. Tested on the university PC on 28 December 2026.

![Three drones searching at the same time, each with its own YOLO](docs/three_drones_flight.gif)

*Camera views of the three drones during the test flight on 28 December 2026, at 4× speed. Green boxes are YOLO detections.*

**Repository with the code, run steps and full results:** [ROS_UAV_Detection](https://github.com/Muhammad-AHMAD07/ROS_UAV_Detection)

**What was done**

- **Gazebo Test World** — Iris drones with a downward camera, and 12 parked vehicles at known positions in a 120 × 80 m area ✅
- **YOLO on every Drone** — A separate ROS 2 detector node per drone, using our YOLOv8s model trained on VisDrone ✅
- **Geotagging** — From a box in the photo to a map and GPS position, using the drone's position and tilt at the moment of the photo ✅
- **Shared Target List** — The drones share their detections, and repeated sightings of one vehicle become one target ✅
- **Single Drone Test** — One Iris searched the whole area and landed by itself ✅
- **Three Drone Test** — Three Irises shared out the area without a central controller, kept their distance, and landed by themselves ✅

**Results (simulation, one flight each)**

| Flight | Vehicles found | False alarms | Area covered | Mean position error |
|---|---|---|---|---|
| One Iris | 12 of 12 | 0 | 33 of 33 cells | 0.47 m |
| Three Irises | 11 of 12 | 0 | 33 of 33 cells | 0.46 m |

![YOLO detecting a car from the flying Iris](docs/one_drone_uni_pc.png)

*A photo from the one-drone flight. YOLO places the red car at (24, 34) m on the map. It really stands at (25, 34) m.*

**What we learned**

- The three-drone flight missed the bus. YOLO saw it, but mostly cut off at the edge of the photo, and it processed only one photo every 2 seconds.
- Finding vehicles works well, but naming them needs more training: both pickups were called `car`, and the bus `van`.

**Stack:** ROS 2 Humble, MAVROS, ArduPilot SITL, Gazebo Harmonic, Ultralytics YOLOv8


## 👥 Team

- **Ahmad** [](https://github.com/oye-ahmad)  
  Project lead, ROS 2 mission stack, integration

- **Zainab** [](https://github.com/zainababbasi5)  
  Computer vision, YOLO experiments, video pipelines

- **Muhammad Ahmad** [](https://github.com/Muhammad-AHMAD07)  
  Computer Vision, object Detection, OpenCV, YOLO

- **Mahnoor** [](https://github.com/sagittariusNoor)  
  ROS2 and Simulation Tools

## 📈 Future Roadmap

   - Multi-UAV coordination ✅
 
   - Real-time object detection on live drone camera stream
 
   - Inter-drone communication (ROS 2 DDS / custom messaging)
 
   - Hardware-in-the-loop (HITL) testing
 
   - Real flight tests with PX4 / ArduPilot hardware


## 📄 License

This project is released under the MIT License.

## Acknowledgements

- **ArduPilot**

- **ROS 2**

- **Ultralytics YOLOv8**

- **MAVROS**

- **Jetson Nano**

- **VisDrone & Pascal VOC datasets**




                                  Built with ❤️ by the UAV Swarm Team

                            Towards fully autonomous cooperative aerial systems


