# ROS 2 Warehouse Autonomous Stacker Simulation

An autonomous warehouse pallet-handling simulation built with **ROS 2 Jazzy**, **Gazebo Harmonic**, **Nav2 (AMCL + Pure Pursuit + Collision Monitor)**, **OpenCV ArUco visual docking**, and a **mobile-responsive PWA web dashboard**.

## Key Features

- **Custom Compact Fork Stacker (`models/compact_stacker/`)**: Skid-steer mobile base with a powered prismatic fork carriage (`lift_joint`), 2D GPU LiDAR (`1.06 m`), and pitched front RGB camera.
- **Sensor-Only Localization (`nav2_amcl`)**: Uses `/stacker/scan` and the generated warehouse map for `map → odom` localization without ground-truth shortcuts.
- **ArUco Visual Servoing (`tools/aruco_detector.py`)**: Detects `DICT_4X4_50` ArUco markers on cargo cartons via `/stacker/camera/image` to align the forks into pallet pockets during pickup, and anchors rack approaches against the LiDAR front beam.
- **Multi-Bay & Multi-Rack WMS (`dashboard/mission.py`)**:
  - Manages two independent pallet+carton loads (`Receiving A`, `Staging B`) and three lowest-shelf rack slots (`N2E`, `S2W`, `S2E`) at `0.44 m` deck height.
  - Publishes stationary floor pallets to a dedicated Nav2 `floor_obstacles` costmap layer (`/stacker/floor_pallets_scan`) so the robot routes around other floor loads.
- **Mobile-Responsive PWA Dashboard (`dashboard/`)**:
  - **Operator UI (`:8765`)**: Token-protected dispatch controls (`Source → Destination`), live top-down warehouse schematic, bay inventory, and mission progress.
  - **Guest UI (`:8766`)**: Read-only live monitoring view.
  - Installable as a Progressive Web App (PWA) on Android/iOS with a mobile bottom navigation bar.

## Prerequisites

Ubuntu 24.04 with ROS 2 Jazzy:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-rviz2 ros-jazzy-tf2-ros \
  ros-jazzy-cv-bridge python3-opencv
```

## Run Locally

### With Gazebo GUI + RViz + Web Dashboard
```bash
STACKER_GUI=1 bash run_dispatch.sh
```
Open in your browser:
- **Operator**: `http://127.0.0.1:8765`
- **Guest (read-only)**: `http://127.0.0.1:8766`

### Access from Mobile (Same Wi-Fi)
```bash
STACKER_BIND_HOST=0.0.0.0 STACKER_GUI=1 bash run_dispatch.sh
```
Then open `http://<your-pc-lan-ip>:8765` (Operator) or `:8766` (Guest) on your phone, or install via **Add to Home Screen**.

### Headless Verification
Terminal 1:
```bash
bash run_dispatch.sh /tmp/warehouse-check
```
Terminal 2:
```bash
python3 tests/check_amcl_aruco.py
```

## Project Structure

```text
├── config/          # Gazebo-ROS bridge, Nav2/AMCL params, BT XML, RViz config
├── dashboard/       # Python HTTP server, WMS mission state machine, PWA frontend
├── models/          # Compact stacker, pallets, and ArUco-tagged cartons (SDF)
├── tests/           # Automated headless verification scripts
├── tools/           # Scenario/map builder, Nav2 command adapter, ArUco detector
├── worlds/          # 18x12m warehouse SDF with 8 rack units & bay markings
└── run_dispatch.sh  # Unified launcher
```
