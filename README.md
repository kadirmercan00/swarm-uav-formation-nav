<div align="center">

# Swarm UAV Formation Navigation & Ground Control Station (GCS)

**TEKNOFEST 2025 Swarm UAV Competition (Finalist — Blackhead Aviation): Pixhawk Avionics, PyMAVLink NED Velocity & APF Guidance, ESP32 Wi-Fi Mesh, OpenCV ArUco Landing & Custom PyQt5 GCS**

<br/>

<table>
  <tr>
    <td align="center"><img src="docs/images/swarm_uav_front.jpg" alt="Blackhead Aviation F450 Pixhawk Swarm UAV Front View" width="420" /></td>
    <td align="center"><img src="docs/images/swarm_uav_top.jpg" alt="Blackhead Aviation Swarm UAV Top Avionics View" width="420" /></td>
  </tr>
  <tr>
    <td align="center"><em>Custom F450 Pixhawk Swarm UAV Platform (Front View)</em></td>
    <td align="center"><em>Onboard Avionics Stack, GPS Mast &amp; Power Distribution (Top View)</em></td>
  </tr>
</table>

<br/>

[![Competition: TEKNOFEST 2025 Finalist](https://img.shields.io/badge/TEKNOFEST_2025-Swarm_UAV_Finalist-0ea5e9)](https://www.teknofest.org/)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![PyQt5 GCS](https://img.shields.io/badge/GCS-Custom_PyQt5_Cockpit-10b981)](gcs/)
[![Protocol: PyMAVLink](https://img.shields.io/badge/Avionics-PyMAVLink_%7C_DroneKit-orange)](core/)
[![Comms: ESP32 Wi-Fi Mesh](https://img.shields.io/badge/Comms-ESP32_Wi--Fi_Mesh-E7352C?logo=espressif&logoColor=white)](comms/)
[![Vision: OpenCV ArUco](https://img.shields.io/badge/Vision-OpenCV_ArUco-5C3EE8?logo=opencv&logoColor=white)](vision/)
[![Interactive Demo](https://img.shields.io/badge/Demo-Web_Formation_Simulator-brightgreen)](simulator/)

[PyQt5 GCS Showcase](#-custom-pyqt5-ground-control-station-real-screenshots) • [4 Competition Missions](#-four-competition-mission-workflows) • [Architecture](#-system-architecture) • [Web Simulator](simulator/) • [Flight Cores](core/)

</div>

---

## Executive Summary

Built as part of the **Blackhead Aviation** team (**TEKNOFEST 2025 Swarm UAV Competition Finalist**), this repository showcases our multi-UAV avionics integration, inter-drone wireless state sharing, autonomous mission logic, and custom **PyQt5 Ground Control Station (GCS)** software.

My primary engineering contributions on the platform focused on:
1. **Avionics Integration & Companion Control:** Pixhawk flight controller integration, **DroneKit / PyMAVLink** `10 Hz` local NED velocity/position command loops, and **Artificial Potential Field (APF)** inter-agent collision avoidance (`core/`).
2. **Inter-UAV Wireless Positioning (`ESP32 Wi-Fi Mesh`):** Serial bridge (`comms/esp_mesh.py`) connecting onboard companion computers to **ESP32 Wi-Fi Mesh** transceivers so drones exchange GPS/NED telemetry and formation updates without relying on cellular networks.
3. **Custom PyQt5 Ground Control Station (`gcs/`):** Dedicated desktop mission interfaces supporting interactive map waypoint selection, V/Line/Echelon formation geometry configuration, autonomous mission step sequencing, fleet member addition/removal, and live ArUco status monitoring.
4. **4-Mission Competition Architecture:** Coordinated multi-drone navigation, dynamic swarm add/drop maneuvers, dual-UAV area scanning, and visual **OpenCV ArUco** target localization guiding a non-camera follower drone to autonomous landing.

---

## Custom PyQt5 Ground Control Station (Real Screenshots)

<table>
  <tr>
    <td align="center"><img src="docs/images/gcs_formation_nav.jpg" alt="PyQt5 GCS Map Waypoints and V-Formation Planner" width="420" /></td>
    <td align="center"><img src="docs/images/gcs_mission_sequence.jpg" alt="PyQt5 GCS Autonomous Mission Step Sequencer" width="420" /></td>
  </tr>
  <tr>
    <td align="center"><em>Interactive Map Waypoint Picker &amp; V-Formation Geometry Planner</em></td>
    <td align="center"><em>Step-by-Step Autonomous Mission Sequencer (Takeoff, Formation, Move, Land)</em></td>
  </tr>
  <tr>
    <td align="center"><img src="docs/images/gcs_esp_mesh.jpg" alt="PyQt5 GCS ESP32 Mesh Serial Link and Drone Add/Remove Controls" width="420" /></td>
    <td align="center"><img src="docs/images/gcs_dual_lawnmower.jpg" alt="Dual-UAV Cooperative Lawnmower Area Scan Planner" width="420" /></td>
  </tr>
  <tr>
    <td align="center"><em>ESP32 Mesh Serial Connection &amp; Dynamic Swarm Add/Drop Fleet Controls</em></td>
    <td align="center"><em>Dual-UAV Cooperative Lawnmower Area Scan Path Planner</em></td>
  </tr>
</table>

---

## Four Competition Mission Workflows

1. **Formation Navigation & Leader–Follower Tracking:** Leader navigates planned map waypoints while followers compute NED velocity vectors (`SET_POSITION_TARGET_LOCAL_NED`) at `10 Hz` to hold V/Column/Echelon spacing with APF repulsion safety boundaries.
2. **Dynamic Swarm Add / Drop (`Drone Ekle` / `Drone Çıkar`):** Operators can inject or detach individual UAVs via the PyQt5 GCS mid-mission while the mesh recalculates follower slot assignments.
3. **Inter-Drone ESP32 Wi-Fi Mesh Telemetry:** Broadcasts leader pose, yaw, and mission state frames between drones and the ground station over a local `115200` baud ESP32 serial mesh bridge.
4. **Cooperative ArUco Detection & Guided Landing (`vision/`):** Two camera-equipped UAVs perform a cooperative search scan (`drone0_aruco.py`, `drone1_aruco.py`); once an **OpenCV ArUco** marker is locked, its GPS/offset target is shared over mesh so the third (non-camera) UAV executes precision landing (`drone2_aruco.py`).

---

## System Architecture

```mermaid
flowchart TD
    subgraph GroundStation ["Custom PyQt5 GCS (Laptop + ESP32 USB Mesh Node)"]
        GCS["BLACKHEAD PyQt5 Cockpit<br/>Map Waypoints + Mission Sequencer + Add/Drop"]
    end

    subgraph LeaderUAV ["Leader UAV (Drone 0 - Pixhawk + Companion)"]
        L_MESH["ESP32 Wi-Fi Mesh"] -->|"State Broadcast"| F1_MESH
        L_MESH -->|"State Broadcast"| F2_MESH
        L_MAV["PyMAVLink Core + ArUco Scan"]
    end

    subgraph Follower1 ["Follower UAV 1 (Camera + Pixhawk)"]
        F1_MESH["ESP32 Wi-Fi Mesh"] --> F1_CORE["PyMAVLink 10 Hz NED + APF Core"]
        F1_CAM["OpenCV ArUco Tracker"] -->|"Target Coordinate"| F1_MESH
    end

    subgraph Follower2 ["Follower UAV 2 (No-Camera Target Lander)"]
        F2_MESH["ESP32 Wi-Fi Mesh"] --> F2_CORE["PyMAVLink 10 Hz NED + APF Core"]
    end

    GCS <-->|"Serial 115200 Mesh Commands & Telemetry"| L_MESH
```

---

## Interactive Browser Formation Demo (`simulator/`)

For quick architectural demonstration without physical Pixhawk hardware or SITL setup, [`simulator/index.html`](simulator/index.html) provides a browser-based 2D visualizer showing attractive formation vectors ($\vec{F}_{\text{att}}$), obstacle repulsion vectors ($\vec{F}_{\text{rep}}$), and geometry switching.

---

## Repository Structure

```
swarm-uav-formation-nav/
├── docs/
│   ├── APF_MATHEMATICS.md                # Potential field equations reference
│   └── images/                           # Real Pixhawk UAV photos & PyQt5 GCS captures
├── core/                                 # PyMAVLink leader & follower navigation loops
│   ├── leader_fnav.py
│   ├── follower1_fnav.py
│   └── follower2_fnav.py
├── comms/
│   └── esp_mesh.py                       # ESP32 Wi-Fi Mesh serial telemetry bridge
├── gcs/
│   ├── ui_formation_navigation.py        # PyQt5 Swarm Formation & Waypoint Cockpit
│   └── ui_aruco.py                       # ArUco monitoring interface
├── vision/                               # OpenCV ArUco marker detection scripts
├── sim/                                  # Offline Python trajectory visualizer & unit tests
├── simulator/                            # Browser-based 2D formation demo (HTML/JS)
└── .github/workflows/python-lint.yml
```

---

## Quick Start

### 1. Run Offline Vector & Trajectory Tests
```bash
python -m unittest discover -s sim/tests
python sim/swarm_visualizer.py --steps 120
```

### 2. Launch PyQt5 Ground Control Station
```bash
python gcs/ui_formation_navigation.py
```

---

## Attribution

Engineered by **[Kadir Mercan](https://www.linkedin.com/in/kadir-mercan-/)** (Avionics, ESP32 Mesh & PyQt5 GCS — Blackhead Aviation Team)  
*Mechatronics Engineer | Embedded Systems, Multi-Layer PCB Design & Industrial IoT* • [kadirmercan5@gmail.com](mailto:kadirmercan5@gmail.com)
