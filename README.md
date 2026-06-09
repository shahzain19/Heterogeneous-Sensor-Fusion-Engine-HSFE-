# Heterogeneous Sensor Fusion Engine (HSFE)

A high-performance C++20 implementation of an Extended Kalman Filter (EKF) designed to fuse asynchronous, multi-rate data from 3D AESA Radar and 2D EO/IR (Electro-Optical/Infrared) sensors into a unified tactical track.

## 🚀 Overview

HSFE is a distributed tactical system that solves the problem of resilient target tracking in environments where individual sensor modalities may be degraded (e.g., Radar jamming or EO/IR atmospheric occlusion). By fusing active range-bearing data with passive high-angular-resolution data, the engine maintains a high-fidelity 6D kinematic state vector.

### Key Features
- **Extended Kalman Filter (EKF):** Uses a Constant Velocity (CV) model with white-noise acceleration.
- **Asynchronous Data Fusion:** Handles multi-rate sensor streams (10Hz Radar, 30Hz EO/IR) via a thread-safe event loop.
- **Distributed Architecture:** Standalone microservices communicating via a custom binary UDP protocol.
- **Tactical Visualization:** A high-performance TUI-based Ground Control Station (GCS) monitor.
- **High Precision:** Validated with analytical Jacobians and achieved a final position RMSE of <9m in simulation.

---

## 🏗 System Architecture

The project is structured as a suite of networked applications:

1.  **`fusion_service`**: The central processing hub (The "Brain").
2.  **`radar_mock`**: Simulates a 3D Radar unit (Range, Azimuth, Elevation).
3.  **`eoir_mock`**: Simulates a 2D EO/IR gimbal (Azimuth, Elevation).
4.  **`tactical_monitor`**: Real-time 2D Radar Scope and telemetry display.

### Data Flow
`Sensors (Mocks)` ➔ `UDP Port 5005` ➔ `Fusion Service (EKF)` ➔ `UDP Port 5006` ➔ `Tactical Monitor`

---

## 🔬 Mathematical Foundation

The engine maintains a state vector:
$$\mathbf{x} = \begin{bmatrix} x & y & z & \dot{x} & \dot{y} & \dot{z} \end{bmatrix}^T$$

### Measurement Models
- **Radar (Active):** $h(\mathbf{x}) = [\sqrt{x^2+y^2+z^2}, \text{atan2}(y,x), \text{atan2}(z, \sqrt{x^2+y^2})]^T$
- **EO/IR (Passive):** $h(\mathbf{x}) = [\text{atan2}(y,x), \text{atan2}(z, \sqrt{x^2+y^2})]^T$

The engine calculates analytical Jacobians $\mathbf{H}$ for each update step to map Cartesian states to the non-linear measurement space.

---

## 🛠 Build & Run

### Prerequisites
- G++ (C++20 support)
- Make
- Eigen 3.4.0 (Bundled in `external/`)

### Compilation
```bash
make -j$(nproc)
```

### Execution (Distributed Mode)
To see the full system in action, open four terminals and run:

1.  **Terminal 1 (Fusion Service):** `./bin/fusion_service`
2.  **Terminal 2 (Radar Mock):** `./bin/radar_mock`
3.  **Terminal 3 (EO/IR Mock):** `./bin/eoir_mock`
4.  **Terminal 4 (Tactical Monitor):** `./bin/tactical_monitor`

---

## 📂 Project Structure

- `src/`: Core implementation files.
- `include/HSFE/`: Public API and data structures.
- `external/eigen/`: Bundled Eigen library.
- `tests/`: Simulation and Jacobian validation suite.
- `bin/`: Compiled binaries.

## 📜 License
This project is intended for engineering demonstration purposes.
