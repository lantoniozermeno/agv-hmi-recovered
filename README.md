# AGV with HMI for Logistics (Recovered Snapshot)
**Stack:** ROS2 Humble · Jetson Nano (edge) + Host PC · OpenCV · (ArUco) · Encoders · (optionally LiDAR)

**What this is.** Recovered snapshot of my warehouse AGV with a web HMI. The final production codebase was lost; this repository documents the recovered modules and the split-compute architecture (Jetson = low-level/control, Host PC = heavier vision).

## Status
- **State:** Recovered snapshot (not final)
- **Originally built:** 2024 (approx.)
- **Uploaded to GitHub:** 2025-08
- **Known missing:** final HMI, tuned launch files/params, some perception components.

## Architecture
- **Jetson (`jetson_ws/`)**: base drivers/control, odometry, cmd_vel bridge, TF tree.
- **Host PC (`host_ws/`)**: camera capture + ArUco detection (pose), high-level logic.
- **Maps (`docs/maps/`)**: occupancy grid and YAML (if applicable).
- **Calibration (`docs/calibration_chess/`)**: chessboard images used for camera calibration.