# Contributing to gesture-arm-ros2

Thank you for your interest! This project implements a real-time gesture-controlled UR5e robotic arm simulation using ROS2 and MediaPipe.

## 🛠️ Prerequisites

| Dependency | Version | Install |
|---|---|---|
| Ubuntu | 22.04 LTS | — |
| ROS2 | Humble Hawksbill | [docs.ros.org](https://docs.ros.org/en/humble/Installation.html) |
| Python | 3.10+ | `sudo apt install python3.10` |
| MediaPipe | Latest | `pip install mediapipe` |
| OpenCV | 4.x | `pip install opencv-python` |

## 🚀 Setup & Running

### 1. Clone the repository
```bash
git clone https://github.com/Aaditya0815/gesture-arm-ros2.git
cd gesture-arm-ros2
```

### 2. Source your ROS2 environment
```bash
source /opt/ros/humble/setup.bash
```

### 3. Install Python dependencies
```bash
pip install mediapipe opencv-python numpy
```

### 4. Build the ROS2 workspace
```bash
colcon build
source install/setup.bash
```

### 5. Launch the simulation

**Terminal 1** — Start the gesture controller node:
```bash
ros2 run gesture_arm_controller gesture_controller
```

**Terminal 2** — Launch RViz2 visualization:
```bash
ros2 launch gesture_arm_controller arm_display.launch.py
```

## 🎮 Controls

| Gesture | Action |
|---|---|
| Open hand, move wrist | Control arm XYZ position |
| Make a fist | Close gripper |
| Open hand (flat) | Open gripper |
| Hold specific pose | Switch between TELEOP / AUTO / STOP modes |

**Mode switching uses hysteresis locking** — you must hold a mode-trigger pose for 15+ consecutive frames to prevent accidental mode changes.

## 🧠 Key Architecture Concepts

- **1€ Adaptive Filter:** Jitter removal on MediaPipe landmark coordinates. Adaptive cutoff frequency rises when velocity is high (fast motion → less smoothing) and falls when velocity is low (fine control → more smoothing). Prevents micro-tremor while preserving responsiveness.
- **8-Pass Iterative IK:** Geometric solver that converges joint angles over 8 passes, with FK coordinate correction after each pass to prevent drift accumulation.
- **URDF Coordinate Bug Fix:** The UR5e URDF has a 180° rotation discrepancy between the base frame and the camera frame. Fixed by applying a coordinate transform before passing positions to the IK solver.
- **UDP Socket Transport:** Low-latency gesture data transport to the robot controller via UDP (not ROS2 topics) to minimize serialization overhead.

## 📁 Project Structure

```
gesture-arm-ros2/
├── gesture_arm_controller/
│   ├── gesture_controller.py    # Main MediaPipe + IK pipeline
│   ├── arm_kinematics.py        # 8-pass IK solver
│   ├── adaptive_filter.py       # 1€ filter implementation
│   └── launch/
│       └── arm_display.launch.py
├── urdf/
│   └── ur5e_custom.urdf.xacro
└── README.md
```

## 🐛 Known Issues / Gotchas

- MediaPipe landmark confidence drops in low-light. Ensure good ambient lighting.
- The 1€ filter `min_cutoff` parameter (default 0.5 Hz) may need tuning per user.
- If RViz2 shows wrong arm orientation, check the URDF frame transform (the 180° base rotation fix must be applied).
