# Truck Twin-Trailer Simulation

A ROS 2 Gazebo simulation of a truck with two articulated trailers, featuring a proportional (P) controller for autonomous navigation and keyboard teleoperation.

![ROS 2](https://img.shields.io/badge/ROS_2-Humble-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Classic-orange)

## Overview

This project simulates a truck towing two trailers in a Gazebo environment. It includes:

- **URDF/Xacro robot description** of the truck and dual-trailer assembly
- **Proportional controller** for waypoint tracking and trajectory following
- **Keyboard teleoperation** for manual driving via `pynput`
- **ROS 2 Control integration** with position and velocity controllers

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic
- Python 3.10+

### ROS 2 Dependencies

```bash
sudo apt update && sudo apt install -y \
  ros-humble-gazebo-ros \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros2-control \
  ros-humble-robot-state-publisher \
  ros-humble-controller-manager \
  ros-humble-tf-transformations \
  ros-humble-rviz2 \
  ros-humble-geometry-msgs
```

### Python Dependencies

```bash
pip3 install transforms3d pynput
```

## Setup

```bash
# Clone the repository
git clone https://github.com/<your-username>/truck-twin-trailer-sim.git
cd truck-twin-trailer-sim

# Make scripts executable
chmod +x src/project1_description/scripts/p_controller.py
chmod +x src/project1_description/scripts/teleop.py

# Build the workspace
colcon build --symlink-install
source install/setup.bash
```

## Usage

You need three terminals. Source the workspace in each one first:

```bash
source ~/truck-twin-trailer-sim/install/setup.bash
```

**Terminal 1 — Launch Gazebo:**

```bash
ros2 launch project1_description sim.launch.py
```

**Terminal 2 — Run the P Controller:**

```bash
ros2 run project1_description p_controller.py
```

**Terminal 3 (Optional) — Keyboard Teleoperation:**

```bash
ros2 run project1_description teleop.py
```

## Keyboard Controls

| Key | Action |
|-----|--------|
| `W` | Forward |
| `S` | Backward |
| `A` | Turn Left |
| `D` | Turn Right |
| `Space` | Stop |
| `Q` | Quit |

## Troubleshooting

- **`np.maximum_sctype` error** — Your NumPy version is incompatible with `transforms3d`. Fix with `pip install "numpy<2.0"` or `pip install --upgrade transforms3d`.
- **`No module named 'pynput'`** — Install it with `pip install pynput`.
- **Controllers not loading** — Make sure `ros-humble-ros2-controllers` and `ros-humble-controller-manager` are installed.

# Falcon Integration

The robot model was also deployed on a Falcon simulation platform via remote server access. Blender was used to convert the URDF model to FBX format, which is required by the Falcon editor.

## Challenges Encountered

- **System crash on local installation** — Initial attempts to install the Falcon Editor locally failed due to its high graphical demands, resulting in a PC crash.
- **VM complexity** — Switching to a team-provided virtual machine introduced a steep learning curve with the UI and difficulty controlling the environment via mouse over a remote connection.
- **Physics engine knowledge gap** — The underlying physics engine required deeper domain knowledge than initially anticipated, creating a barrier to effective operation.
- **Limited troubleshooting resources** — Internal documentation and community support for the Falcon Editor were insufficient to resolve simulation errors efficiently.
- **Unresolved directional error** — A critical issue where the vehicle moved in the opposite direction could not be resolved before the project deadline.
- **video ink** -
https://drive.google.com/file/d/1DC-G-qakksDE5BW8vHc-ZRFR2-tt5KQR/view

## Contributors

- Rahul Ravi Vk
- Rishi Mehta
- Pratham Salvi
