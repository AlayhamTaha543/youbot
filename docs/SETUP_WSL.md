# Windows + WSL 2 Setup

This was the environment used to develop and validate
the four automatic cube-picking missions.

## Architecture

Windows:
- Webots R2025a

Ubuntu WSL 2:
- ROS 2 Jazzy
- Python 3.12
- youbot_control package

## Build

From the repository root in WSL:

```bash
source /opt/ros/jazzy/setup.bash

colcon build \
    --packages-select youbot_control \
    --symlink-install

source install/setup.bash
```

## Run

Open the original repository world using Webots
on Windows.

If necessary, copy the complete webots directory
to a Windows-accessible location.

Start the simulation.

Terminal 1 in WSL:

```bash
ros2 launch youbot_control robot1_launch.py
```

Terminal 2 in WSL:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run youbot_control pick_mission yellow
```

## Notes

The existing WSL-to-Webots communication configuration
should be retained on the development machine.

Host-specific network settings are not stored in
the repository.

The exact previous host configuration is not fully
documented.

Official ROS 2 Webots Windows instructions:

https://docs.ros.org/en/jazzy/Tutorials/Advanced/Simulators/Webots/Installation-Windows.html
