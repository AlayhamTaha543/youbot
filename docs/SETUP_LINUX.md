# Native Linux Setup

Status: Pending runtime validation by the team.

Recommended environment:

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Webots R2025a
- Python 3.12

Install ROS 2 Jazzy and Webots R2025a first.

Install the required ROS packages and build tools:

```bash
sudo apt update
sudo apt install \
    ros-jazzy-webots-ros2 \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-numpy
```

From the repository root:

```bash
source /opt/ros/jazzy/setup.bash

rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro jazzy \
    -y

colcon build \
    --packages-select youbot_control \
    --symlink-install

source install/setup.bash
```

If rosdep has not been initialized, initialize it
once using sudo rosdep init, then run rosdep update.

Open webots/worlds/webotsProject.wbt in Webots.

Robot 1 uses an external controller.
Robot 2 is not controlled by the current implementation.

Run:

```bash
ros2 launch youbot_control robot1_launch.py
```

From another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 run youbot_control pick_mission yellow
```

Confirm that Webots is connected and that the robot
physically lifts the selected cube.

## Troubleshooting

Check ROS nodes and topics using:

```bash
ros2 node list --no-daemon
ros2 topic list --no-daemon
```

Ensure Webots is running and robot1 uses <extern>.

Do not reuse Windows-specific paths or WSL network
settings on native Linux.

## Official References

https://docs.ros.org/en/jazzy/

https://github.com/cyberbotics/webots/releases/tag/R2025a
