# KUKA YouBot — ROS 2 & Webots

University robotics project using KUKA YouBot robots,
ROS 2, Python and Webots simulation.

## Implemented Features

- Webots simulation environment
- ROS 2 integration
- Mecanum mobile base control
- Five-joint robotic arm control
- Gripper position and force feedback
- Forward kinematics
- Tool Center Point (TCP)
- Closed-loop mobile base navigation
- Automatic cube picking and lifting

## Environment

- Webots R2025a
- ROS 2 Jazzy
- Python 3.12
- Ubuntu / WSL 2

Validated environment: Windows + WSL 2.
Native Linux validation is pending.

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select youbot_control --symlink-install
source install/setup.bash
```

## Run the Simulation

Open the following world in Webots:

webots/worlds/webotsProject.wbt

Start the simulation and launch the ROS 2 driver:

```bash
ros2 launch youbot_control robot1_launch.py
```

## Automatic Cube Picking

Open another terminal in the repository directory:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Run one of the following commands:

```bash
ros2 run youbot_control pick_mission yellow
ros2 run youbot_control pick_mission red
ros2 run youbot_control pick_mission green
ros2 run youbot_control pick_mission blue
```

Reload the original simulation before each independent test.

The robot automatically navigates to the selected cube,
aligns itself, grasps the cube and lifts it.

## Validation

All four cube-picking missions passed in the development
simulation according to the developer's final tests.

The current gripper available force limit is 5 N per motor.

## Current Limitations

- Navigation uses known cube coordinates.
- Base localization uses read-only Webots Supervisor data.
- Navigation uses predefined waypoints.
- No dynamic obstacle avoidance.
- The current picking mission assumes the initial robot pose.
- Native Linux runtime validation is pending.

## Remaining Team Tasks

- Read the eight-color array.
- Pick cubes according to the required color order.
- Transfer cubes through the elevated platform.
- Coordinate Robot 1 and Robot 2.
- Deliver cubes to the required colored destinations.

## Architecture

pick_mission.py
    Navigation and mission execution.

pick_cube.py
    Grasping, lifting and feedback verification.

youbot_driver.py
    Low-level motor control and sensor feedback.

## Baseline Integrity

The initial validated source snapshot can be checked with:

```bash
sha256sum -c docs/BASELINE_SHA256SUMS.txt
```

This manifest describes the initial handoff snapshot.
Future source changes will require an updated manifest
if the team wishes to maintain checksum verification.

## Documentation

- [System Architecture](docs/ARCHITECTURE.md)
- [ROS Topics](docs/ROS_TOPICS.md)
- [Native Linux Setup](docs/SETUP_LINUX.md)
- [Windows and WSL Setup](docs/SETUP_WSL.md)
- [Team Handoff](docs/TEAM_HANDOFF.md)
- [Validation Report](docs/VALIDATION.md)

## Project Status

The first three university requirements have been
implemented.

The four automatic picking missions were successfully
tested independently in the development environment.

The remaining requirements will be implemented by
the project team.
