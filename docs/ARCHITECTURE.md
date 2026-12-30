# System Architecture

## Software Layers

1. Mission Layer: pick_mission.py
2. Manipulation Layer: pick_cube.py
3. Driver Layer: youbot_driver.py
4. Simulation Layer: Webots

## Mission Layer

PickMission inherits from CubePicker and implements
closed-loop mobile base navigation.

It uses known cube coordinates and read-only Supervisor
feedback to reach the desired picking position.

## Manipulation Layer

CubePicker implements:

- Gripper opening
- Pre-grasp positioning
- Approach
- Bilateral grasp detection
- Incremental lifting
- Grasp retention verification

The controller waits for sensor feedback rather than
relying exclusively on fixed delays.

## Driver Layer

YoubotDriver implements:

- Mecanum wheel velocity control
- Five-joint arm position control
- Gripper position control
- Joint position feedback
- Gripper force feedback
- FK and TCP ground truth
- Base pose feedback
- Mobile base command watchdog

## Gripper Configuration

Available force: 5 N per motor.

Grasp detection uses estimated finger gap and bilateral
motor force feedback.

The cube is lifted using physical contact and friction.
Supervisor is not used to attach or teleport cubes.

## Navigation

Navigation uses proportional closed-loop control with
world-frame to robot-frame velocity transformation.

The robot follows predefined waypoints in a known
simulation environment.

Dynamic obstacle avoidance is not implemented.

## Mathematical Models

Verified FK and TCP reference implementations are
available in reference/.

The current picking mission uses validated joint poses
rather than a general-purpose inverse kinematics solver.
