# ROS 2 Interface

## Command Topics

| Topic | Message Type | Purpose |
|---|---|---|
| /robot1/cmd_vel | geometry_msgs/msg/Twist | Mobile base velocity |
| /robot1/arm_cmd | std_msgs/msg/Float64MultiArray | Five arm joint targets |
| /robot1/gripper_cmd | std_msgs/msg/Float64 | Gripper displacement |

## Feedback Topics

| Topic | Message Type | Purpose |
|---|---|---|
| /robot1/joint_states | sensor_msgs/msg/JointState | Arm positions |
| /robot1/gripper_states | sensor_msgs/msg/JointState | Finger positions |
| /robot1/gripper_forces | sensor_msgs/msg/JointState | Finger positions and forces |
| /robot1/base_pose | std_msgs/msg/Float64MultiArray | Global robot pose |
| /robot1/fk_ground_truth | std_msgs/msg/Float64MultiArray | FK validation |
| /robot1/tcp_ground_truth | std_msgs/msg/Float64MultiArray | TCP validation |

## Units

- Linear position: meters
- Angular position: radians
- Linear velocity: meters per second
- Angular velocity: radians per second
- Force: newtons

## Base Pose Format

[simulation_time, x, y, yaw]

## FK and TCP Ground Truth Format

[simulation_time, q1, q2, q3, q4, q5,
 x, y, z, R00, R01, R02, R10, R11, R12, R20, R21, R22]

## Gripper Commands

0.050: Fully open
0.000: Fully closed target

The command represents the sum of both finger
displacements, not the physical pad-to-pad gap.

The approximate physical gap is:

gap = 0.021 + left_position + right_position

## Safety Behavior

Mobile base commands expire after 0.5 seconds
of simulation time.

The gripper uses position control with an available
motor force limit of 5 N.
