# Team Handoff

## Completed Scope

- Simulation environment implementation
- ROS 2 and Webots integration
- Automatic picking and lifting of all four cubes

## Entry Points

```bash
ros2 run youbot_control pick_mission yellow
ros2 run youbot_control pick_mission red
ros2 run youbot_control pick_mission green
ros2 run youbot_control pick_mission blue
```

## Reusable Classes

CubePicker:
- wait_for_driver()
- move_arm()
- open_gripper()
- close_gripper()
- grasp_detected()
- pick_from_aligned_base()

PickMission:
- navigate_to()
- pick_color()
- send_velocity()
- stop_base()

## Cube Coordinates

| Color | X | Y |
|---|---:|---:|
| Yellow | -1.8 | 1.5 |
| Red | -1.4 | 1.5 |
| Green | -1.0 | 1.5 |
| Blue | -0.6 | 1.5 |

## Remaining Requirements

1. Read the configurable eight-color array.
2. Select source cubes in the required order.
3. Transfer cubes to the elevated platform.
4. Implement Robot 2 control and coordination.
5. Receive cubes on the opposite side.
6. Deliver cubes to the specified colored destinations.

## Important Integration Notes

The existing pick_color() method assumes that Robot 1
starts near its initial world position.

The existing picking sequence also assumes HOME arm
configuration.

For continuous operation, the team must extend mission
management to support arbitrary valid starting poses,
delivery, release and safe repositioning.

Do not simply remove the initial-pose guard without
reviewing the waypoint paths.

Do not reset the world between cubes in the final
integrated university mission.

Robot 1 must not cross the dividing line while
carrying a cube.

Robot 2 currently has no implemented mission controller.

## Recommended Development Strategy

Keep the validated baseline in Git.

Develop additional functionality on separate branches.

Preserve existing ROS topic interfaces where possible.
