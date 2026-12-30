# Validation Report

## Development Environment

Windows + Ubuntu WSL 2
ROS 2 Jazzy
Webots R2025a

## Final Cube-Picking Tests

| Cube | Navigation | Picking and lifting |
|---|---|---|
| Yellow | PASS | PASS |
| Red | PASS | PASS |
| Green | PASS | PASS |
| Blue | PASS | PASS |

All four final missions were reported successful
by the developer in the development environment.

These were independent tests with simulation resets.

Continuous four-cube mission execution has not
been implemented or validated.

## Mathematical Validation

Historical dynamic TCP validation:

- Samples: 1680
- Passed: 1680
- Moving samples: 138
- Maximum position error: 0.099848 mm
- Maximum orientation error: 0.006249 deg

These results belong to the earlier TCP validation
stage.

## Grasp Improvement

An earlier integrated yellow-cube test failed
because the cube slipped during lifting.

The final implementation introduced:

- 5 N available force per motor
- Eight consecutive grasp samples before lifting
- Five incremental lifting steps

The developer subsequently reported successful
picking of all four cubes.

## Pending Validation

- Native Linux runtime
- ROS executable packaging smoke test
- Continuous multi-cube execution
- Robot 2 integration
- Complete university mission
