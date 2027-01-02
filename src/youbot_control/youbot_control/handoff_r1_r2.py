
"""Robot 1 -> Robot 2 handoff of one cube.

Without --transfer no gripper closes on or releases the cube.
The grippers are 180 degrees opposed: Robot 1 holds the cube from
below, Robot 2 takes it from above (axis tilted 20 deg from vertical).

With --transfer: Robot 2 closes and confirms its grip, Robot 1 opens,
then Robot 2 lifts the cube out of Robot 1's open fingers.
"""
import argparse
import math

import rclpy

from .pick_cube import HOME
from .pick_mission import PickMission
from .robot_communication import init_communication

# Robot 1 base poses on the way to the meeting point (x, y, yaw).
ROUTE = [(-1.15, 1.114, 0.0), (-0.32, 1.114, 0.0)]

# These poses assume Robot 1 is at ROUTE[-1] and Robot 2 is at R2_POSE.
R1_HANDOFF = [1.847, 1.555, 0.557, -1.763, 2.906]
# Align the incoming gripper with Robot 1's measured tool center in Webots.
R2_RECEIVE_Q1 = 0.242
R2_STANDOFF = [R2_RECEIVE_Q1, -0.068, -1.007, -1.717, 1.807]   # 6 cm above
R2_APPROACH = [
    [R2_RECEIVE_Q1, -0.059, -1.133, -1.601, 1.807],
    [R2_RECEIVE_Q1, -0.061, -1.240, -1.491, 1.807],
    [R2_RECEIVE_Q1, -0.075, -1.333, -1.385, 1.807],
    [R2_RECEIVE_Q1, -0.075, -1.333, -1.385, 1.807],    # at the cube
]
R2_LIFT = R2_APPROACH[-2::-1] + [R2_STANDOFF]
R2_POSE = (-0.012, 0.42, math.pi / 2)
# Robot 1 backs straight away from Robot 2 with its arm extended.
R1_CLEAR = (-0.32, 1.40, 0.0)
# Empty Robot 1 turns clockwise while it crosses the line.
R1_CROSS = [(0.0, 1.40, -math.pi / 2), (0.32, 1.40, math.pi)]
# Same arm pose for the second handoff; only joint 1 differs.
R1_SECOND = [-1.890] + R1_HANDOFF[1:]

# Robot 2 arm joint 1 on the second-half side.
R2_Q1 = -0.320
# 5 cm above the standoff.
R2_HIGH = [R2_RECEIVE_Q1, 0.045, -0.843, -1.775, 1.807]


# Set joint 1 to face the second half while preserving the other angles.
def turned(q):
    return [R2_Q1] + q[1:]


# Robot 2 waits here between two cubes.
R2_STANDBY = turned(R2_HIGH)


# Turn with the arm upright before extending to the target.
def turn_then_reach(robot, target, name):
    """Rotate with the arm upright first, then extend."""
    robot.move_arm([target[0], 0.0, 0.0, 0.0, target[4]], f'{name} turn')
    robot.move_arm(target, f'{name} reach')


# Check Robot 1's grasp if it was holding a cube.
def check_cube(r1, holding):
    if holding:
        r1.wait_until(
            r1.grasp_detected, lambda: r1.gripper_seq,
            'Robot 1 still holds the cube', timeout=3.0
        )


# Position both robots and optionally transfer the cube and move Robot 1 clear.
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--approach', action='store_true',
        help='Bring Robot 2 all the way to the cube position'
    )
    parser.add_argument(
        '--transfer', action='store_true',
        help='Pass the cube to Robot 2 (includes --approach)'
    )
    parser.add_argument('--clear', action='store_true', help='After the transfer, move Robot 1 away')
    parser.add_argument(
        '--cross', action='store_true',
        help='After --clear, drive Robot 1 to the second half'
    )
    args = parser.parse_args()
    args.clear = args.clear or args.cross
    args.transfer = args.transfer or args.clear

    rclpy.init()
    r1 = PickMission('robot1')
    r2 = PickMission('robot2')

    try:
        link1, link2 = init_communication(r1, r2)
        r1.wait_for_driver()
        r2.wait_for_driver()
        r1.wait_until(
            lambda: r1.base_pose is not None and r1.base_pub.get_subscription_count() > 0,
            lambda: r1.base_seq, 'Base feedback ready', timeout=15.0
        )
        r2.wait_until(
            lambda: r2.base_pose is not None,
            lambda: r2.base_seq, 'Robot 2 pose ready', timeout=15.0
        )

        # The arm angles only fit this one Robot 2 pose.
        x, y, yaw = r2.base_pose
        if (math.hypot(x - R2_POSE[0], y - R2_POSE[1]) > 0.01 or abs(yaw - R2_POSE[2]) > 0.02):
            raise RuntimeError(
                f'Robot 2 is at ({x:.3f}, {y:.3f}, '
                f'{math.degrees(yaw):.1f} deg); fix the world file'
            )

        standby = r2.arm_at(R2_STANDBY)
        if not (r1.arm_at(HOME) and (standby or r2.arm_at(HOME))):
            raise RuntimeError('Robot 1 arm must be at HOME, Robot 2 at HOME or standby')
        if r1.base_pose[0] > -1.10:
            raise RuntimeError('Robot 1 must start left of x = -1.10; reload the world')

        holding = r1.grasp_detected()
        r1.get_logger().info(f'Robot 1 holding a cube: {holding}')
        if args.transfer and not holding:
            raise RuntimeError('Run handoff_mission first: no cube held')

        for pose in ROUTE:
            r1.navigate_to(*pose)
        check_cube(r1, holding)

        turn_then_reach(r1, R1_HANDOFF, 'Robot 1')
        check_cube(r1, holding)

        # Robot 1 is ready to hand off the cube
        if args.transfer:
            link1.send_to(link2, 'READY_TO_HANDOVER')

        r2.open_gripper()
        if standby:
            r2.move_arm(R2_HIGH, 'Robot 2 swing back')
            r2.move_arm(R2_STANDOFF, 'Robot 2 standoff')
        else:
            turn_then_reach(r2, R2_STANDOFF, 'Robot 2')

        if args.approach or args.transfer:
            for i, target in enumerate(R2_APPROACH, 1):
                r2.move_arm(target, f'Robot 2 approach {i}/4')
            check_cube(r1, holding)

        if not args.transfer:
            r1.get_logger().info('HANDOFF POSITION REACHED')
            return 0

        # Robot 2 is ready to recieve the cube
        link2.send_to(link1, 'READY_TO_RECEIVE')

        # Robot 2 has gripped the cube
        r2.close_gripper()          # raises if the grip is not confirmed
        link2.send_to(link1, 'CUBE_GRASPED')

        # Robot 1 opens its gripper and release ethe cube
        r1.open_gripper()
        link1.send_to(link2, 'CUBE_RELEASED')


        for i, target in enumerate(R2_LIFT, 1):
            r2.move_arm(target, f'Robot 2 lift {i}/4')
            r2.wait_until(r2.grasp_detected, lambda: r2.gripper_seq, 'Robot 2 holds the cube', timeout=3.0)

        # Robot 2 has lifted the cube clear of Robot 1's open fingers
        link2.send_to(link1, 'TRANSFER_COMPLETE')
        r1.get_logger().info('TRANSFER R1 -> R2 SUCCESS')

        if args.clear:
            r1.navigate_to(*R1_CLEAR)
            r2.wait_until(
                r2.grasp_detected, lambda: r2.gripper_seq,
                'Robot 2 still holds the cube', timeout=3.0
            )
            r1.get_logger().info('ROBOT 1 CLEAR')

        # Robot 1 Crossed to the second half
        if args.cross:
            # Joint 1 turns away from Robot 2 before the base turns.
            r1.move_arm(R1_SECOND, 'Robot 1 swing arm')
            for pose in R1_CROSS:
                r1.navigate_to(*pose)
            link1.send_to(link2, 'CROSSED')
            r1.get_logger().info('ROBOT 1 IN SECOND HALF')

        return 0

    except RuntimeError as error:
        r1.get_logger().error(str(error))
        return 1

    except KeyboardInterrupt:
        return 130

    finally:
        if rclpy.ok():
            r1.stop_base()
            r1.destroy_node()
            r2.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
