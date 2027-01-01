
"""Robot 2 -> Robot 1 handoff in the second half.

Run after "handoff_r1_r2 --cross", without reloading the world.
Robot 2 only turns arm joint 1, so the grip geometry is the same as in
the first handoff. Robot 1 slides its open gripper in under the cube.
"""
import math

import rclpy

from .handoff_r1_r2 import (R1_CROSS, R1_SECOND, R2_APPROACH, R2_HIGH, R2_POSE, R2_STANDOFF, turned)
from .pick_mission import PickMission
from .robot_communication import init_communication


# Corrected from the measured cube position in Webots.
R1_MEET = (0.321, 1.094, math.pi)


# Confirm a stable grasp for the named robot.
def check_cube(robot, name):
    robot.wait_until(robot.grasp_detected, lambda: robot.gripper_seq, f'{name} holds the cube', timeout=3.0)


# Transfer the cube from Robot 2 back to Robot 1 in the second half.
def main():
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

        x, y, _ = r2.base_pose
        if math.hypot(x - R2_POSE[0], y - R2_POSE[1]) > 0.01:
            raise RuntimeError('Robot 2 moved; fix the world file')
        x, y, _ = r1.base_pose
        start = R1_CROSS[-1]
        if math.hypot(x - start[0], y - start[1]) > 0.02 or not r1.arm_at(R1_SECOND):
            raise RuntimeError('Run handoff_r1_r2 --cross first')
        check_cube(r2, 'Robot 2')

        r1.open_gripper()

        r2.move_arm(R2_HIGH, 'Robot 2 raise')
        r2.move_arm(turned(R2_HIGH), 'Robot 2 swing')
        check_cube(r2, 'Robot 2')

        # Robot 2 is ready to hand off the cube
        link2.send_to(link1, 'READY_TO_HANDOVER')
        r1.navigate_to(*R1_MEET)

        # Robot 1 is ready to receive the cube
        link1.send_to(link2, 'READY_TO_RECEIVE')

        down = [turned(q) for q in [R2_STANDOFF] + R2_APPROACH]
        dz = -0.02
        q1, q2, q3, q4, q5 = down[-1]
        down[-1] = [q1, q2 - dz, q3 - dz, q4 + (2 * dz), q5]
        for i, target in enumerate(down, 1):
            r2.move_arm(target, f'Robot 2 lower {i}/{len(down)}')

        # Robot 1 has grapped the cube
        r1.close_gripper()          # raises if the grip is not confirmed
        link1.send_to(link2, 'CUBE_GRASPED')

        # Robot 2 opens its gripper and releases the cube
        r2.open_gripper()
        link2.send_to(link1, 'CUBE_RELEASED')

        for i, target in enumerate(down[-2::-1], 1):
            r2.move_arm(target, f'Robot 2 retract {i}/{len(down) - 1}')
            check_cube(r1, 'Robot 1')

        # Robot 2 has retracted its arm clear of Robot 1's closed fingers
        link2.send_to(link1, 'RETRACTED')
        
        r1.get_logger().info('TRANSFER R2 -> R1 SUCCESS')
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
