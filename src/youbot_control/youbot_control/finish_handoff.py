
import math

import rclpy
from std_msgs.msg import Float64MultiArray

from .handoff_r1_r2 import (R1_SECOND, R2_POSE, R2_STANDBY, R2_STANDOFF, turned)
from .handoff_r2_r1 import R1_MEET, check_cube
from .pick_cube import HOME
from .pick_mission import PickMission
from .robot_communication import init_communication

# Both toward +x, away from the line. The arm folds after the first.
R1_AWAY = (0.62, 1.114, math.pi)
R1_LANE = (1.25, 1.114, math.pi)


# Retract Robot 2 and drive Robot 1 away carrying the cube.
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
        if (math.hypot(x - R1_MEET[0], y - R1_MEET[1]) > 0.02
                or not r1.arm_at(R1_SECOND)
                or not r2.arm_at(turned(R2_STANDOFF))):
            raise RuntimeError('Run handoff_r2_r1 first')
        check_cube(r1, 'Robot 1')

        # Lift Robot 2 clear of the cube; it waits there for the next one.
        r2.move_arm(R2_STANDBY, 'Robot 2 lift')
        link2.send_to(link1, 'ARM_CLEAR')

        r1.navigate_to(*R1_AWAY)
        check_cube(r1, 'Robot 1')
        # Start folding the arm and keep driving.
        r1.arm_pub.publish(Float64MultiArray(data=HOME))
        r1.navigate_to(*R1_LANE)
        r1.move_arm(HOME, 'Robot 1 carry pose')
        check_cube(r1, 'Robot 1')

        link1.send_to(link2, 'TRANSFER_COMPLETE')
        r1.get_logger().info('HANDOFF FINISHED')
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
