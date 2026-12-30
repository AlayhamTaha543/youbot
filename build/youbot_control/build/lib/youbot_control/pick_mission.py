import argparse
import math
import time

import rclpy
import json
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray

if __package__:
    from .pick_cube import CubePicker, HOME
else:
    from pick_cube import CubePicker, HOME


CUBES = {
    "yellow": (-2.08, 1.5),
    "red":    (-1.72, 1.5),
    "green":  (-1.36, 1.5),
    "blue":   (-1.0, 1.5)
}

PICK_DISTANCE = 0.36
PICK_YAW = math.pi / 2
OBSERVATION_X = -1.5030899526889807
OBSERVATION_Y = -0.4099860508467089
OBSERVATION_YAW = -1.58
POSITION_TOLERANCE = 0.004
YAW_TOLERANCE = 0.01

MAX_LINEAR_SPEED = 0.18
MAX_ANGULAR_SPEED = 0.35


def clamp(value, limit):
    return max(-limit, min(limit, value))


def normalize_angle(angle):
    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


class PickMission(CubePicker):

    def __init__(self, robot='robot1'):

        super().__init__(robot)

        self.base_pose = None
        self.base_seq = 0

        self.base_pub = self.create_publisher(
            Twist,
            f'/{robot}/cmd_vel',
            10
        )

        self.base_sub = self.create_subscription(
            Float64MultiArray,
            f'/{robot}/base_pose',
            self.base_callback,
            10
        )
        self.color_sequence = None

        self.color_sequence_sub = self.create_subscription(
            String,
            '/robot1/color_sequence',
            self.color_sequence_callback,
            10
        )

    def base_callback(self, msg):

        if len(msg.data) != 4:
            return

        if not all(math.isfinite(v) for v in msg.data):
            return

        self.base_pose = list(msg.data[1:4])
        self.base_seq += 1

    def send_velocity(self, vx=0.0, vy=0.0, wz=0.0):

        msg = Twist()

        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)

        self.base_pub.publish(msg)

    def stop_base(self):

        self.send_velocity()

    def navigate_to(self, tx, ty, target_yaw):

        self.get_logger().info(
            f'Navigating to ({tx:.3f}, {ty:.3f}), '
            f'yaw={math.degrees(target_yaw):.1f} deg'
        )

        deadline = time.monotonic() + 90.0

        last_seq = self.base_seq
        last_feedback = time.monotonic()

        stable = 0

        try:

            while rclpy.ok() and time.monotonic() < deadline:

                rclpy.spin_once(
                    self,
                    timeout_sec=0.1
                )

                if self.base_seq == last_seq:

                    if time.monotonic() - last_feedback > 3.0:
                        raise RuntimeError(
                            'Base pose feedback lost'
                        )

                    continue

                last_seq = self.base_seq
                last_feedback = time.monotonic()

                x, y, yaw = self.base_pose

                ex = tx - x
                ey = ty - y

                distance = math.hypot(ex, ey)

                yaw_error = normalize_angle(
                    target_yaw - yaw
                )

                position_ok = (
                    distance <= POSITION_TOLERANCE
                )

                yaw_ok = (
                    abs(yaw_error) <= YAW_TOLERANCE
                )

                if position_ok and yaw_ok:

                    self.stop_base()
                    stable += 1

                    if stable >= 4:

                        self.get_logger().info(
                            f'Navigation PASS: '
                            f'error={distance*1000:.2f} mm, '
                            f'yaw error='
                            f'{math.degrees(yaw_error):.3f} deg'
                        )

                        return

                    continue

                stable = 0

                if position_ok:

                    vx = 0.0
                    vy = 0.0

                else:

                    speed = min(
                        MAX_LINEAR_SPEED,
                        max(0.02, 1.2 * distance)
                    )

                    world_vx = speed * ex / distance
                    world_vy = speed * ey / distance

                    # World frame -> robot local frame.
                    vx = (
                        math.cos(yaw) * world_vx
                        + math.sin(yaw) * world_vy
                    )

                    vy = (
                        -math.sin(yaw) * world_vx
                        + math.cos(yaw) * world_vy
                    )

                if yaw_ok:

                    wz = 0.0

                else:

                    wz = clamp(
                        1.5 * yaw_error,
                        MAX_ANGULAR_SPEED
                    )

                    if abs(wz) < 0.025:
                        wz = math.copysign(
                            0.025, yaw_error
                        )

                self.send_velocity(vx, vy, wz)

            raise RuntimeError(
                'Navigation timeout'
            )

        finally:

            self.stop_base()
############=======
    def color_sequence_callback(self, msg):
        try:
            sequence = json.loads(msg.data)

            if not isinstance(sequence, dict):
                raise ValueError('Sequence must be a JSON object')

            pickup = sequence.get('pickup_order')
            destination = sequence.get('destination_order')

            valid_colors = set(CUBES.keys())

            if not isinstance(pickup, list) or len(pickup) != 4:
                raise ValueError('Invalid pickup order')

            if not isinstance(destination, list) or len(destination) != 4:
                raise ValueError('Invalid destination order')

            pickup = [c.lower() for c in pickup]
            destination = [c.lower() for c in destination]

            if set(pickup) != valid_colors:
                raise ValueError('Invalid pickup colors')

            if set(destination) != valid_colors:
                raise ValueError('Invalid destination colors')

            previous = self.color_sequence

            self.color_sequence = {
                'pickup_order': pickup,
                'destination_order': destination
            }

            # The reader repeats itself; log only changes.
            if self.color_sequence != previous:
                self.get_logger().info(
                    f'Received color sequence: {self.color_sequence}'
                )

        except (ValueError, TypeError, KeyError) as error:
            self.get_logger().error(
                f'Rejected color sequence: {error}'
            )


    def wait_for_color_sequence(self, timeout=90.0):
        self.get_logger().info(
            'Waiting for validated color sequence...'
        )

        deadline = time.monotonic() + timeout

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            if self.color_sequence is not None:
                self.get_logger().info(
                    'Color sequence received successfully.'
                )
                return self.color_sequence

        raise RuntimeError('Timed out waiting for color sequence')

    def go_to_start(self):
        """Drive from where the robot is now to the safe corridor."""
        if not self.arm_at(HOME):
            self.move_arm(HOME, 'Arm home')

        x, y, yaw = self.base_pose

        if x > 0 or (x > -0.9 and abs(y) < 1.05):
            raise RuntimeError(
                'Robot is too close to the platform; move it back first'
            )

        # x = -1.5 is clear of the platform for every y.
        self.navigate_to(-1.5, y, yaw)
        self.navigate_to(-1.5, 0.0, yaw)

    def pick_color(self, color):

            self.wait_for_driver()

            self.wait_until(
                lambda: (
                    self.base_pose is not None
                    and self.base_pub.get_subscription_count() > 0
                ),
                lambda: self.base_seq,
                'Base feedback ready',
                timeout=15.0
            )

            self.go_to_start()

            cube_x, cube_y = CUBES[color]

            target_x = cube_x
            target_y = cube_y - PICK_DISTANCE

            self.get_logger().info(
                f'Target cube: {color.upper()}'
            )

            # 1. Rotate in the initial free area.
            self.navigate_to(
                -1.5, 0.0, PICK_YAW
            )

            # 2. Move alongside the platform.
            self.navigate_to(
                -1.5, target_y, PICK_YAW
            )

            # 3. Align with the selected cube.
            self.navigate_to(
                target_x, target_y, PICK_YAW
            )

            self.stop_base()

            # 4. Reuse the verified picking sequence.
            self.pick_from_aligned_base()

            self.get_logger().info(
                f'PICK MISSION SUCCESS: {color.upper()}'
            )
    ############Alayham##############
    def move_to_observation_position(self):

            self.get_logger().info(
                'Moving to color observation position...'
            )

            self.wait_for_driver()

            self.wait_until(
                lambda: (
                    self.base_pose is not None
                    and self.base_pub.get_subscription_count() > 0
                ),
                lambda: self.base_seq,
                'Base feedback ready',
                timeout=15.0
            )

            self.go_to_start()

            self.navigate_to(
                OBSERVATION_X,
                OBSERVATION_Y,
                OBSERVATION_YAW
            )

            # Ignore anything read while the camera was still moving.
            self.color_sequence = None

            self.stop_base()

            self.get_logger().info(
                'Robot reached observation position.'
            )

def main():

    parser = argparse.ArgumentParser()
#####===========Alayham Changed here for testing observation navigation===
    parser.add_argument(
    'color',
    nargs='?',
    choices=list(CUBES)
    )
    parser.add_argument(
        '--auto',
        action='store_true',
        help='Navigate to observation position and wait for color sequence'
    )
    parser.add_argument(
        '--observe',
        action='store_true'
    )

    parser.add_argument(
        '--robot', default='robot1', choices=['robot1', 'robot2']
    )

    args = parser.parse_args()

    rclpy.init(args=[])

    node = PickMission(args.robot)

    try:

        if args.auto:
            node.move_to_observation_position()
            sequence = node.wait_for_color_sequence()

            node.get_logger().info(
                f'Pickup order: {sequence["pickup_order"]}'
            )

            node.get_logger().info(
                f'Destination order: {sequence["destination_order"]}'
            )

        elif args.observe:
            node.move_to_observation_position()

        elif args.color:
            node.pick_color(args.color)

        else:
            parser.error(
                'Specify a cube color, --observe, or --auto'
            )
        return 0

    except RuntimeError as error:

        node.get_logger().error(str(error))

        node.get_logger().error(
            f'Base pose: {node.base_pose}, '
            f'Fingers: {node.fingers}, '
            f'Forces: {node.forces}'
        )

        return 1

    except KeyboardInterrupt:

        return 130

    finally:

        if rclpy.ok():

            node.stop_base()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())