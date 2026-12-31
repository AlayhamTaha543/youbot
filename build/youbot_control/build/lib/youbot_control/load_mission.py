
import argparse
import math

import rclpy

from .pick_cube import HOME
from .pick_mission import CUBES, PICK_DISTANCE, PICK_YAW, PickMission


# One slot per cube along the plate, far to near: (hover pose, release pose).
# Computed with the verified TCP forward kinematics.
PLATE_SLOTS = [
    ([0.0, 1.0163, 0.0, 1.298, 0.0], [0.0, 1.2295, 0.0, 1.2598, 0.0]),
    ([0.0, 0.896, 0.0, 1.642, 0.0], [0.0, 1.1388, 0.0, 1.6029, 0.0]),
    ([0.0, 0.6799, 0.28, 1.78, 0.0], [0.0, 1.0015, 0.203, 1.78, 0.0]),
    ([0.0, 0.3966, 0.7016, 1.78, 0.0], [0.0, 0.6979, 0.7778, 1.6659, 0.0]),
]

# Back of the robot faces the platform (platform edge is at x = -0.75).
STAGE_X = -1.10
STAGE_Y = 0.0
STAGE_YAW = math.pi


class LoadMission(PickMission):

    # Verify that gripper feedback still indicates a held cube.
    def check_holding(self):
        self.wait_until(self.grasp_detected, lambda: self.gripper_seq, 'Cube still held', timeout=3.0)

    # Place the held cube in the selected plate slot.
    def place_on_plate(self, slot):
        hover, release = PLATE_SLOTS[slot]

        self.move_arm(HOME, 'Carry to home')
        self.check_holding()
        self.move_arm(hover, 'Above plate slot')
        self.check_holding()
        self.move_arm(release, 'Lower to plate')
        self.open_gripper()
        self.move_arm(hover, 'Leave slot')
        self.move_arm(HOME, 'Arm home')

    # Pick cubes in color order and load them onto the plate.
    def load_cubes(self, colors):
        target_y = CUBES[colors[0]][1] - PICK_DISTANCE

        self.navigate_to(-1.5, 0.0, PICK_YAW)
        self.navigate_to(-1.5, target_y, PICK_YAW)

        for slot, color in enumerate(colors):
            self.get_logger().info(f'Loading {color.upper()} into slot {slot + 1}')
            self.navigate_to(CUBES[color][0], target_y, PICK_YAW)
            self.pick_from_aligned_base()
            self.place_on_plate(slot)

        self.navigate_to(-1.5, target_y, PICK_YAW)

    # Drive the loaded robot to its staging pose beside the platform.
    def drive_to_stage(self):
        self.navigate_to(-1.5, STAGE_Y, PICK_YAW)
        self.navigate_to(-1.5, STAGE_Y, STAGE_YAW)
        self.navigate_to(STAGE_X, STAGE_Y, STAGE_YAW)
        self.get_logger().info('Arrived at stage with cubes loaded.')


# Load the requested or camera-selected cubes and stage the robot.
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('colors', nargs='*', help='Test colors; leave empty to use the camera sequence')
    args = parser.parse_args()

    if (len(args.colors) > len(PLATE_SLOTS)
            or len(set(args.colors)) != len(args.colors)
            or not set(args.colors) <= set(CUBES)):
        parser.error(f'Use different colors from: {", ".join(CUBES)}')

    rclpy.init(args=[])
    node = LoadMission()

    try:
        # Also waits for the driver and checks the start position and arm.
        node.move_to_observation_position()

        colors = args.colors
        if not colors:
            colors = node.wait_for_color_sequence()['pickup_order']

        node.load_cubes(colors)
        node.drive_to_stage()
        return 0

    except RuntimeError as error:
        node.get_logger().error(str(error))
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
