
"""Robot 1 places the cube it holds in the zone of the given color.

Run after "finish_handoff". The first time, Robot 1 reads the four zone
colors with its camera and saves them. With --use-saved it skips the scan.
At the end it drives back to the first half, ready for the next cube.
"""
import argparse
import json
import math

import cv2
import rclpy

from .handoff_mission import (CAMERA_HEIGHT, CAMERA_PITCH, CAMERA_X, CAMERA_Y, FOCAL, HandoffMission)
from .pick_cube import GRASP, HOME, PRE_GRASP
from .pick_mission import CUBES, PICK_DISTANCE

ZONE_FILE = '/tmp/youbot_zones.json'
ZONE_HEIGHT = 0.003

# (scan pose, the two zone spots seen from it)
SCANS = [
    ((1.53, 0.485, 1.56), [(1.1, 1.5), (1.7, 1.5)]),
    ((1.27, -0.312, -1.58), [(1.1, -1.5), (1.7, -1.5)]),
]

LANE_X = 1.25                       # clear of the platform corners
LANE_Y = 1.114
START = (LANE_X, LANE_Y, math.pi)   # where finish_handoff leaves Robot 1

# Between GRASP and PRE_GRASP: about 12 mm above GRASP, because after the
# handoffs the cube sits a little further out in the gripper.
PLACE = [a + 0.25 * (b - a) for a, b in zip(GRASP, PRE_GRASP)]


# Project a floor zone into the camera image from the given base pose.
def ground_pixel(pose, spot):
    """Image position of a floor zone when the robot stands at pose."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx = spot[0] - (x + c * CAMERA_X - s * CAMERA_Y)
    dy = spot[1] - (y + s * CAMERA_X + c * CAMERA_Y)
    forward = c * dx + s * dy
    left = -s * dx + c * dy
    down = CAMERA_HEIGHT - ZONE_HEIGHT

    cp, sp = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
    depth = forward * cp + down * sp
    below = down * cp - forward * sp

    return (int(320 - FOCAL * left / depth), int(240 + FOCAL * below / depth))


class DeliverCube(HandoffMission):

    # Verify that the gripper still holds the cube.
    def check_holding(self):
        self.wait_until(self.grasp_detected, lambda: self.gripper_seq, 'Cube still held', timeout=3.0)

    # Wait for a camera frame captured after the base stops.
    def fresh_image(self):
        """An image taken after the robot stopped."""
        wanted = self.image_seq + 5
        self.wait_until(
            lambda: self.image_seq >= wanted, lambda: self.image_seq,
            'Camera image', timeout=10.0, stable_samples=1
        )
        return self.image

    # Identify and save the four destination zones by color.
    def scan_zones(self):
        zones = {}
        unread = []

        for n, (pose, spots) in enumerate(SCANS, 1):
            self.navigate_to(*pose)
            image = self.fresh_image()
            preview = image.copy()

            for spot in spots:
                u, v = ground_pixel(self.base_pose, spot)
                color = self.color_at(image, (u, v))
                cv2.rectangle(preview, (u - 35, v - 35), (u + 35, v + 35), (255, 255, 255), 1)
                if color is None:
                    unread.append(spot)
                elif color.lower() in zones:
                    raise RuntimeError(f'{color} seen at two spots')
                else:
                    zones[color.lower()] = spot

            cv2.imwrite(f'/tmp/zone_scan_{n}.png', preview)

        # One spot unread: it has the one color left over.
        missing = [c for c in CUBES if c not in zones]
        if len(unread) == 1 and len(missing) == 1:
            zones[missing[0]] = unread[0]
            self.get_logger().warning(f'{missing[0]} found by elimination')

        if len(zones) != 4:
            raise RuntimeError(f'Only read {zones}; check /tmp/zone_scan_*.png')

        with open(ZONE_FILE, 'w') as file:
            json.dump(zones, file)

        return zones

    # Approach the destination zone, release the cube, and return to the lane.
    def place_at(self, spot):
        x, y = spot
        side = 1.0 if y > 0 else -1.0
        yaw = side * math.pi / 2

        # Turn in the lane, then approach the zone straight on.
        self.navigate_to(LANE_X, side * LANE_Y, yaw)
        self.navigate_to(x, side * 1.0, yaw)
        self.navigate_to(x, y - side * PICK_DISTANCE, yaw)
        self.check_holding()

        self.move_arm(PRE_GRASP, 'Above zone')
        self.check_holding()
        self.move_arm(PLACE, 'Lower cube')
        self.open_gripper()
        self.move_arm(PRE_GRASP, 'Leave cube')
        self.move_arm(HOME, 'Arm home')

        # Back away before turning, then return to the lane.
        self.navigate_to(x, side * 1.0, yaw)
        self.navigate_to(LANE_X, side * LANE_Y, yaw)

    # Drive back to the first half for the next cube.
    def return_to_first_half(self):
        self.navigate_to(LANE_X, LANE_Y, math.pi / 2)
        self.navigate_to(-1.15, LANE_Y, math.pi / 2)


# Deliver the held cube using scanned or saved zone locations.
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('zone', choices=list(CUBES), help='Destination color')
    parser.add_argument('--use-saved', action='store_true', help='Use the zone places from the last scan')
    args = parser.parse_args()

    rclpy.init()
    node = DeliverCube()

    try:
        node.wait_for_driver()
        node.wait_until(
            lambda: node.base_pose is not None and node.base_pub.get_subscription_count() > 0,
            lambda: node.base_seq, 'Base feedback ready', timeout=15.0
        )

        x, y, _ = node.base_pose
        if (math.hypot(x - START[0], y - START[1]) > 0.02 or not node.arm_at(HOME)):
            raise RuntimeError('Run finish_handoff first')
        node.check_holding()

        zones = None
        if args.use_saved:
            with open(ZONE_FILE) as file:
                zones = json.load(file)

        if zones is None:
            node.navigate_to(LANE_X, LANE_Y, math.pi / 2)
            zones = node.scan_zones()
            node.navigate_to(LANE_X, 0.0, math.pi / 2)

        node.get_logger().info(f'Zones: {zones}')
        node.place_at(zones[args.zone])
        node.get_logger().info(f'CUBE PLACED IN {args.zone.upper()} ZONE')

        node.return_to_first_half()
        node.get_logger().info('READY FOR NEXT CUBE')
        return 0

    except (RuntimeError, OSError) as error:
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
