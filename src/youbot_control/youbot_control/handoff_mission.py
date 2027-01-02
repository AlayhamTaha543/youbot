import argparse
import math

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image

from .color_reader.color_detector import ColorDetector
from .pick_cube import HOME
from .pick_mission import PICK_DISTANCE, PICK_YAW, PickMission


# Places where the cubes stand. Which color is where comes from the camera.
CUBE_SPOTS = [(-2.08, 1.5), (-1.72, 1.5), (-1.36, 1.5), (-1.0, 1.5)]

# From this pose all four cubes are in one camera image.
SCAN_POSE = (-1.40, 0.55, PICK_YAW)

# Camera mounting on robot1, taken from the world file.
CAMERA_X, CAMERA_Y, CAMERA_HEIGHT = 0.246, 0.144, 1.232
CAMERA_PITCH = 1.047
FOCAL = 320 / math.tan(0.7854 / 2)

# Beside the platform (its edge is at x = -0.75), on the way to Robot 2.
HANDOFF_POSE = (-1.15, 1.114, 0.0)


# Project a cube spot into the camera image at the scan pose.
def cube_pixel(spot):
    """Image position of a cube when the robot stands at SCAN_POSE."""
    forward = spot[1] - SCAN_POSE[1] - CAMERA_X
    left = (SCAN_POSE[0] - CAMERA_Y) - spot[0]
    down = CAMERA_HEIGHT - 0.04

    c, s = math.cos(CAMERA_PITCH), math.sin(CAMERA_PITCH)
    depth = forward * c + down * s
    below = down * c - forward * s

    return (int(320 - FOCAL * left / depth), int(240 + FOCAL * below / depth))


class HandoffMission(PickMission):

    # Set up the color detector and camera frame state.
    def __init__(self):
        super().__init__()
        self.image = None
        self.image_seq = 0
        self.detector = ColorDetector()

    # Store the latest camera frame in BGR and advance its counter.
    def image_callback(self, msg):
        data = np.frombuffer(msg.data, dtype=np.uint8)
        # Webots publishes BGRA; drop the alpha channel.
        self.image = data.reshape(msg.height, msg.width, 4)[:, :, :3].copy()
        self.image_seq += 1

    def fresh_image(self):
        """Capture a frame after the base has stopped at a scan pose."""
        wanted = self.image_seq + 5
        subscription = self.create_subscription(
            Image, '/robot1/robot1/color_camera/image_color', self.image_callback, 10
        )
        try:
            self.wait_until(
                lambda: self.image_seq >= wanted, lambda: self.image_seq,
                'Camera image', timeout=10.0, stable_samples=1
            )
            return self.image
        finally:
            self.destroy_subscription(subscription)

    # Classify the color of saturated pixels near the projected spot.
    def color_at(self, image, pixel):
        u, v = pixel
        roi = image[max(v - 35, 0):v + 35, max(u - 35, 0):u + 35]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # Keep only strongly colored pixels, which removes the floor.
        cube = roi[(hsv[:, :, 1] > 180) & (hsv[:, :, 2] > 150)]

        if len(cube) < 40:
            return None

        blue, green, red = np.median(cube, axis=0)
        return self.detector.classify_color(np.array([red, green, blue]))

    # Scan the cube spots and return the location of the requested color.
    def find_cube(self, color):
        self.navigate_to(*SCAN_POSE)
        image = self.fresh_image()
        seen = {}
        preview = image.copy()

        for spot in CUBE_SPOTS:
            u, v = cube_pixel(spot)
            found = self.color_at(image, (u, v))
            cv2.rectangle(preview, (u - 35, v - 35), (u + 35, v + 35), (255, 255, 255), 1)
            if found:
                seen[found.lower()] = spot

        cv2.imwrite('/tmp/cube_scan.png', preview)
        self.get_logger().info(f'Cubes seen by camera: {seen}')

        # One color missed: its cube is at the one spot left over.
        if color not in seen and len(seen) == 3:
            left = [s for s in CUBE_SPOTS if s not in seen.values()]
            seen[color] = left[0]
            self.get_logger().warning(f'{color.upper()} found by elimination')

        if color not in seen:
            raise RuntimeError(f'{color.upper()} cube not seen; check /tmp/cube_scan.png')

        return seen[color]

    # Align with the cube at the given spot and pick it up.
    def pick_at(self, spot):
        line_y = spot[1] - PICK_DISTANCE
        self.navigate_to(spot[0], line_y, PICK_YAW)
        self.pick_from_aligned_base()

    # Back away with the cube and carry it to the handoff staging pose.
    def carry_to_platform(self, spot):
        # Arm up first, so it stays above the platform edge.
        self.move_arm(HOME, 'Carry to home')
        # Back away from the other cubes before turning.
        self.navigate_to(spot[0], 1.0, PICK_YAW)
        self.navigate_to(*HANDOFF_POSE)

        self.wait_until(
            self.grasp_detected, lambda: self.gripper_seq,
            'Cube still held at platform', timeout=3.0
        )


# Find and pick the requested cube, then stage it for handoff.
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('color', nargs='?', help='Cube to hand over; leave empty to read the tiles')
    args = parser.parse_args()

    rclpy.init()
    node = HandoffMission()

    try:
        color = args.color
        if color:
            node.wait_for_driver()
            node.wait_until(
                lambda: node.base_pose is not None and node.base_pub.get_subscription_count() > 0,
                lambda: node.base_seq, 'Base feedback ready', timeout=15.0
            )
        else:
            node.move_to_observation_position()
            color = node.wait_for_color_sequence()['pickup_order'][0]
        node.get_logger().info(f'Cube to hand over: {color.upper()}')

        if not args.color:
            node.go_to_start()
        else:
            # Drive straight to the scan pose; only safe in the first half.
            if node.base_pose[0] > -1.10:
                raise RuntimeError('Robot 1 must be left of x = -1.10')
            if not node.arm_at(HOME):
                node.move_arm(HOME, 'Arm home')
        spot = node.find_cube(color)
        node.pick_at(spot)
        node.carry_to_platform(spot)

        node.get_logger().info('READY FOR HANDOFF')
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
