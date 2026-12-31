import argparse
import math
import time

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64, Float64MultiArray
from sensor_msgs.msg import JointState


HOME = [0.0, 0.0, 0.0, 0.0, 0.0]
PRE_GRASP = [0.0, -0.5675, -1.8671, -0.7070, 0.0]
GRASP = [0.0, -0.8546, -1.8748, -0.4122, 0.0]
ARM_NAMES = ['arm1', 'arm2', 'arm3', 'arm4', 'arm5']
FINGER_NAMES = ['finger::left', 'finger::right']

class CubePicker(Node):

    # Set up the arm and gripper command and feedback topics.
    def __init__(self, robot='robot1'):
        super().__init__('cube_picker', namespace=robot)

        self.arm_pub = self.create_publisher(Float64MultiArray, f'/{robot}/arm_cmd', 10)
        self.arm_sub = self.create_subscription(JointState, f'/{robot}/joint_states', self.arm_callback, 10)
        
        self.gripper_pub = self.create_publisher(Float64, f'/{robot}/gripper_cmd', 10)
        self.gripper_sub = self.create_subscription(JointState, f'/{robot}/gripper_forces', self.gripper_callback, 10)

        self.arm = None
        self.fingers = None
        self.forces = None
        self.arm_seq = 0
        self.gripper_seq = 0

    # Extract finite joint values in the requested name order.
    def extract(self, msg, values, names):

        if len(msg.name) != len(values):
            return None

        data = dict(zip(msg.name, values))
        if not all(name in data for name in names):
            return None

        result = [data[name] for name in names]
        if not all(math.isfinite(v) for v in result):
            return None

        return result

    # Store valid arm positions and advance the arm feedback counter.
    def arm_callback(self, msg):

        positions = self.extract(msg, msg.position, ARM_NAMES)
        if positions is not None:
            self.arm = positions
            self.arm_seq += 1

    # Store valid finger positions and forces and advance the feedback counter.
    def gripper_callback(self, msg):

        forces = self.extract(msg, msg.effort, FINGER_NAMES)
        positions = self.extract(msg, msg.position, FINGER_NAMES)
        if positions is not None and forces is not None:
            self.fingers = positions
            self.forces = forces
            self.gripper_seq += 1

    # Wait for the condition to hold across consecutive fresh feedback samples.
    def wait_until(self, condition, sequence, description, timeout=40.0, stable_samples=3):

        deadline = time.monotonic() + timeout
        last_seq = sequence()
        stable = 0

        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

            current_seq = sequence()
            if current_seq == last_seq:
                continue

            last_seq = current_seq

            if condition():
                stable += 1
            else:
                stable = 0

            if stable >= stable_samples:
                self.get_logger().info(f'{description}: PASS')
                return

        raise RuntimeError(f'{description}: TIMEOUT')

    # Check whether all arm joints are within tolerance of the target.
    def arm_at(self, target):

        return self.arm is not None and all(abs(a - b) <= 0.005 for a, b in zip(self.arm, target))

    # Wait for command subscribers and valid arm and gripper feedback.
    def wait_for_driver(self):

        deadline = time.monotonic() + 15.0

        while rclpy.ok() and time.monotonic() < deadline:

            rclpy.spin_once(self, timeout_sec=0.1)

            if (
                self.arm_pub.get_subscription_count() > 0
                and self.gripper_pub.get_subscription_count() > 0
                and self.arm is not None
                and self.fingers is not None
            ):
                return

        raise RuntimeError('Driver not available')

    # Command an arm pose and wait for measured convergence.
    def move_arm(self, target, description):

        msg = Float64MultiArray()
        msg.data = list(target)

        self.arm_pub.publish(msg)

        self.wait_until(lambda: self.arm_at(target), lambda: self.arm_seq, description)

    # Command the gripper to open and verify both finger positions.
    def open_gripper(self):

        msg = Float64()
        msg.data = 0.05

        self.gripper_pub.publish(msg)

        self.wait_until(
            lambda: self.fingers is not None
            and all(abs(p - 0.025) <= 0.0005 for p in self.fingers),
            lambda: self.gripper_seq,
            'Open gripper'
        )

    # Use finger gap, position, and force to confirm a cube is held.
    def grasp_detected(self):

        if self.fingers is None or self.forces is None:
            return False

        gap = 0.021 + sum(self.fingers)

        return (
            0.036 <= gap <= 0.044
            and all(-0.0005 <= p <= 0.0255 for p in self.fingers)
            and all(abs(f) >= 1.0 for f in self.forces)
        )

    # Close the gripper and wait for stable grasp feedback.
    def close_gripper(self):

        msg = Float64()
        msg.data = 0.0

        self.gripper_pub.publish(msg)

        self.wait_until(
            self.grasp_detected, lambda: self.gripper_seq,
            'Grasp feedback', timeout=15.0,
            stable_samples=8
        )

    # Pick and lift a cube from an aligned base, checking grip during the lift.
    def pick_from_aligned_base(self):

        self.wait_for_driver()

        if not self.arm_at(HOME):
            raise RuntimeError('Arm must start at HOME position')

        self.open_gripper()
        self.move_arm(PRE_GRASP, 'Pre-grasp')
        self.move_arm(GRASP, 'Approach')
        self.close_gripper()

        for i in range(1, 6):
            fraction = i / 5.0
            target = [start + fraction * (end - start) for start, end in zip(GRASP, PRE_GRASP)]
            self.move_arm(target, f'Lift step {i}/5')

            self.wait_until(
                self.grasp_detected,
                lambda: self.gripper_seq,
                f'Grasp retained {i}/5',
                timeout=3.0
            )

        self.wait_until(
            self.grasp_detected, lambda: self.gripper_seq,
            'Grasp retained after lift', timeout=10.0
        )

        self.get_logger().info('PICK SEQUENCE SUCCESS')


# Run the stationary cube pick for the selected robot.
def main():

    parser = argparse.ArgumentParser()
    parser.add_argument('--robot', default='robot1', choices=['robot1', 'robot2'])
    args = parser.parse_args()

    rclpy.init()

    node = CubePicker(args.robot)

    try:
        node.pick_from_aligned_base()
        return 0

    except RuntimeError as error:

        node.get_logger().error(str(error))
        node.get_logger().error(f'Arm: {node.arm}, ' f'Fingers: {node.fingers}, ' f'Forces: {node.forces}')

        return 1

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

