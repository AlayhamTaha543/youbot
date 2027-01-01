"""Exchange handoff events between the two robot nodes over ROS 2."""

import time
from uuid import uuid4

import rclpy
from std_msgs.msg import String


class HandoffChannel:

    # Publish in this robot's namespace and listen to the other robot.
    def __init__(self, node, peer, transfer_id):
        self.node = node
        self.transfer_id = transfer_id
        self.publisher = node.create_publisher(String, 'handoff_status', 10)
        self.expected = None
        self.received = False
        topic = f'{peer.get_namespace()}/handoff_status'
        self.subscription = node.create_subscription(String, topic, self.status_callback, 10)

    # Accept only the event currently awaited for this transfer.
    def status_callback(self, msg):
        if msg.data == self.expected:
            self.received = True
            self.node.get_logger().info(f'Received handoff: {msg.data}')

    # Wait for the peer's subscription before publishing a handoff event.
    def send_status(self, status, timeout=5.0):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.publisher.get_subscription_count():
                payload = f'{self.transfer_id}:{status}'
                self.publisher.publish(String(data=payload))
                self.node.get_logger().info(f'Sent handoff: {payload}')
                return
            rclpy.spin_once(self.node, timeout_sec=0.02)

        raise RuntimeError(f'No handoff subscriber for {status}')

    # Gate the next motion on a matching message from the other robot.
    def wait_for_status(self, status, timeout=5.0):
        self.expected = f'{self.transfer_id}:{status}'
        self.received = False
        deadline = time.monotonic() + timeout
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.02)
                if self.received:
                    return

            raise RuntimeError(f'{self.node.get_namespace()} timed out waiting for {self.expected}')
        finally:
            self.expected = None

    # Process the peer's ROS callback before the handoff script continues.
    def send_to(self, peer, status):
        self.send_status(status)
        peer.wait_for_status(status)


# Each stage creates fresh nodes, so even repeated cubes have distinct event IDs.
def init_communication(r1, r2):
    transfer_id = uuid4().hex
    return HandoffChannel(r1, r2, transfer_id), HandoffChannel(r2, r1, transfer_id)
