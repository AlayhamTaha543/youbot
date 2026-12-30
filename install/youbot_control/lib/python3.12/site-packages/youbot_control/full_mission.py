# robotictreehashset
"""Deliver all four cubes. Needs the launch file and color_reader running.

The tiles are read once. The zones are scanned with the first cube only.
"""
import subprocess

import rclpy

from .pick_mission import PickMission


def read_tiles():
    rclpy.init()
    node = PickMission()
    try:
        node.move_to_observation_position()
        return node.wait_for_color_sequence()
    finally:
        node.stop_base()
        node.destroy_node()
        rclpy.shutdown()


def run(*command):
    """Run one stage and stop the mission if it fails."""
    print(f'=== {" ".join(command)} ===', flush=True)
    result = subprocess.run(['ros2', 'run', 'youbot_control', *command])
    if result.returncode != 0:
        raise RuntimeError(f'{command[0]} failed')


def main():
    try:
        sequence = read_tiles()
        orders = zip(
            sequence['pickup_order'], sequence['destination_order']
        )

        for number, (cube, zone) in enumerate(orders, 1):
            print(f'CUBE {number}/4: {cube} -> {zone} zone', flush=True)
            run('handoff_mission', cube)
            run('handoff_r1_r2', '--cross')
            run('handoff_r2_r1')
            run('finish_handoff')
            saved = [] if number == 1 else ['--use-saved']
            run('deliver_cube', zone, *saved)

        print('MISSION SUCCESS', flush=True)
        return 0

    except RuntimeError as error:
        print(error, flush=True)
        return 1

    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())