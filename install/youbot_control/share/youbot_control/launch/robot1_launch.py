import os

from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():

    package_dir = get_package_share_directory(
        'youbot_control'
    )

    robot_description = os.path.join(
        package_dir,
        'resource',
        'youbot.urdf'
    )

    drivers = [
        WebotsController(
            robot_name=name,
            namespace=name,
            parameters=[{'robot_description': robot_description}]
        )
        for name in ('robot1', 'robot2')
    ]

    return LaunchDescription(drivers)
