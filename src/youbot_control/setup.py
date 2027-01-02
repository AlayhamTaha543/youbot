from setuptools import find_packages, setup


package_name = 'youbot_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/youbot_control']),
        ('share/youbot_control', ['package.xml']),
        ('share/youbot_control/launch', ['launch/robot1_launch.py']),
        ('share/youbot_control/resource', ['resource/youbot.urdf']),
    ],
    install_requires=['setuptools'],
    entry_points={
        'console_scripts': [
            'color_reader = youbot_control.color_reader.color_reader_node:main',
            'deliver_cube = youbot_control.deliver_cube:main',
            'finish_handoff = youbot_control.finish_handoff:main',
            'full_mission = youbot_control.full_mission:main',
            'handoff_mission = youbot_control.handoff_mission:main',
            'handoff_r1_r2 = youbot_control.handoff_r1_r2:main',
            'handoff_r2_r1 = youbot_control.handoff_r2_r1:main',
            'load_mission = youbot_control.load_mission:main',
            'pick_cube = youbot_control.pick_cube:main',
            'pick_mission = youbot_control.pick_mission:main',
        ],
    },
)
