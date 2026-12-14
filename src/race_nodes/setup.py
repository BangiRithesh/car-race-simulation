from setuptools import find_packages, setup

package_name = 'race_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 Learner',
    maintainer_email='user@example.com',
    description='Pure logic and ROS 2 runtime nodes for the Gazebo Car Race.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_relay = race_nodes.pose_relay:main',
            'ai_driver = race_nodes.ai_driver:main',
            'cmd_vel_gate = race_nodes.cmd_vel_gate:main',
            'race_manager = race_nodes.race_manager:main',
            'race_hud = race_nodes.race_hud:main',
            'teleop_car = race_nodes.teleop_car:main',
        ],
    },
)
