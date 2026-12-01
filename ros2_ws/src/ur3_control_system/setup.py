from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur3_control_system'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='investigacionnvidia',
    maintainer_email='investigacionnvidia@todo.todo',
    description='Control y telemetria dual para UR3 en Isaac Sim',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
            'console_scripts': [
                'telemetry_streamer = ur3_control_system.ur3_telemetry_streamer:main',
                'orchestrator = ur3_control_system.ur3_orchestrator:main',
                'telemetry_streamer_isaac = ur3_control_system.ur3_telemetry_streamer_isaac:main',
                'orchestrator_isaac = ur3_control_system.ur3_orchestrator_isaac:main',
                'joint_controller = ur3_control_system.ur3_joint_controller:main',
                'ik_node = ur3_control_system.ur3_ik_node:main',
                'orchestrator_ik = ur3_control_system.ur3_orchestrator_ik:main',
                'routine_pick = ur3_control_system.ur3_routine_pick:main',
            ],
        },
)
