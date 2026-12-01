import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Controlador de articulaciones (puente hacia Isaac Sim)
        Node(
            package='ur3_control_system',
            executable='joint_controller',
            name='joint_controller',
            output='screen'
        ),
        
        # 2. Solver de cinemática inversa analítica
        Node(
            package='ur3_control_system',
            executable='ik_node',
            name='ik_node',
            output='screen'
        ),
        
        # 3. Planificador de trayectoria con seguridad anti-piso
        Node(
            package='ur3_control_system',
            executable='trajectory_planner',
            name='trajectory_planner',
            output='screen'
        ),
    ])
