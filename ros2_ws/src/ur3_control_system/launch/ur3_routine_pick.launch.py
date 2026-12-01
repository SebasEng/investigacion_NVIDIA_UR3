from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Controlador articular puente con Isaac Sim
        Node(
            package='ur3_control_system',
            executable='joint_controller',
            name='joint_controller',
            output='screen'
        ),
        
        # 2. Solver cinemático inverso
        Node(
            package='ur3_control_system',
            executable='ik_node',
            name='ik_node',
            output='screen'
        ),
        
        # 3. Orquestador secuencial de agarre
        Node(
            package='ur3_control_system',
            executable='routine_pick',
            name='routine_pick',
            output='screen'
        ),
    ])
