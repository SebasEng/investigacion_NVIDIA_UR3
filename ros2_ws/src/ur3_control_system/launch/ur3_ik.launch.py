from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Controlador de articulaciones (conecta a Isaac Sim)
    joint_controller_node = Node(
        package='ur3_control_system',
        executable='joint_controller',
        name='joint_controller',
        output='log'
    )

    # 2. Solver de Cinemática Inversa Analítica
    ik_node = Node(
        package='ur3_control_system',
        executable='ik_node',
        name='ik_node',
        output='screen'
    )

    # 3. Orquestador de metas cartesianas (X, Y, Z + quat fijo)
    orchestrator_ik_node = Node(
        package='ur3_control_system',
        executable='orchestrator_ik',
        name='orchestrator_ik',
        output='screen'
    )

    return LaunchDescription([
        joint_controller_node,
        ik_node,
        orchestrator_ik_node
    ])
