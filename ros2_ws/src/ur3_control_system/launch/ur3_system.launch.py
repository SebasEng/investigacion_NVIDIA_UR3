from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

def generate_launch_description():
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='dh',
        description='Modo de operacion: "dh" o "isaac"'
    )

    mode = LaunchConfiguration('mode')

    # El joint_controller corre sin ensuciar la salida principal (output='log')
    joint_controller_node = Node(
        package='ur3_control_system',
        executable='joint_controller',
        name='joint_controller',
        output='log'
    )

    # --- MODO D-H ---
    streamer_dh_node = Node(
        package='ur3_control_system',
        executable='telemetry_streamer',
        name='telemetry_streamer',
        output='screen',
        condition=IfCondition(PythonExpression(["'", mode, "' == 'dh'"]))
    )
    orchestrator_dh_node = Node(
        package='ur3_control_system',
        executable='orchestrator',
        name='orchestrator',
        output='log',
        condition=IfCondition(PythonExpression(["'", mode, "' == 'dh'"]))
    )

    # --- MODO ISAAC SIM ---
    streamer_isaac_node = Node(
        package='ur3_control_system',
        executable='telemetry_streamer_isaac',
        name='telemetry_streamer_isaac',
        output='screen',
        condition=IfCondition(PythonExpression(["'", mode, "' == 'isaac'"]))
    )
    orchestrator_isaac_node = Node(
        package='ur3_control_system',
        executable='orchestrator_isaac',
        name='orchestrator_isaac',
        output='log',
        condition=IfCondition(PythonExpression(["'", mode, "' == 'isaac'"]))
    )

    return LaunchDescription([
        mode_arg,
        joint_controller_node,
        streamer_dh_node,
        orchestrator_dh_node,
        streamer_isaac_node,
        orchestrator_isaac_node
    ])
