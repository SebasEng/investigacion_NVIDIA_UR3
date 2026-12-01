#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

class UR3StreamTable(Node):
    def __init__(self):
        super().__init__('ur3_stream_table')
        
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.callback,
            10
        )
        self.start_time = None
        self.last_print_time = 0.0
        self.header_printed = False
        
        # Intervalo de refresco visual en segundos (0.2s = 5 filas por segundo)
        self.print_interval = 0.2

    def print_header(self):
        print("=" * 115)
        print(f"{'Time (s)':^10} | {'J1 (deg)':^14} | {'J2 (deg)':^14} | {'J3 (deg)':^14} | {'J4 (deg)':^14} | {'J5 (deg)':^14} | {'J6 (deg)':^14}")
        print(f"{'':^10} | {'pan':^14} | {'lift':^14} | {'elbow':^14} | {'wrist_1':^14} | {'wrist_2':^14} | {'wrist_3':^14}")
        print("=" * 115)

    def callback(self, msg: JointState):
        total_seconds = msg.header.stamp.sec + (msg.header.stamp.nanosec * 1e-9)
        
        if self.start_time is None:
            self.start_time = total_seconds
            self.print_header()
            self.header_printed = True

        t_relativo = total_seconds - self.start_time

        # Controlar la tasa de muestreo en pantalla para mantener legibilidad
        if (t_relativo - self.last_print_time) < self.print_interval:
            return

        self.last_print_time = t_relativo

        # Convertir radianes a grados
        deg_positions = [math.degrees(p) for p in msg.position]
        
        # Rellenar en caso de que falte alguna junta
        while len(deg_positions) < 6:
            deg_positions.append(0.0)

        # Imprimir una única fila continua
        print(
            f"{t_relativo:8.2f} s | "
            f"{deg_positions[0]:12.2f}° | "
            f"{deg_positions[1]:12.2f}° | "
            f"{deg_positions[2]:12.2f}° | "
            f"{deg_positions[3]:12.2f}° | "
            f"{deg_positions[4]:12.2f}° | "
            f"{deg_positions[5]:12.2f}°"
        )

def main(args=None):
    rclpy.init(args=args)
    node = UR3StreamTable()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n>> Streaming finalizado.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
