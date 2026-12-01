#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
from datetime import datetime

class UR3VisualMonitor(Node):
    def __init__(self):
        super().__init__('ur3_visual_monitor')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.callback,
            10
        )
        self.start_time = None

    def callback(self, msg: JointState):
        total_seconds = msg.header.stamp.sec + (msg.header.stamp.nanosec * 1e-9)
        if self.start_time is None:
            self.start_time = total_seconds
        
        tiempo_relativo = total_seconds - self.start_time
        hora_legible = datetime.fromtimestamp(msg.header.stamp.sec).strftime('%H:%M:%S')

        print("\033[H\033[J", end="")
        
        print("╔════════════════════════════════════════════════════════════════════════════════════╗")
        print("║                     MONITOR DE TELEMETRÍA EN TIEMPO REAL - UR3                     ║")
        print("╠════════════════════════════════════════════════════════════════════════════════════╣")
        print(f"║ Reloj: {hora_legible}.{int(msg.header.stamp.nanosec / 1e6):03d} | Cronómetro: {tiempo_relativo:8.3f} s | Frame: {msg.header.frame_id:<12} ║")
        print("╠═════════════════════╦══════════════╦══════════════╦════════════════╦═══════════════╣")
        print("║ ARTICULACIÓN        ║  POS (rad)   ║  POS (grados)║   VEL (rad/s)  ║   VEL (RPM)   ║")
        print("╠═════════════════════╬══════════════╬══════════════╬════════════════╬═══════════════╣")

        for i, name in enumerate(msg.name):
            pos_rad = msg.position[i] if len(msg.position) > i else 0.0
            pos_deg = math.degrees(pos_rad)
            vel_rad_s = msg.velocity[i] if len(msg.velocity) > i else 0.0
            vel_rpm = (vel_rad_s * 60.0) / (2.0 * math.pi)

            print(f"║ {name:<19} ║ {pos_rad:12.4f} ║ {pos_deg:11.2f}° ║ {vel_rad_s:14.4f} ║ {vel_rpm:12.2f} ║")

        print("╚═════════════════════╩══════════════╩══════════════╩════════════════╩═══════════════╝")
        print(" [Ctrl + C] para salir del monitor.")

def main(args=None):
    rclpy.init(args=args)
    node = UR3VisualMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
