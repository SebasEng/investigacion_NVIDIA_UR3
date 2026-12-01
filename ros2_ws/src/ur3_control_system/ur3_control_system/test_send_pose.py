#!/usr/bin/env python3
import sys
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]

class UR3SingleCommander(Node):
    def __init__(self):
        super().__init__('ur3_single_commander')
        self.pub = self.create_publisher(JointState, '/joint_command', 10)

    def send_pose(self, angles_deg):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [math.radians(float(a)) for a in angles_deg]

        # Enviar múltiples ráfagas breves para garantizar recepción en el Action Graph
        for _ in range(5):
            self.pub.publish(msg)
            time.sleep(0.02)

        print(f">> Pose enviada a Isaac Sim: {[round(float(a), 2) for a in angles_deg]}°")

def parse_input():
    # Opción A: Pasar ángulos directamente como argumentos por terminal
    if len(sys.argv) == 7:
        try:
            return [float(x) for x in sys.argv[1:7]]
        except ValueError:
            pass

    # Opción B: Prompt interactivo por consola si no se pasaron argumentos
    while True:
        try:
            raw = input("Introduce 6 ángulos en grados (q1, q2, q3, q4, q5, q6): ")
            vals = [float(x.strip()) for x in raw.split(",")]
            if len(vals) == 6:
                return vals
            print("Error: Se requieren exactamente 6 valores.")
        except (ValueError, KeyboardInterrupt):
            print("\nOperación cancelada.")
            sys.exit(0)

def main(args=None):
    angles = parse_input()
    
    rclpy.init(args=args)
    node = UR3SingleCommander()
    node.send_pose(angles)
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
