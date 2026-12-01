#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import math

class UR3SingleReader(Node):
    def __init__(self):
        super().__init__('ur3_single_reader')
        self.sub = self.create_subscription(JointState, '/joint_states', self.callback, 10)
        self.captured = False

    def dh_transform(self, a, alpha, d, theta):
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        return np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0.0,      sa,       ca,      d],
            [0.0,     0.0,      0.0,    1.0]
        ])

    def forward_kinematics_wrist3(self, q):
        dh_params = [
            (0.0,       math.pi / 2.0,  0.1519,   q[0]),
            (-0.24365,  0.0,            0.0,      q[1]),
            (-0.21325,  0.0,            0.0,      q[2]),
            (0.0,       math.pi / 2.0,  0.11235,  q[3]),
            (0.0,      -math.pi / 2.0,  0.08535,  q[4]),
            (0.0,       0.0,            0.0819,   q[5])
        ]

        T = np.eye(4)
        for a, alpha, d, theta in dh_params:
            T = T @ self.dh_transform(a, alpha, d, theta)

        x, y, z = T[0, 3] * 1000.0, T[1, 3] * 1000.0, T[2, 3] * 1000.0
        R = T[:3, :3]

        # 1. Cuaternión (w, x, y, z)
        trace = np.trace(R)
        if trace > 0.0:
            s = 0.5 / math.sqrt(trace + 1.0)
            qw = 0.25 / s
            qx = (R[2, 1] - R[1, 2]) * s
            qy = (R[0, 2] - R[2, 0]) * s
            qz = (R[1, 0] - R[0, 1]) * s
        else:
            if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
                s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
                qw = (R[2, 1] - R[1, 2]) / s
                qx = 0.25 * s
                qy = (R[0, 1] + R[1, 0]) / s
                qz = (R[0, 2] + R[2, 0]) / s
            elif R[1, 1] > R[2, 2]:
                s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
                qw = (R[0, 2] - R[2, 0]) / s
                qx = (R[0, 1] + R[1, 0]) / s
                qy = 0.25 * s
                qz = (R[1, 2] + R[2, 1]) / s
            else:
                s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
                qw = (R[1, 0] - R[0, 1]) / s
                qx = (R[0, 2] + R[2, 0]) / s
                qy = (R[1, 2] + R[2, 1]) / s
                qz = 0.25 * s

        # 2. Vector de Rotación UR (Axis-Angle: rx, ry, rz en radianes)
        angle = math.acos(np.clip((trace - 1.0) / 2.0, -1.0, 1.0))
        if abs(angle) < 1e-6:
            rx, ry, rz = 0.0, 0.0, 0.0
        else:
            k = angle / (2.0 * math.sin(angle))
            rx = (R[2, 1] - R[1, 2]) * k
            ry = (R[0, 2] - R[2, 0]) * k
            rz = (R[1, 0] - R[0, 1]) * k

        return x, y, z, rx, ry, rz, qw, qx, qy, qz

    def callback(self, msg: JointState):
        if len(msg.position) < 6 or self.captured:
            return

        self.captured = True
        q_rad = list(msg.position[:6])
        q_deg = [math.degrees(val) for val in q_rad]
        
        x, y, z, rx, ry, rz, qw, qx, qy, qz = self.forward_kinematics_wrist3(q_rad)

        print("\n" + "=" * 175)
        print(f"{'J1(°)':^7} {'J2(°)':^7} {'J3(°)':^7} {'J4(°)':^7} {'J5(°)':^7} {'J6(°)':^7} | {'X_w3':^8} {'Y_w3':^8} {'Z_w3':^8} | {'Rx(rad)':^8} {'Ry(rad)':^8} {'Rz(rad)':^8} | {'qw':^7} {'qx':^7} {'qy':^7} {'qz':^7}")
        print("=" * 175)
        print(
            f"{q_deg[0]:6.1f}° {q_deg[1]:6.1f}° {q_deg[2]:6.1f}° {q_deg[3]:6.1f}° {q_deg[4]:6.1f}° {q_deg[5]:6.1f}° | "
            f"{x:7.1f}  {y:7.1f}  {z:7.1f} | "
            f"{rx:8.3f} {ry:8.3f} {rz:8.3f} | "
            f"{qw:7.3f} {qx:7.3f} {qy:7.3f} {qz:7.3f}"
        )
        print("=" * 175 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = UR3SingleReader()
    while rclpy.ok() and not node.captured:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
