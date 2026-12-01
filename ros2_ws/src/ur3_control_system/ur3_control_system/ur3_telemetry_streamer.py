#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import numpy as np
import math

SAMPLING_HZ = 50.0

class UR3TelemetryStreamer(Node):
    def __init__(self):
        super().__init__('ur3_telemetry_streamer')
        
        self.sub_joints = self.create_subscription(
            JointState, 
            '/joint_states', 
            self.joints_cb, 
            10
        )
        
        self.timer = self.create_timer(1.0 / SAMPLING_HZ, self.timer_cb)
        
        self.latest_joints = None
        self.start_time = None
        self.last_sample_time = None

    def joints_cb(self, msg: JointState):
        self.latest_joints = msg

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
        # D-H estándar UR3 referenciado a la brida de wrist_3_link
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

        # 1. Cuaternión unitario [qw, qx, qy, qz]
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

        # 2. Vector de rotación Axis-Angle UR [rx, ry, rz]
        angle = math.acos(np.clip((trace - 1.0) / 2.0, -1.0, 1.0))
        if abs(angle) < 1e-6:
            rx, ry, rz = 0.0, 0.0, 0.0
        else:
            k = angle / (2.0 * math.sin(angle))
            rx = (R[2, 1] - R[1, 2]) * k
            ry = (R[0, 2] - R[2, 0]) * k
            rz = (R[1, 0] - R[0, 1]) * k

        return x, y, z, rx, ry, rz, qw, qx, qy, qz

    def timer_cb(self):
        if self.latest_joints is None or len(self.latest_joints.position) < 6:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        if self.start_time is None:
            self.start_time = now
            self.last_sample_time = now
            print("=" * 180)
            print(f"{'Time':^8} | {'dt(ms)':^6} | {'J1(°)':^6} {'J2(°)':^6} {'J3(°)':^6} {'J4(°)':^6} {'J5(°)':^6} {'J6(°)':^6} | {'X_w3':^7} {'Y_w3':^7} {'Z_w3':^7} | {'Rx(rad)':^7} {'Ry(rad)':^7} {'Rz(rad)':^7} | {'qw':^6} {'qx':^6} {'qy':^6} {'qz':^6}")
            print("=" * 180)

        dt_ms = (now - self.last_sample_time) * 1000.0
        self.last_sample_time = now
        t_rel = now - self.start_time

        q_rad = self.latest_joints.position[:6]
        q_deg = [math.degrees(val) for val in q_rad]
        x, y, z, rx, ry, rz, qw, qx, qy, qz = self.forward_kinematics_wrist3(q_rad)

        print(
            f"{t_rel:7.3f}s | {dt_ms:5.1f}  | "
            f"{q_deg[0]:5.1f}°{q_deg[1]:5.1f}°{q_deg[2]:5.1f}°{q_deg[3]:5.1f}°{q_deg[4]:5.1f}°{q_deg[5]:5.1f}° | "
            f"{x:7.1f} {y:7.1f} {z:7.1f} | "
            f"{rx:7.3f} {ry:7.3f} {rz:7.3f} | "
            f"{qw:6.3f} {qx:6.3f} {qy:6.3f} {qz:6.3f}"
        )

def main(args=None):
    rclpy.init(args=args)
    node = UR3TelemetryStreamer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
