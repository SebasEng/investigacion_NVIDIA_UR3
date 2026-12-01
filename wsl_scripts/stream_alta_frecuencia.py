#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

SAMPLING_RATE_HZ = 50.0  # Frecuencia de muestreo (50 Hz = cada 20 ms)

class UR3HighSpeedStream(Node):
    def __init__(self):
        super().__init__('ur3_high_speed_stream')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.callback,
            10
        )
        self.start_time = None
        self.last_print_time = -1.0
        self.print_interval = (1.0 / SAMPLING_RATE_HZ) if SAMPLING_RATE_HZ > 0 else 0.0

    def print_header(self):
        print("=" * 148)
        print(f"{'Time (s)':^9} | {'J1 Pos/Vel':^20} | {'J2 Pos/Vel':^20} | {'J3 Pos/Vel':^20} | {'J4 Pos/Vel':^20} | {'J5 Pos/Vel':^20} | {'J6 Pos/Vel':^20}")
        print(f"{'':^9} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20}")
        print("=" * 148)

    def callback(self, msg: JointState):
        total_seconds = msg.header.stamp.sec + (msg.header.stamp.nanosec * 1e-9)

        if self.start_time is None:
            self.start_time = total_seconds
            self.print_header()

        t_relativo = total_seconds - self.start_time

        if self.print_interval > 0:
            if (t_relativo - self.last_print_time) < self.print_interval:
                return

        self.last_print_time = t_relativo

        pos_deg = [math.degrees(p) for p in msg.position]
        vel_deg = [math.degrees(v) for v in msg.velocity]

        while len(pos_deg) < 6:
            pos_deg.append(0.0)
        while len(vel_deg) < 6:
            vel_deg.append(0.0)

        print(
            f"{t_relativo:7.4f}s | "
            f"{pos_deg[0]:6.1f}° {vel_deg[0]:6.1f}°/s | "
            f"{pos_deg[1]:6.1f}° {vel_deg[1]:6.1f}°/s | "
            f"{pos_deg[2]:6.1f}° {vel_deg[2]:6.1f}°/s | "
            f"{pos_deg[3]:6.1f}° {vel_deg[3]:6.1f}°/s | "
            f"{pos_deg[4]:6.1f}° {vel_deg[4]:6.1f}°/s | "
            f"{pos_deg[5]:6.1f}° {vel_deg[5]:6.1f}°/s"
        )

def main(args=None):
    rclpy.init(args=args)
    node = UR3HighSpeedStream()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n>> Streaming detenido.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
