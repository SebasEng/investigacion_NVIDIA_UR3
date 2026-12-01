#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

SAMPLING_HZ = 50.0  # Frecuencia de muestreo (50 Hz = cada 20 ms)

class UR3PreciseSampler(Node):
    def __init__(self):
        super().__init__('ur3_precise_sampler')
        
        self.sub = self.create_subscription(
            JointState, 
            '/joint_states', 
            self.topic_cb, 
            10
        )
        
        # Timer de muestreo periódico
        self.timer = self.create_timer(1.0 / SAMPLING_HZ, self.timer_cb)
        
        self.latest_msg = None
        self.header_printed = False
        self.start_time = None

    def topic_cb(self, msg: JointState):
        self.latest_msg = msg

    def timer_cb(self):
        if self.latest_msg is None:
            return

        # Obtener tiempo actual exacto del nodo en segundos
        current_time = self.get_clock().now().nanoseconds * 1e-9

        if self.start_time is None:
            self.start_time = current_time
            print("=" * 148)
            print(f"{'Time (s)':^9} | {'J1 Pos/Vel':^20} | {'J2 Pos/Vel':^20} | {'J3 Pos/Vel':^20} | {'J4 Pos/Vel':^20} | {'J5 Pos/Vel':^20} | {'J6 Pos/Vel':^20}")
            print(f"{'':^9} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20} | {'[deg | deg/s]':^20}")
            print("=" * 148)

        t_relativo = current_time - self.start_time
        msg = self.latest_msg

        pos = [math.degrees(p) for p in msg.position]
        vel = [math.degrees(v) for v in msg.velocity]

        while len(pos) < 6: pos.append(0.0)
        while len(vel) < 6: vel.append(0.0)

        print(
            f"{t_relativo:7.4f}s | "
            f"{pos[0]:6.1f}° {vel[0]:6.1f}°/s | "
            f"{pos[1]:6.1f}° {vel[1]:6.1f}°/s | "
            f"{pos[2]:6.1f}° {vel[2]:6.1f}°/s | "
            f"{pos[3]:6.1f}° {vel[3]:6.1f}°/s | "
            f"{pos[4]:6.1f}° {vel[4]:6.1f}°/s | "
            f"{pos[5]:6.1f}° {vel[5]:6.1f}°/s"
        )

def main(args=None):
    rclpy.init(args=args)
    node = UR3PreciseSampler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n>> Captura finalizada.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
