#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import math
import numpy as np
import sys

SAMPLING_HZ = 50.0

class UR3TelemetryStreamerIsaac(Node):
    def __init__(self):
        super().__init__('ur3_telemetry_streamer_isaac')
        
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        self.sub_odom = self.create_subscription(Odometry, '/ur3/isaac_pose', self.odom_cb, 10)
        
        self.timer = self.create_timer(1.0 / SAMPLING_HZ, self.timer_cb)
        
        self.latest_joints = None
        self.latest_odom = None
        self.start_time = None
        self.last_sample_time = None

    def joints_cb(self, msg: JointState):
        self.latest_joints = msg

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg

    def quat_to_axis_angle(self, qw, qx, qy, qz):
        angle = 2.0 * math.acos(np.clip(qw, -1.0, 1.0))
        s = math.sqrt(max(0.0, 1.0 - qw * qw))
        if s < 1e-6:
            return 0.0, 0.0, 0.0
        return (qx / s) * angle, (qy / s) * angle, (qz / s) * angle

    def timer_cb(self):
        # Requiere haber recibido al menos un paquete de joints y de odometría
        if self.latest_joints is None or self.latest_odom is None or len(self.latest_joints.position) < 6:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        if self.start_time is None:
            self.start_time = now
            self.last_sample_time = now
            print("=" * 180, flush=True)
            print(f"{'Time':^8} | {'dt(ms)':^6} | {'J1(°)':^6} {'J2(°)':^6} {'J3(°)':^6} {'J4(°)':^6} {'J5(°)':^6} {'J6(°)':^6} | {'X_isaac':^7} {'Y_isaac':^7} {'Z_isaac':^7} | {'Rx(rad)':^7} {'Ry(rad)':^7} {'Rz(rad)':^7} | {'qw':^6} {'qx':^6} {'qy':^6} {'qz':^6}", flush=True)
            print("=" * 180, flush=True)

        dt_ms = (now - self.last_sample_time) * 1000.0
        self.last_sample_time = now
        t_rel = now - self.start_time

        q_deg = [math.degrees(val) for val in self.latest_joints.position[:6]]

        p = self.latest_odom.pose.pose.position
        x, y, z = p.x * 1000.0, p.y * 1000.0, p.z * 1000.0

        o = self.latest_odom.pose.pose.orientation
        qw, qx, qy, qz = o.w, o.x, o.y, o.z
        rx, ry, rz = self.quat_to_axis_angle(qw, qx, qy, qz)

        print(
            f"{t_rel:7.3f}s | {dt_ms:5.1f}  | "
            f"{q_deg[0]:5.1f}°{q_deg[1]:5.1f}°{q_deg[2]:5.1f}°{q_deg[3]:5.1f}°{q_deg[4]:5.1f}°{q_deg[5]:5.1f}° | "
            f"{x:7.1f} {y:7.1f} {z:7.1f} | "
            f"{rx:7.3f} {ry:7.3f} {rz:7.3f} | "
            f"{qw:6.3f} {qx:6.3f} {qy:6.3f} {qz:6.3f}",
            flush=True
        )

def main(args=None):
    rclpy.init(args=args)
    node = UR3TelemetryStreamerIsaac()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
