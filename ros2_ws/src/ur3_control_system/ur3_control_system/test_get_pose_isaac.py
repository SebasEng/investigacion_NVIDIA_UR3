#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
import math
import numpy as np

class UR3SingleReaderIsaacOdom(Node):
    def __init__(self):
        super().__init__('ur3_single_reader_isaac')
        
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        self.sub_odom = self.create_subscription(Odometry, '/ur3/isaac_pose', self.odom_cb, 10)
        
        self.latest_joints = None
        self.latest_odom = None
        self.captured = False

    def joints_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            self.latest_joints = msg
            self.try_print()

    def odom_cb(self, msg: Odometry):
        self.latest_odom = msg
        self.try_print()

    def quat_to_axis_angle(self, qw, qx, qy, qz):
        angle = 2.0 * math.acos(np.clip(qw, -1.0, 1.0))
        s = math.sqrt(max(0.0, 1.0 - qw * qw))
        if s < 1e-6:
            return 0.0, 0.0, 0.0
        return (qx / s) * angle, (qy / s) * angle, (qz / s) * angle

    def try_print(self):
        if self.latest_joints is None or self.latest_odom is None or self.captured:
            return
        self.captured = True

        q_deg = [math.degrees(v) for v in self.latest_joints.position[:6]]

        p = self.latest_odom.pose.pose.position
        x_mm, y_mm, z_mm = p.x * 1000.0, p.y * 1000.0, p.z * 1000.0

        o = self.latest_odom.pose.pose.orientation
        qw, qx, qy, qz = o.w, o.x, o.y, o.z
        rx, ry, rz = self.quat_to_axis_angle(qw, qx, qy, qz)

        print("\n" + "=" * 175)
        print("--- [DATOS DIRECTOS DE ISAAC SIM VÍA ODOMETRY] ---")
        print(f"{'J1(°)':^7} {'J2(°)':^7} {'J3(°)':^7} {'J4(°)':^7} {'J5(°)':^7} {'J6(°)':^7} | {'X_isaac':^8} {'Y_isaac':^8} {'Z_isaac':^8} | {'Rx(rad)':^8} {'Ry(rad)':^8} {'Rz(rad)':^8} | {'qw':^7} {'qx':^7} {'qy':^7} {'qz':^7}")
        print("=" * 175)
        print(
            f"{q_deg[0]:6.1f}° {q_deg[1]:6.1f}° {q_deg[2]:6.1f}° {q_deg[3]:6.1f}° {q_deg[4]:6.1f}° {q_deg[5]:6.1f}° | "
            f"{x_mm:7.1f}  {y_mm:7.1f}  {z_mm:7.1f} | "
            f"{rx:8.3f} {ry:8.3f} {rz:8.3f} | "
            f"{qw:7.3f} {qx:7.3f} {qy:7.3f} {qz:7.3f}"
        )
        print("=" * 175 + "\n")

def main(args=None):
    rclpy.init(args=args)
    node = UR3SingleReaderIsaacOdom()
    while rclpy.ok() and not node.captured:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
