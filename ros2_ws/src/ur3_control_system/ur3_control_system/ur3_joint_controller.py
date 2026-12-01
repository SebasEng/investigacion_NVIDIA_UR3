#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import threading
import math

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]

class UR3JointController(Node):
    def __init__(self):
        super().__init__('ur3_joint_controller')
        
        self.isaac_cmd_pub = self.create_publisher(JointState, '/joint_command', 10)
        
        self.target_sub = self.create_subscription(
            Float64MultiArray, 
            '/ur3/target_angles_deg', 
            self.target_cb, 
            10
        )
        self.get_logger().info("UR3 Joint Controller listo. Escuchando /ur3/target_angles_deg y consola.")

    def target_cb(self, msg: Float64MultiArray):
        self.publish_command_degrees(list(msg.data))

    def publish_command_degrees(self, angles_deg):
        if len(angles_deg) != 6:
            self.get_logger().error(f"Se esperaban 6 valores, se recibieron: {len(angles_deg)}")
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [math.radians(float(ang)) for ang in angles_deg]
        
        self.isaac_cmd_pub.publish(msg)
        self.get_logger().info(f">> Publicado a /joint_command: {[round(a, 1) for a in angles_deg]}°")

def console_thread(node: UR3JointController):
    while rclpy.ok():
        try:
            line = input(">> Ingrese 6 ángulos (q1..q6 en grados): ")
            if line.strip():
                vals = [float(x.strip()) for x in line.split(",")]
                node.publish_command_degrees(vals)
        except Exception:
            print("Formato inválido. Ejemplo: 0, -45, 90, -90, -90, 0")

def main(args=None):
    rclpy.init(args=args)
    node = UR3JointController()
    
    t = threading.Thread(target=console_thread, args=(node,), daemon=True)
    t.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
