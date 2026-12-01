#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
import time

# --- DEFINE AQUÍ TU POSICIÓN Y ORIENTACIÓN DESEADA ---
TARGET_X = -0.30   # Metros (referencia Isaac Sim)
TARGET_Y = 0.35   # Metros
TARGET_Z = 0.15   # Metros

# Orientación en Rx, Ry, Rz (radianes) equivalente a [0.707, 0.707, -0.001, 0.001]
ROT_RX = 3.140
ROT_RY = 0.0
ROT_RZ = 0.0

class UR3OrchestratorSingleTarget(Node):
    def __init__(self):
        super().__init__('ur3_orchestrator_ik')
        self.pose_pub = self.create_publisher(PoseStamped, '/ur3/target_pose', 10)
        self.get_logger().info("Orquestador de Pose Única iniciado.")

    def run_target(self):
        time.sleep(2.0)
        
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        
        msg.pose.position.x = float(TARGET_X)
        msg.pose.position.y = float(TARGET_Y)
        msg.pose.position.z = float(TARGET_Z)
        
        # Enviamos Rx, Ry, Rz mapeados en los campos de orientación
        msg.pose.orientation.x = float(ROT_RX)
        msg.pose.orientation.y = float(ROT_RY)
        msg.pose.orientation.z = float(ROT_RZ)
        msg.pose.orientation.w = 1.0

        self.get_logger().info("=" * 70)
        self.get_logger().info("Enviando Pose Única al efector final (TCP Gripper):")
        self.get_logger().info(f"Posición (Isaac): X={TARGET_X:.3f} m, Y={TARGET_Y:.3f} m, Z={TARGET_Z:.3f} m")
        self.get_logger().info(f"Rotación [Rx, Ry, Rz]: [{ROT_RX:.4f}, {ROT_RY:.4f}, {ROT_RZ:.4f}] rad")
        self.get_logger().info("=" * 70)
        
        self.pose_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    orchestrator = UR3OrchestratorSingleTarget()
    try:
        orchestrator.run_target()
        rclpy.spin(orchestrator)
    except KeyboardInterrupt:
        pass
    finally:
        orchestrator.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
