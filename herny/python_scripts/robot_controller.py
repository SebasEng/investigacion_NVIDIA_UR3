"""
Controlador del robot UR3 + Hand-E via ROS2
Comunica con Isaac Sim a través del topic /joint_command
Convierte grados a radianes automáticamente
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import time
import math
from config import ROS_TOPICS, TIMING, POSES

class UR3Controller(Node):
    def __init__(self):
        super().__init__('ur3_controller')
        
        # Publisher para comandos de articulaciones
        self.joint_publisher = self.create_publisher(
            Float64MultiArray,
            ROS_TOPICS["JOINT_COMMAND"],
            10
        )
        self.get_logger().info("UR3Controller inicializado")
    
    def degrees_to_radians(self, angles_deg):
        """Convierte ángulos de grados a radianes"""
        return [math.radians(angle) for angle in angles_deg]
    
    def send_joint_angles(self, angles_deg, duration=None):
        """
        Envía ángulos (en grados) al robot
        Los convierte internamente a radianes
        
        Args:
            angles_deg: Lista de 6 ángulos en grados
            duration: Tiempo de espera después de enviar (segundos)
        """
        if duration is None:
            duration = TIMING["MOVE_DURATION"]
        
        # Convertir a radianes
        angles_rad = self.degrees_to_radians(angles_deg)
        
        # Crear mensaje
        msg = Float64MultiArray()
        msg.data = [float(angle) for angle in angles_rad]
        
        # Publicar
        self.joint_publisher.publish(msg)
        self.get_logger().info(f"Enviando ángulos (grados): {angles_deg}")
        self.get_logger().info(f"Radianes: {[f'{a:.4f}' for a in angles_rad]}")
        
        # Esperar
        time.sleep(duration)
    
    def send_pose_by_name(self, pose_name):
        """
        Envía una pose predefinida por nombre
        
        Args:
            pose_name: Nombre de la pose en POSES
        """
        if pose_name not in POSES:
            self.get_logger().error(f"Pose '{pose_name}' no definida")
            return False
        
        angles = POSES[pose_name]
        self.send_joint_angles(angles)
        return True
    
    def grasp(self):
        """Agarra el objeto (gripper cierra)"""
        self.get_logger().info("Agarrando...")
        time.sleep(TIMING["GRASP_DURATION"])
    
    def release(self):
        """Suelta el objeto (gripper abre)"""
        self.get_logger().info("Soltando...")
        time.sleep(TIMING["RELEASE_DURATION"])

def main(args=None):
    rclpy.init(args=args)
    controller = UR3Controller()
    
    try:
        rclpy.spin(controller)
    except KeyboardInterrupt:
        pass
    finally:
        controller.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
