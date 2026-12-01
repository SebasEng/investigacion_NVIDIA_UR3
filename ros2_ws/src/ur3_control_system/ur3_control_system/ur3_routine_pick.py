#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
import time

# --- PUNTOS Y COTAS ESPACIALES ---
PICK_X = -0.30
PICK_Y =  0.35
Z_APPROACH = 0.150   # Cota de aproximación y retiro (15 cm)
DELTA_Z = 0.050      # Descenso de 5 cm
Z_GRASP = Z_APPROACH - DELTA_Z  # Cota de sujeción: 0.100 m

# Cota elevada de tránsito aéreo
Z_SAFE_TRANSIT = 0.250

# Destino a 180°
PLACE_X =  0.30
PLACE_Y = -0.35

# Waypoints intermedios en arco exterior
WP_TRANSIT_1 = [0.00,  0.42, Z_SAFE_TRANSIT]
WP_TRANSIT_2 = [0.40,  0.00, Z_SAFE_TRANSIT]
WP_PLACE_HIGH= [PLACE_X, PLACE_Y, Z_SAFE_TRANSIT]

# Orientación Euler (muñeca hacia abajo)
ROT_RX = 3.140
ROT_RY = 0.0
ROT_RZ = 0.0

# Posiciones de los sliders Hand-E
GRIPPER_OPEN = 0.025   # > 0.005 -> Compare da False -> Surface Gripper liberado
GRIPPER_CLOSE = 0.000  # < 0.005 -> Compare da True  -> Surface Gripper fijado

class UR3RoutinePickAndPlace(Node):
    def __init__(self):
        super().__init__('ur3_routine_pick')
        
        self.pose_pub = self.create_publisher(PoseStamped, '/ur3/target_pose', 10)
        self.gripper_pub = self.create_publisher(JointState, '/gripper_joint_states', 10)
        
        self.get_logger().info("Orquestador Pick & Place con Surface Gripper automático iniciado.")

    def send_pose(self, x, y, z, rx=ROT_RX, ry=ROT_RY, rz=ROT_RZ):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        
        msg.pose.orientation.x = float(rx)
        msg.pose.orientation.y = float(ry)
        msg.pose.orientation.z = float(rz)
        msg.pose.orientation.w = 1.0

        self.get_logger().info(f"Target Pose -> [{x:.3f}, {y:.3f}, {z:.3f}]")
        self.pose_pub.publish(msg)

    def set_gripper(self, pos):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['Slider_1', 'Slider_2']
        msg.position = [float(pos), float(pos)]
        self.gripper_pub.publish(msg)
        self.get_logger().info(f"Sliders -> {pos:.4f} m (Estado: {'CERRANDO / ENGANCHE' if pos < 0.005 else 'ABRIENDO / LIBERACION'})")

    def run_routine(self):
        time.sleep(2.0)

        # 1. Aproximación superior
        self.send_pose(PICK_X, PICK_Y, Z_APPROACH)
        time.sleep(3.5)

        # 2. Abrir dedos (libera cualquier enganche previo)
        self.set_gripper(GRIPPER_OPEN)
        time.sleep(1.5)

        # 3. Descenso de 5 cm a la cota del cubo
        self.send_pose(PICK_X, PICK_Y, Z_GRASP)
        time.sleep(2.5)

        # 4. Cerrar dedos (activa automáticamente el Surface Gripper)
        self.set_gripper(GRIPPER_CLOSE)
        time.sleep(2.0)

        # 5. Elevación vertical y tránsito en arco 180°
        self.send_pose(PICK_X, PICK_Y, Z_SAFE_TRANSIT)
        time.sleep(3.0)
        self.send_pose(WP_TRANSIT_1[0], WP_TRANSIT_1[1], WP_TRANSIT_1[2])
        time.sleep(3.0)
        self.send_pose(WP_TRANSIT_2[0], WP_TRANSIT_2[1], WP_TRANSIT_2[2])
        time.sleep(3.5)
        self.send_pose(WP_PLACE_HIGH[0], WP_PLACE_HIGH[1], WP_PLACE_HIGH[2])
        time.sleep(3.5)

        # 6. Descenso en destino
        self.send_pose(PLACE_X, PLACE_Y, Z_GRASP)
        time.sleep(3.0)

        # 7. Abrir dedos (apaga Surface Gripper y asienta el cubo)
        self.set_gripper(GRIPPER_OPEN)
        time.sleep(2.0)

        # 8. Retiro seguro
        self.send_pose(PLACE_X, PLACE_Y, Z_APPROACH)
        time.sleep(2.5)

        self.get_logger().info("=== Tarea Pick & Place completada sin deslizamiento ===")

def main(args=None):
    rclpy.init(args=args)
    orchestrator = UR3RoutinePickAndPlace()
    try:
        orchestrator.run_routine()
        rclpy.spin(orchestrator)
    except KeyboardInterrupt:
        pass
    finally:
        orchestrator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
