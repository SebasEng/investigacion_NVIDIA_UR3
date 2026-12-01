#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
import math
import time

class UR3TrajectoryPlanner(Node):
    def __init__(self):
        super().__init__('ur3_trajectory_planner')
        
        self.pub_target_pose = self.create_publisher(PoseStamped, '/ur3/target_pose', 10)
        self.pub_target_joints = self.create_publisher(Float64MultiArray, '/ur3/target_angles_deg', 10)
        
        self.sub_odom = self.create_subscription(Odometry, '/ur3/isaac_pose', self.odom_cb, 10)
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        
        self.current_pose = None
        self.current_joints = None
        self.get_logger().info("Planificador UR3 (MoveL Directo en Y+) iniciado.")

    def odom_cb(self, msg: Odometry):
        # Odometry reporta en metros.
        self.current_pose = msg.pose.pose

    def joints_cb(self, msg: JointState):
        if len(msg.position) >= 6:
            self.current_joints = list(msg.position[:6])

    def euler_to_quaternion(self, rx, ry, rz):
        """Convierte Ángulos de Euler (radianes) a Cuaternión"""
        cx = math.cos(rx * 0.5)
        sx = math.sin(rx * 0.5)
        cy = math.cos(ry * 0.5)
        sy = math.sin(ry * 0.5)
        cz = math.cos(rz * 0.5)
        sz = math.sin(rz * 0.5)

        qw = cx * cy * cz + sx * sy * sz
        qx = sx * cy * cz - cx * sy * sz
        qy = cx * sy * cz + sx * cy * sz
        qz = cx * cy * sz - sx * sy * cz
        return [qx, qy, qz, qw]

    def send_initial_joints(self, target_deg, duration=3.0, steps=60):
        self.get_logger().info(f"Yendo a HOME articular...")
        dt = duration / steps
        for _ in range(steps):
            if not rclpy.ok(): break
            msg = Float64MultiArray()
            msg.data = [float(x) for x in target_deg]
            self.pub_target_joints.publish(msg)
            time.sleep(dt)

    def move_l(self, p_start, p_end, q_ori, duration=4.0, hz=50.0):
        """Genera línea recta pura en el espacio cartesiano."""
        steps = int(duration * hz)
        dt = 1.0 / hz
        
        for i in range(steps + 1):
            if not rclpy.ok(): break
            tau = i / float(steps)
            # Perfil polinomial suave s(t)
            s = 10.0 * (tau ** 3) - 15.0 * (tau ** 4) + 6.0 * (tau ** 5)
            
            p_interp = [
                p_start[0] + s * (p_end[0] - p_start[0]),
                p_start[1] + s * (p_end[1] - p_start[1]),
                p_start[2] + s * (p_end[2] - p_start[2])
            ]
            
            pose_msg = PoseStamped()
            pose_msg.header.frame_id = 'base_link'
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            
            pose_msg.pose.position.x = float(p_interp[0])
            pose_msg.pose.position.y = float(p_interp[1])
            pose_msg.pose.position.z = float(p_interp[2])
            
            pose_msg.pose.orientation.x = float(q_ori[0])
            pose_msg.pose.orientation.y = float(q_ori[1])
            pose_msg.pose.orientation.z = float(q_ori[2])
            pose_msg.pose.orientation.w = float(q_ori[3])
            
            self.pub_target_pose.publish(pose_msg)
            time.sleep(dt)

    def execute_routine(self):
        self.get_logger().info("Esperando telemetría...")
        while (self.current_pose is None or self.current_joints is None) and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        # 1. IR A HOME (Ya otorga la orientación correcta Rx=3.14, Ry=0, Rz=0)
        q_init = [-90.0, -90.0, -90.0, -90.0, 90.0, 0.0]
        self.send_initial_joints(q_init, duration=2.5)
        time.sleep(1.0)
        rclpy.spin_once(self, timeout_sec=0.1)

        # 2. DEFINIR ORIENTACIÓN ESTÁTICA
        q_target_ori = self.euler_to_quaternion(3.14, 0.0, 0.0)

        # 3. LEER POSICIÓN CARTESIANA DE INICIO (Debería estar cerca de X=0.112, Y=0.298)
        p_start = [
            self.current_pose.position.x,
            self.current_pose.position.y,
            self.current_pose.position.z
        ]

        # 4. DEFINIR DESTINOS (Basado en tu telemetría, pasado a metros)
        # Tu captura indica X=-332.6mm, Y=351.5mm, Z=158.3mm para el punto alto
        target_x = -0.3326
        target_y =  0.3515
        
        p_high = [target_x, target_y, 0.1583]  # Posición alta segura probada
        p_cube = [target_x, target_y, 0.0175]  # Posición final sobre el cubo

        # FASE 1: MoveL Directo desde HOME hasta la posición alta
        self.get_logger().info(f">> MoveL Fase 1: Línea recta directa a X={target_x}, Y={target_y}...")
        self.move_l(p_start, p_high, q_target_ori, duration=4.0)
        time.sleep(0.5)
        
        # FASE 2: MoveL Descenso vertical al cubo
        self.get_logger().info(">> MoveL Fase 2: Descenso final al cubo...")
        self.move_l(p_high, p_cube, q_target_ori, duration=2.0)
        
        self.get_logger().info("¡Llegada exitosa al cubo!")

def main(args=None):
    rclpy.init(args=args)
    planner = UR3TrajectoryPlanner()
    try:
        planner.execute_routine()
    except KeyboardInterrupt:
        pass
    finally:
        planner.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
